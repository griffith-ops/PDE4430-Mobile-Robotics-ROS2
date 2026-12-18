#!/usr/bin/env python3
"""
forklift_mission.py  -  PDE4430 Mobile Robotics

Autonomous mission: find the target objects with the robot's own LiDAR,
drive to each one, grip it, carry it into the loading bay, release, repeat.

Nothing here uses Gazebo pose topics.  Object positions come from
object_detector.py, which works purely from /scan differenced against a
saved map of the empty arena.

State machine
-------------
  WAIT          pick the next target; finish only on real deliveries
  STAGE         Nav2 goal to a standoff pose behind the object, forks facing it,
                on the line that leads to the mouth of the bay
  ALIGN         check the target still exists, then rotate to face it exactly
  OPEN          jaws wide, tines extended
  APPROACH      steer in, then lock the heading for the last 0.4 m
  GRIP / LIFT   close the jaws, raise the fork (only slightly for heavy loads)
  CARRY         to a point 2.2 m out on the bay's centre line; heavy loads
                travel chassis-first so braking pushes them into the carriage
  TURN_IN       heavy loads only: slow turn to bring the forks round to the bay
  CARRY_LINE    straight down the centre line to the mouth
  CARRY_IN      in through the opening, tapering speed
  RELEASE       settle, lower, open only as far as needed, back away
  SEARCH_LIDAR  sweep and reposition when nothing is confirmed

  Camera branch for the 200 mm red sphere, which sits below the laser plane:
  SEARCH_RED -> CENTRE_RED -> OPEN_RED -> APPROACH_RED -> CREEP_RED -> GRIP
  It is also taken immediately if seen close by at any point, because neither
  the costmap nor the obstacle avoidance can see it.

Nav2 is used only for the long leg to the staging pose.  The approach, carry
and release are direct /cmd_vel control: once the object is held it sits right
in front of the robot, and Nav2's costmap would treat it as an obstacle and
refuse to move.

Topics in : /detected_markers, /scan, TF map->base_footprint
Topics out: /cmd_vel, /jaw_cmd, /tine_cmd, /fork_cmd, /mission_status
Action    : navigate_to_pose
"""

import heapq
import math
import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

import numpy as np
from std_msgs.msg import Bool, Float64, String
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan, Image
from visualization_msgs.msg import MarkerArray
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# Route planning for the carry.  Plain functions so they can be tested
# without ROS.  The robot is located in the saved map by AMCL, so planning on
# that same map keeps the load clear of every pillar and wall it contains.
# ---------------------------------------------------------------------------

def read_pgm(path):
    raw = open(path, "rb").read()
    tok, i = [], 0
    while len(tok) < 4:
        while i < len(raw) and raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b"#":
            while i < len(raw) and raw[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while j < len(raw) and not raw[j:j + 1].isspace():
            j += 1
        tok.append(raw[i:j])
        i = j
    w, h, mx = int(tok[1]), int(tok[2]), int(tok[3])
    i += 1
    img = np.frombuffer(raw[i:i + w * h], dtype=np.uint8).reshape(h, w)
    return img / float(mx)


def inflate(blocked, res, clearance, cell):
    """Grow every obstacle by `clearance` metres (a true disc, not a
    diamond), then coarsen by `cell` with any-blocked pooling."""
    r = int(math.ceil(clearance / res))
    H, W = blocked.shape
    out = blocked.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx == 0 and dy == 0) or dx * dx + dy * dy > r * r:
                continue
            y0, y1 = max(0, dy), H + min(0, dy)
            x0, x1 = max(0, dx), W + min(0, dx)
            out[y0:y1, x0:x1] |= blocked[y0 - dy:y1 - dy, x0 - dx:x1 - dx]
    H2, W2 = H // cell, W // cell
    return out[:H2 * cell, :W2 * cell].reshape(H2, cell, W2, cell).any(axis=(1, 3))


def astar(grid, cs, ox, oy, start, goal, esc_start, esc_goal):
    """8-connected A* on a coarse grid.  Cells near the start and goal are
    allowed even if inside the inflated zone, so a robot that has just picked
    up an object beside a pillar can still drive away from it."""
    H, W = grid.shape
    cell = lambda p: (int((p[0] - ox) / cs), int((p[1] - oy) / cs))
    s, g = cell(start), cell(goal)
    es, eg = int(esc_start / cs), int(esc_goal / cs)

    def free(c):
        x, y = c
        if not (0 <= x < W and 0 <= y < H):
            return False
        if not grid[y, x]:
            return True
        return (max(abs(x - s[0]), abs(y - s[1])) <= es or
                max(abs(x - g[0]), abs(y - g[1])) <= eg)

    nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    heap, came, cost = [(0.0, s)], {s: None}, {s: 0.0}
    while heap:
        _, cur = heapq.heappop(heap)
        if cur == g:
            break
        for dx, dy, w in nbrs:
            n = (cur[0] + dx, cur[1] + dy)
            if not free(n):
                continue
            nc = cost[cur] + w
            if nc < cost.get(n, 1e18):
                cost[n], came[n] = nc, cur
                heapq.heappush(heap, (nc + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in came:
        return None
    path, c = [], g
    while c is not None:
        path.append((ox + (c[0] + 0.5) * cs, oy + (c[1] + 0.5) * cs))
        c = came[c]
    path.reverse()
    path[-1] = goal
    return path


class Mission(Node):

    def __init__(self):
        super().__init__("forklift_mission")
        p = self.declare_parameter

        # --- where the loading bay is (map frame) ---------------------------
        # Find these by clicking "Publish Point" in RViz at the middle of the
        # bay and reading:  ros2 topic echo /clicked_point
        p("bay_x", -4.60)
        p("bay_y", 0.00)
        p("bay_radius", 0.30)      # m - CARRY ends when the carried object is
                                   #     this close to the bay point
        p("bay_entry_x", -3.10)    # a point just OUTSIDE the mouth of the bay.
        p("bay_entry_y", 0.00)     #   The carry runs to here first and only
                                   #   then turns in, so the object goes through
                                   #   the opening instead of into a side wall.
        p("axis_standoff", 2.20)   # m - a point far out on the bay's own axis.
                                   #   The carry runs here first, so the final
                                   #   run at the mouth is straight down the
                                   #   centre line instead of cutting across a
                                   #   corner post.
        p("avoid_near", 1.15)      # m - obstacle this close ahead means steer
        p("avoid_ignore", 0.80)    # m - closer than this is the carried object
        p("avoid_halfangle", 0.45) # rad - half width of the cone watched
        p("avoid_gain", 1.1)
        p("entry_radius", 0.55)    # m - close enough to the entry waypoint
        p("bay_back_depth", 0.47)  # m - bay point to back wall; measured from
                                   #   the map at start-up, this is a fallback
        p("tip_margin", 0.05)      # m - small objects are held this far in
                                   #   from the tine tips.  Holding them at the
                                   #   tips means the tines do not stick out past
                                   #   them, so they can go right up to the back
                                   #   wall and leave room for the big sphere.
        p("red_hold_dist", 0.46)   # m - where the red sphere ends up after the
                                   #   blind creep (it drops out of camera view
                                   #   at about the tine tips)
        p("return_home", True)     # reverse back onto the start pad at the end
        p("home_x", 0.0)           # the start pad, in the map frame: AMCL is
        p("home_y", 0.0)           #   initialised here, so it is the origin
        p("home_yaw", 0.0)
        p("home_approach", 0.80)   # m - line up this far out, then reverse in
        p("strip_width", 0.20)     # m - the yellow strip across the bay mouth
        p("last_push", 0.12)       # m - the LAST object is pushed this far past
                                   #   the strip's inner edge, nudging the others
                                   #   deeper if needed, so it clearly counts
        p("bay_gap", 0.04)         # m - space left between objects in the bay,
                                   #   and between the first one and the wall
        p("tine_reach", 0.654)     # m - base_footprint to the extended tine
                                   #   tips.  The tips stick out past a small
                                   #   object, so they reach the wall first.
        p("bay_done_radius", 1.30) # m - anything already this close to the bay
                                   #     counts as delivered and is not fetched
                                   #     again.  Deliberately larger than
                                   #     bay_radius so an object that settles
                                   #     slightly off-centre is not re-targeted.

        # --- geometry -------------------------------------------------------
        p("standoff", 0.95)        # m - staging distance from object centre
        p("jaw_offset", 0.30)      # m - base_footprint to the carriage face.
                           #     The approach stops when the object centre
                           #     is jaw_offset + radius away, which seats it
                           #     deep in the fork well rather than on the
                           #     tine tips.  Lower it to seat deeper still.
        p("forks_first", True)     # True if the forks are on base_link -X

        # --- fork / jaw commands (match these to forklift_teleop.py) --------
        p("jaw_wide", 0.27)
        p("jaw_grip", 0.06)
        p("tine_out", 0.345)
        p("tine_in", 0.0)
        p("jaw_gap_closed", 0.06)  # m - jaw gap at the jaw_grip command
        p("jaw_gap_scale", 2.00)   # m of gap per unit of jaw command
        p("release_clearance", 0.12)  # m of slack when letting an object go.
                                   #   The bay is under a metre wide, so
                                   #   opening to full width in there puts a
                                   #   fork into the side wall.
        p("jaw_rest", -0.05)       # jaw command used whenever the tines are
                                   #   retracted.  Closing them fully with the
                                   #   tines in folds them narrower than the
                                   #   chassis, which is not something a real
                                   #   forklift can do.
        p("fork_down", 0.0)
        p("fork_carry", 0.12)      # m - small lift to unload the object while
                                   #     carrying.  KEEP THIS SMALL: the fork
                                   #     carriage tops out at 328 mm and the
                                   #     laser plane is at 350 mm, so lifting
                                   #     more than ~0.02 m puts the carriage
                                   #     back into the scan and blinds SLAM
                                   #     forwards while the robot is driving.
        p("lift_max_radius", 0.22) # (kept for compatibility; heavy objects
                                   #  now use heavy_lift below instead)
        p("pad_centre_z", 0.10)    # m - height of the middle of the jaw pads
                                   #     with the fork fully down
        p("heavy_lift", 0.04)      # m - extra lift once a heavy load is held.
                                   #     Kept small: the 600 mm sphere has only
                                   #     25-37 mm of tipping margin.
        p("heavy_reverse", False)  # carry heavy loads chassis-first
        p("grip_close_sec", 1.5)   # s - jaws close gradually, not in one step
        p("heavy_grip_close_sec", 3.5)
        p("release_full_open", True)  # open to full width when letting go
        p("heavy_turn_speed", 0.12)  # rad/s for the turn that brings the
                                   #     forks round to face the bay

        # --- speeds ---------------------------------------------------------
        p("approach_speed", 0.08)
        p("carry_speed", 0.16)
        p("turn_speed", 0.45)
        p("yaw_tol", 0.035)        # rad
        p("approach_turn_gain", 1.2)
        p("approach_lock", 0.40)   # m - stop steering this far out and run
                                   #   straight in.  At close range the
                                   #   estimated centre of a round object
                                   #   jitters, and steering on it makes the
                                   #   robot twitch and knock the object away.
        p("heavy_radius", 0.20)    # m - above this an object counts as heavy
        p("carry_turn_speed", 0.28) # rad/s cap while carrying.  The fork
                                   #   assembly hangs well forward, so a brisk
                                   #   turn under load sets the whole robot
                                   #   swivelling.
        p("max_accel", 0.30)       # m/s^2 - the mission drives /cmd_vel
        p("max_ang_accel", 1.20)   #   directly, bypassing Nav2's velocity
                                   #   smoother, so without these a stop is an
                                   #   instant step to zero: the wheels lock,
                                   #   the load keeps going, and a heavy one
                                   #   pushes itself straight out of the jaws.
        p("static_map_file",
          "~/pde4430_ws/src/my_bot_description/maps/arena_map.yaml")
        p("carry_clearance", 0.65) # m - planned carry routes keep the robot's
        p("heavy_carry_clearance", 0.75)  # centre this far from every pillar
                                   #   and wall in the saved map.  Any contact
                                   #   skids the wheels and corrupts the map,
                                   #   so the load must never touch anything.
        p("plan_cell", 3)          # planning grid = map cells x this
        p("heavy_accel_scale", 0.35)  # acceleration cap for heavy loads.  This,
                                   #   not low top speed, is what stops a load
                                   #   being thrown out of the jaws.
        p("heavy_scale", 0.55)     # heavy loads move at this fraction of speed.
                                   #   The 600 mm sphere carries enough momentum
                                   #   to shove the robot through its own stop,
                                   #   which scrubs the wheels, corrupts the
                                   #   odometry and tears the map.
        p("done_tol", 0.80)        # m - detections this close to a finished
                                   #     object are the same object
        p("settle_sec", 1.0)
        p("max_objects", 3)

        # --- camera hunt for the red sphere -----------------------------
        # The 200 mm sphere sits below the 350 mm laser plane and can never be
        # seen by the lidar.  It is found by colour instead, and approached by
        # visual servoing: keep the blob centred and drive at it.  No camera
        # calibration or extrinsics are needed, only the sign of the steering.
        p("use_camera", True)
        p("red_min_pixels", 40)     # blob smaller than this is noise
        p("red_track_pixels", 12)   # once locked on, keep tracking down to this
                                    #   size: a distant ball hovers around 40 px
                                    #   and flickering in and out made the robot
                                    #   swing between searching and centring
        p("red_hold_sec", 6.0)      # s - only give up on a lost blob after this
        p("red_centre_tol", 0.07)   # fraction of image half-width
        p("red_grip_width", 0.26)   # blob this wide = close enough to grip
        p("red_turn_gain", 0.9)
        p("red_search_speed", 0.35) # rad/s while sweeping for it
        p("red_approach_speed", 0.10)
        p("bearing_sign", 1.0)      # flip to -1.0 if it steers the wrong way
        p("red_search_timeout", 180.0)
        p("red_priority_width", 0.16)  # if the red sphere is already this big
                                       # in frame it is close enough to be in
                                       # the way, so deal with it first rather
                                       # than driving around or into it
        p("lidar_objects", 2)       # how many objects the laser can see.  The
                                    # camera hunt only starts once these are
                                    # delivered, so the easy ones go first.
        p("lidar_search_timeout", 90.0)
        p("red_creep_sec", 1.0)     # blind creep after the ball drops out of
                                    # frame - the camera is pitched 25 deg down
                                    # at 800 mm, so it cannot see anything
                                    # closer than about 0.8 m
        # --- getting round walls to the red sphere ---------------------------
        # The camera sits 0.8 m up and can see the red sphere over the low bay
        # walls, so "drive at the blob" can mean "drive into a wall".  Once the
        # blob is centred its range is worked out from where it sits in the
        # image (flat floor, known camera height and tilt), and if the straight
        # line to it crosses anything in the saved map, Nav2 takes the robot
        # round to a clear spot facing it first.
        p("cam_height", 0.80)       # m - camera above the floor
        p("cam_pitch_deg", 25.0)    # camera tilted this far down
        p("cam_hfov", 1.2)          # rad - horizontal field of view
        p("cam_forward", 0.19)      # m - camera ahead of base_footprint, fork side
        p("red_radius", 0.10)
        p("red_stage_dist", 1.20)   # m - staging point this far from the sphere
        p("red_path_clearance", 0.35)  # m - straight line must stay this clear
        p("red_open_dist", 1.60)    # m - only open the forks once the sphere is
                                    #   this close; further away, Nav2 takes the
                                    #   robot to a staging spot first, exactly as
                                    #   for the other two objects
        p("red_stage_clearance", 0.45) # m - staging point this clear of walls
        p("red_max_stages", 3)      # Nav2 detours allowed before going direct
        # --- never swing the forks into a pillar -----------------------------
        p("fork_half_width", 0.22)  # m - half width of the fork assembly + load
        p("sweep_clearance", 0.05)  # m - margin kept from walls while turning
        p("backoff_limit", 25.0)    # s - most time spent backing out per carry
        p("stage_timeout", 90.0)    # s - give up on a staging goal after this
        p("stage_clearance", 0.55)  # m - staging spot this clear of pillars, so
                                    #   the robot can turn there safely
        p("approach_clearance", 0.32)  # m - the run in with the tines out
                                    #   (half width 0.22 m) keeps this clear
        p("target_order", "nearest")   # "nearest" or "largest"
        p("stall_sec", 5.0)        # s - no progress for this long = arrived
        p("stall_dist", 0.06)      # m - movement below this counts as stalled

        self.g = lambda n: self.get_parameter(n).value
        self.sgn = -1.0 if self.g("forks_first") else 1.0

        self.objects = []          # [(x, y, radius)] latest confirmed
        self.done = []             # [(x, y)] already delivered
        self.attempted = []        # [(x, y)] already tried once, right or wrong
        self.target = None
        self.state = "WAIT"
        self.t_state = 0.0
        self.nav_result = None
        self.nav_sent = False
        self.approach_from = None
        self.scan = None
        self.last_xy = None
        self.last_move = 0.0
        self.red = None            # (pixel_count, offset -1..1, width fraction)
        self.red_seen = 0.0
        self.cur_lin = 0.0         # ramped command actually being published
        self.cur_ang = 0.0
        self.red_mode = False      # currently chasing the camera-only sphere
        self.red_done = False
        self.lidar_delivered = 0   # real deliveries of laser-visible objects
        self.lidar_exhausted = False  # laser search gave up finding more
        self.nav_handle = None     # active Nav2 goal, so it can be cancelled
        self.retry_at = 0.0
        self.plan = None           # planned carry route, list of (x, y)
        self.plan_i = 0
        self.map_blocked = None
        self.inflate_cache = {}
        self.bay_back = self.g("bay_back_depth")
        self.bay_fill = 0.0        # depth of the bay already used, from the
                                   #   back wall outwards
        self.drop_depth = None
        self.bay_len = None        # back wall to mouth, measured from the map
        self.hold_override = None  # hold distance when it is known directly
        self.red_stages = 0        # Nav2 detours made to reach the red sphere
        self.red_goal = None       # staging pose for the red sphere
        self.backoff_used = 0.0    # s spent backing away from pillars this carry
        self.spin_latch = False    # finishing a turn on the spot
        self.stage_fails = []      # [(x, y, count)] failed staging attempts
        self.spinning = False
        self.stage_note = None     # last object we logged a staging detour for

        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

        self.create_subscription(MarkerArray, "/detected_markers", self.on_markers, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        # "Go Manual" button (mission_control.py): True hands the robot to teleop
        self.manual = False
        self.create_subscription(Bool, "/mission_manual", self.on_manual, 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_image,
                                 qos_profile_sensor_data)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_jaw = self.create_publisher(Float64, "/jaw_cmd", 10)
        self.pub_tine = self.create_publisher(Float64, "/tine_cmd", 10)
        self.pub_fork = self.create_publisher(Float64, "/fork_cmd", 10)
        self.pub_status = self.create_publisher(String, "/mission_status", 10)
        self.pub_plan = self.create_publisher(Path, "/carry_plan", 10)
        self.load_static_map()

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.create_timer(0.1, self.tick)
        self.get_logger().info("mission node up - waiting for Nav2 and detections")

    # ------------------------------------------------------------- plumbing

    def on_markers(self, msg):
        objs = []
        for m in msg.markers:
            if m.ns == "objects" and m.action == 0:
                objs.append((m.pose.position.x, m.pose.position.y,
                             max(0.05, m.scale.x / 2.0)))
        self.objects = objs

    def on_manual(self, msg):
        if msg.data and not self.manual:
            self.manual = True
            self.cancel_nav()
            self.cur_lin = self.cur_ang = 0.0
            self.pub_cmd.publish(Twist())
            self.get_logger().warn("MANUAL control - mission paused, teleop has the robot")
            self.pub_status.publish(String(data="MANUAL"))
        elif not msg.data and self.manual:
            # back to autonomy: start fresh from WAIT.  Anything already in the
            # bay is recognised as delivered; whatever was being chased is
            # simply picked again.
            self.manual = False
            self.target = None
            self.red_mode = False
            self.hold_override = None
            self.nav_sent = False
            self.plan = None
            self.attempted = []
            self.get_logger().warn("AUTO control - mission resumed")
            self.go("WAIT")

    def on_scan(self, msg):
        self.scan = msg

    def on_image(self, msg):
        """Find the red sphere by colour.

        Deliberately crude: the arena contains nothing else red, so a plain
        channel test beats a hue threshold and needs no OpenCV.  Every 4th
        pixel is enough and keeps this cheap at camera rate.
        """
        try:
            w, h = msg.width, msg.height
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)[::4, ::4]
            if msg.encoding == "bgr8":
                b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
            else:
                r, g, b = img[:, :, 0], img[:, :, 1], img[:, :, 2]
            r = r.astype(np.int16); g = g.astype(np.int16); b = b.astype(np.int16)
            mask = (r > 90) & (r > g * 3 // 2) & (r > b * 3 // 2)
            n = int(mask.sum())
        except Exception:
            self.red = None
            return

        tracking = self.state in ("CENTRE_RED", "OPEN_RED", "APPROACH_RED")
        if n < self.g("red_track_pixels" if tracking else "red_min_pixels"):
            # keep the last sighting; red_seen says how old it is
            return
        cols = np.where(mask.any(axis=0))[0]
        vs, us = np.where(mask)
        half = mask.shape[1] / 2.0
        vhalf = mask.shape[0] / 2.0
        self.red = (n,
                    float((us.mean() - half) / half),
                    float((cols.max() - cols.min() + 1) / mask.shape[1]),
                    float((vs.mean() - vhalf) / vhalf),  # -1 top .. +1 bottom
                    float(mask.shape[1]) / mask.shape[0])  # aspect, width/height
        self.red_seen = self.now()
        self.get_logger().info(
            "camera sees red: %d px, offset %+.2f, width %.2f of frame"
            % self.red[:3], throttle_duration_sec=3.0)

    def red_in_way(self):
        """The red sphere is in view and big enough to be close by."""
        return (self.g("use_camera") and not self.red_done and self.red_fresh()
                and self.red[2] >= self.g("red_priority_width"))

    def divert_to_red(self):
        """Drop whatever is going on and deal with the red sphere first.

        It sits below the laser plane, so neither the costmap nor the obstacle
        avoidance can see it - if the robot carries on, it drives into it.
        """
        self.cancel_nav()
        if self.target is not None and not self.red_mode:
            # hand the laser target back so it is fetched afterwards
            self.attempted = [a for a in self.attempted
                              if math.hypot(a[0] - self.target[0],
                                            a[1] - self.target[1]) > 0.05]
        self.get_logger().info("red sphere close by - dealing with it first")
        self.fork(self.g("fork_down"))
        self.tine(self.g("tine_in"))
        self.jaw(self.g("jaw_rest"))
        self.red_mode = True
        self.target = None
        self.stop()
        self.go("CENTRE_RED")

    def red_fresh(self):
        return self.red is not None and (self.now() - self.red_seen) < 1.0

    def pose(self):
        try:
            t = self.tfbuf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def drive(self, lin, ang):
        """Publish a rate-limited velocity.

        Commands are ramped rather than stepped, and the limits are halved
        again for a heavy load.  This is what stops the robot braking hard
        enough to lock its wheels and let the load slide out of the forks.
        """
        dt = 0.1
        k = self.g("heavy_accel_scale") if self.heavy() else 1.0
        dl = self.g("max_accel") * k * dt
        da = self.g("max_ang_accel") * k * dt
        self.cur_lin += max(-dl, min(dl, lin - self.cur_lin))
        self.cur_ang += max(-da, min(da, ang - self.cur_ang))
        t = Twist()
        t.linear.x = self.cur_lin
        t.angular.z = self.cur_ang
        self.pub_cmd.publish(t)

    def stop(self):
        self.drive(0.0, 0.0)

    def jaw(self, v):
        self.pub_jaw.publish(Float64(data=float(v)))

    def tine(self, v):
        self.pub_tine.publish(Float64(data=float(v)))

    def fork(self, v):
        self.pub_fork.publish(Float64(data=float(v)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        self.state = state
        self.t_state = self.now()
        self.spin_latch = False    # each state decides its own turning
        self.spinning = False
        msg = String()
        msg.data = state
        self.pub_status.publish(msg)
        self.get_logger().info("--> %s" % state)

    def elapsed(self):
        return self.now() - self.t_state

    # --------------------------------------------------------- target choice

    def is_done(self, x, y):
        bx, by = self.g("bay_x"), self.g("bay_y")
        if math.hypot(x - bx, y - by) <= self.g("bay_done_radius"):
            return True
        return any(math.hypot(x - dx, y - dy) <= self.g("done_tol")
                   for dx, dy in self.done + self.attempted)

    def pick_target(self, rx, ry):
        cand = [o for o in self.objects if not self.is_done(o[0], o[1])]
        if not cand:
            return None
        if self.g("target_order") == "largest":
            return max(cand, key=lambda o: o[2])
        return min(cand, key=lambda o: math.hypot(o[0] - rx, o[1] - ry))

    def staging_pose(self, obj):
        """Standoff pose behind the object, on the far side from the bay.

        The robot ends up facing the object with the bay beyond it, so driving
        forward from here carries the object toward the bay.
        """
        ox, oy, r = obj
        bx, by = self.g("bay_entry_x"), self.g("bay_entry_y")
        ux, uy = bx - ox, by - oy
        n = math.hypot(ux, uy)
        if n < 1e-6:
            ux, uy, n = 1.0, 0.0, 1.0
        ux, uy = ux / n, uy / n
        d = self.g("standoff") + r
        best = math.atan2(uy, ux)
        # The ideal staging spot is straight behind the object on the line to
        # the bay.  If that spot, or the straight run in with the tines out,
        # passes close to a pillar or wall in the saved map, swing round the
        # object in 15 degree steps until both are clear.
        if self.map_blocked is not None:
            spot = self.blocked_grid(self.g("stage_clearance"))
            for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8, 10, -10, 12):
                h = best + math.radians(15.0 * k)
                cx, cy = ox - math.cos(h) * d, oy - math.sin(h) * d
                if not self.grid_free(spot, cx, cy):
                    continue
                if not self.line_clear(cx, cy, ox, oy, self.g("approach_clearance"),
                                       skip1=r + 0.05):
                    continue
                if k != 0 and self.stage_note != (round(ox, 1), round(oy, 1)):
                    self.stage_note = (round(ox, 1), round(oy, 1))
                    self.get_logger().info(
                        "straight-behind staging spot is near a pillar - approaching "
                        "from %+d deg instead" % (15 * k))
                best = h
                break
        sx, sy = ox - math.cos(best) * d, oy - math.sin(best) * d
        # forks must point along the approach, and the forks are on base_link
        # -X, so base_link +X points the other way
        heading = best
        base_yaw = wrap(heading + math.pi) if self.g("forks_first") else heading
        return sx, sy, base_yaw, heading

    # ---------------------------------------------------------------- Nav2

    def send_nav(self, x, y, yaw):
        if not self.nav.server_is_ready():
            self.get_logger().warn("navigate_to_pose not available yet")
            return False
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(x)
        g.pose.pose.position.y = float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.nav_result = None
        fut = self.nav.send_goal_async(g)
        fut.add_done_callback(self.on_nav_accepted)
        self.get_logger().info("Nav2 goal: (%.2f, %.2f) yaw %.0f deg"
                               % (x, y, math.degrees(yaw)))
        return True

    def on_nav_accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().warn("Nav2 rejected the goal")
            self.nav_result = "rejected"
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(self.on_nav_done)

    def on_nav_done(self, fut):
        # Only a genuine success counts.  Treating every result as success is
        # what let a goal outside the arena "arrive" and then grip thin air.
        st = fut.result().status
        self.nav_result = "done" if st == GoalStatus.STATUS_SUCCEEDED else "failed"
        self.nav_handle = None

    def cancel_nav(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def head_to(self, tx, ty, rx, ry, ryaw, speed, avoid=False, turn=None,
                back=False):
        """Point the travel direction at (tx, ty) and drive.

        Turning and driving are blended rather than alternated, and the
        angular rate is capped: a sharp turn with the load hanging out in
        front sets the whole robot swinging side to side.

        back=True drives chassis-first, with the forks trailing.
        """
        sgn = -self.sgn if back else self.sgn
        tmax = self.g("turn_speed") if turn is None else turn
        want = math.atan2(ty - ry, tx - rx)
        if sgn < 0:
            want = wrap(want + math.pi)
        err = wrap(want - ryaw)

        # Once a turn on the spot has started, finish it (down to 0.15 rad)
        # before driving on.  Without this the robot turned a little, crept
        # forward, needed to turn again, backed off for the pillar, and so on -
        # rocking back and forth between two pillars with the big sphere.
        if abs(err) > 0.60 or (self.spin_latch and abs(err) > 0.15):
            self.spin_latch = True
            self.spinning = True
            turn_err = err
            # Turning on the spot swings the forks and the load through a
            # circle the size of the fork reach.  If the short way round would
            # clip a pillar, try the long way round; if both would, back
            # straight out first (the way the robot came in is clear).
            if (self.state in ("CARRY", "CARRY_LINE")
                    and self.backoff_used < self.g("backoff_limit")
                    and self.fork_sweep_hits(rx, ry, ryaw, want)):
                long_way = err - math.copysign(2.0 * math.pi, err)
                if not self.fork_sweep_hits(rx, ry, ryaw, want, turn=long_way):
                    turn_err = long_way
                    self.get_logger().info(
                        "turning the long way round to keep the load off a pillar",
                        throttle_duration_sec=5.0)
                elif self.behind_clear(rx, ry, ryaw):
                    self.backoff_used += 0.1
                    self.get_logger().info(
                        "forks would swing into a pillar - backing out before turning",
                        throttle_duration_sec=3.0)
                    self.drive(-self.sgn * 0.06, 0.0)
                    return
            self.drive(0.0, max(-tmax, min(tmax, 0.8 * turn_err)))
            return
        self.spin_latch = False
        self.spinning = False

        bias = self.avoid_bias(sgn) if avoid else 0.0
        # ease forward speed off as the heading error grows, instead of
        # stopping dead and spinning
        lin = speed * max(0.30, math.cos(err))
        if bias != 0.0:
            # something is in the way: slow down and steer around it rather
            # than driving into it.  A collision spins the drive wheels against
            # a stuck chassis, which corrupts the odometry and tears the map.
            lin *= 0.5
        self.drive(sgn * lin,
                   max(-tmax, min(tmax, 0.8 * err + bias)))

    def jaw_for_release(self):
        """Open only as far as the object needs, not to full width."""
        if self.target is None:
            return self.g("jaw_wide")
        gap = 2.0 * self.target[2] + self.g("release_clearance")
        cmd = self.g("jaw_grip") - (gap - self.g("jaw_gap_closed")) \
            / self.g("jaw_gap_scale")
        return max(self.g("jaw_wide"), min(self.g("jaw_grip"), cmd))

    def heavy(self):
        return self.target is not None and self.target[2] > self.g("heavy_radius")

    # ------------------------------------------------------- carry planning

    def load_static_map(self):
        path = os.path.expanduser(self.g("static_map_file"))
        try:
            meta = yaml.safe_load(open(path))
            img_path = meta["image"]
            if not os.path.isabs(img_path):
                img_path = os.path.join(os.path.dirname(path), img_path)
            img = read_pgm(img_path)
        except Exception as e:
            self.get_logger().warn(
                "no map for route planning (%s) - carries will go direct" % e)
            return
        if int(meta.get("negate", 0)):
            img = 1.0 - img
        self.map_blocked = np.flipud(~(img >= 0.9))   # occupied or unknown
        self.map_res = float(meta["resolution"])
        self.map_ox = float(meta["origin"][0])
        self.map_oy = float(meta["origin"][1])
        self.get_logger().info("route planning map loaded: %dx%d at %.3f m/cell"
                               % (self.map_blocked.shape[1],
                                  self.map_blocked.shape[0], self.map_res))

        # measure the bay: walk from the bay point back along the centre line
        # until the back wall
        ux, uy = self.bay_axis()
        bx, by = self.g("bay_x"), self.g("bay_y")
        H, W = self.map_blocked.shape
        d = 0.0
        while d < 2.5:
            d += self.map_res / 2
            cx = int((bx - ux * d - self.map_ox) / self.map_res)
            cy = int((by - uy * d - self.map_oy) / self.map_res)
            if not (0 <= cx < W and 0 <= cy < H) or self.map_blocked[cy, cx]:
                break
        if d > 0.1:
            self.bay_back = d
        self.get_logger().info("bay back wall is %.2f m behind the bay point"
                               % self.bay_back)

        # and its usable depth: from the back wall outwards, the bay continues
        # for as long as there is side wall on both sides
        px, py = -uy, ux
        wx0, wy0 = bx - ux * self.bay_back, by - uy * self.bay_back

        def wall_within(x, y, dx, dy, reach=0.8):
            s = 0.0
            while s < reach:
                s += self.map_res
                cx = int((x + dx * s - self.map_ox) / self.map_res)
                cy = int((y + dy * s - self.map_oy) / self.map_res)
                if not (0 <= cx < W and 0 <= cy < H) or self.map_blocked[cy, cx]:
                    return True
            return False

        depth = 0.05
        while depth < 3.0:
            x, y = wx0 + ux * depth, wy0 + uy * depth
            if not (wall_within(x, y, px, py) and wall_within(x, y, -px, -py)):
                break
            depth += self.map_res
        self.bay_len = depth
        self.get_logger().info("bay is %.2f m deep from back wall to mouth" % depth)
        # build the collision grids now, not in the middle of a manoeuvre
        for c in (self.g("sweep_clearance"), self.g("red_path_clearance"),
                  self.g("red_stage_clearance"), self.g("stage_clearance"),
                  self.g("approach_clearance")):
            self.blocked_grid(c)

    def plan_route(self, rx, ry, gx, gy):
        """Route from the robot to (gx, gy) that keeps the load clear of
        every pillar and wall.  Tries the full clearance first and only
        tightens it if there is no other way through."""
        if self.map_blocked is None:
            return None
        base = self.g("heavy_carry_clearance") if self.heavy() \
            else self.g("carry_clearance")
        cell = self.g("plan_cell")
        cs = self.map_res * cell
        for clr in (base, base - 0.10, base - 0.20, base - 0.30):
            key = round(clr, 2)
            if key not in self.inflate_cache:
                self.inflate_cache[key] = inflate(self.map_blocked, self.map_res,
                                                  clr, cell)
            path = astar(self.inflate_cache[key], cs, self.map_ox, self.map_oy,
                         (rx, ry), (gx, gy), 0.8, 0.6)
            if path:
                self.get_logger().info(
                    "carry route planned: %d points, keeping %.2f m from "
                    "pillars and walls" % (len(path), clr))
                return path
        self.get_logger().warn("no clear carry route found - going direct")
        return None

    def publish_plan(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.plan:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_plan.publish(msg)

    def pursue(self, rx, ry, lookahead):
        """Pure pursuit: aim at a point a fixed distance ahead on the route.

        Aiming at a point ahead, rather than at each corner in turn, rounds
        the corners off - the robot never stops to spin in place mid-route,
        which would swing the load sideways into whatever it was avoiding.
        """
        pts = self.plan
        best, bi = 1e9, self.plan_i
        for i in range(self.plan_i, min(len(pts), self.plan_i + 40)):
            d = math.hypot(pts[i][0] - rx, pts[i][1] - ry)
            if d < best:
                best, bi = d, i
        self.plan_i = bi
        for i in range(bi, len(pts)):
            if math.hypot(pts[i][0] - rx, pts[i][1] - ry) >= lookahead:
                return pts[i]
        return pts[-1]

    def hold_dist(self, r):
        """Distance from base_footprint to the centre of a held object.

        The big sphere is held deep, against the carriage, gripped at its
        equator.  Small objects are held at the tine tips: the tines then do
        not stick out past them, so they can be set down right against the
        back wall of the bay.
        """
        if self.hold_override is not None:
            return self.hold_override
        if r > self.g("heavy_radius"):
            return self.g("jaw_offset") + r
        return self.g("tine_reach") - r - self.g("tip_margin")

    def grip_height(self):
        """Fork height that puts the jaw pads at the object's widest point.

        Gripping a large sphere below its equator turns the jaws into a
        wedge: as they close, the curve pushes the ball up onto the tines,
        where nothing holds it.  Gripped at the equator, the jaws squeeze
        straight inwards and the ball stays put.
        """
        if not self.heavy():
            return self.g("fork_down")
        return max(0.0, min(0.35, self.target[2] - self.g("pad_centre_z")))

    def spd(self, base):
        """Scale a speed down when carrying something heavy."""
        return base * (self.g("heavy_scale") if self.heavy() else 1.0)

    def bay_axis(self):
        """Unit vector pointing out of the bay through its opening."""
        ux = self.g("bay_entry_x") - self.g("bay_x")
        uy = self.g("bay_entry_y") - self.g("bay_y")
        n = math.hypot(ux, uy) or 1.0
        return ux / n, uy / n

    def avoid_bias(self, sgn=None):
        """Angular nudge away from whatever is ahead, from /scan alone.

        Returns 0.0 when the path is clear.  When travelling forks-first,
        returns are ignored closer than avoid_ignore, because that is the
        object being carried.  Travelling chassis-first there is no load in
        the way, so nothing is ignored.
        """
        sc = self.scan
        if sc is None:
            return 0.0
        if sgn is None:
            sgn = self.sgn
        travel = 0.0 if sgn > 0 else math.pi
        half = self.g("avoid_halfangle")
        near = self.g("avoid_near")
        ign = self.g("avoid_ignore") if sgn == self.sgn else 0.0
        left = right = 0.0
        a = sc.angle_min
        for r in sc.ranges:
            off = wrap(a - travel)
            a += sc.angle_increment
            if abs(off) > half or not (ign < r < near):
                continue
            w = (near - r) / near
            if off > 0:
                left += w
            else:
                right += w
        if left == 0.0 and right == 0.0:
            return 0.0
        # turn away from the busier side
        return -self.g("avoid_gain") * (left - right) / max(1.0, left + right)

    def red_range(self):
        """Floor distance from base_footprint to the red sphere, from the row
        it appears at in the image.  Only meaningful once it is centred."""
        _, _, _, vrow, aspect = self.red
        f = 1.0 / math.tan(self.g("cam_hfov") / 2.0)      # in half-widths
        below = math.atan(vrow / (f * aspect))            # angle below the axis
        dep = math.radians(self.g("cam_pitch_deg")) + below
        if dep <= 0.02:
            return None
        drop = self.g("cam_height") - self.g("red_radius")
        return self.g("cam_forward") + drop / math.tan(dep)

    def blocked_grid(self, clearance):
        key = ("red", round(clearance, 2))
        if key not in self.inflate_cache:
            self.inflate_cache[key] = inflate(self.map_blocked, self.map_res,
                                              clearance, 1)
        return self.inflate_cache[key]

    def grid_free(self, grid, x, y):
        cx = int((x - self.map_ox) / self.map_res)
        cy = int((y - self.map_oy) / self.map_res)
        H, W = grid.shape
        return 0 <= cx < W and 0 <= cy < H and not grid[cy, cx]

    def line_clear(self, x0, y0, x1, y1, clearance, skip0=0.0, skip1=0.0):
        """True if the straight line between two points keeps `clearance` from
        everything in the saved map (ignoring the first skip0 and last skip1
        metres, where the robot or the sphere already is)."""
        grid = self.blocked_grid(clearance)
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            return True
        s = skip0
        while s <= L - skip1:
            if not self.grid_free(grid, x0 + (x1 - x0) * s / L,
                                  y0 + (y1 - y0) * s / L):
                return False
            s += self.map_res
        return True

    def red_staging(self, bx, by, rx, ry):
        """A clear spot red_stage_dist from the sphere, with a clear straight
        run to it, nearest the robot.  Returns (x, y, base_yaw) or None."""
        stand = self.blocked_grid(self.g("red_stage_clearance"))
        d = self.g("red_stage_dist")
        best = None
        for k in range(24):
            a = 2.0 * math.pi * k / 24
            for dd in (d, d + 0.3, d - 0.2):
                sx, sy = bx + math.cos(a) * dd, by + math.sin(a) * dd
                if not self.grid_free(stand, sx, sy):
                    continue
                if not self.line_clear(sx, sy, bx, by,
                                       self.g("red_path_clearance"),
                                       skip1=self.g("red_radius") + 0.15):
                    continue
                cost = math.hypot(sx - rx, sy - ry)
                if best is None or cost < best[0]:
                    face = math.atan2(by - sy, bx - sx)       # forks to the ball
                    yaw = wrap(face + math.pi) if self.g("forks_first") else face
                    best = (cost, sx, sy, yaw)
                break
        return None if best is None else best[1:]

    def red_needs_detour(self, rx, ry, ryaw):
        """Called with the red sphere centred.  If the straight run to it goes
        through a wall, send Nav2 round and return True."""
        if self.map_blocked is None or self.red_stages >= self.g("red_max_stages"):
            return False
        rng = self.red_range()
        if rng is None:
            return False
        dx, dy = math.cos(ryaw) * self.sgn, math.sin(ryaw) * self.sgn
        bx, by = rx + dx * rng, ry + dy * rng
        clear = self.line_clear(rx, ry, bx, by, self.g("red_path_clearance"),
                                skip0=0.45, skip1=self.g("red_radius") + 0.15)
        if clear and rng <= self.g("red_open_dist"):
            return False                  # close and clear: open and go in
        st = self.red_staging(bx, by, rx, ry)
        if clear:
            self.get_logger().info(
                "red sphere about %.1f m away at (%.2f, %.2f) - Nav2 to a "
                "staging spot first, forks closed" % (rng, bx, by))
        else:
            self.get_logger().warn(
                "red sphere about %.1f m away at (%.2f, %.2f), but a wall is in "
                "the way - going round with Nav2" % (rng, bx, by))
        if st is None:
            self.get_logger().warn("no clear spot found near it - trying direct")
            return False
        self.red_stages += 1
        self.red_goal = st
        self.nav_sent = False
        self.fork(self.g("fork_down"))
        self.tine(self.g("tine_in"))
        self.jaw(self.g("jaw_rest"))
        self.go("STAGE_RED")
        return True

    def fork_sweep_hits(self, rx, ry, yaw0, yaw1, turn=None):
        """Would turning on the spot from yaw0 to yaw1 swing the forks, or
        the load on them, into anything in the saved map?"""
        if self.map_blocked is None:
            return False
        grid = self.blocked_grid(self.g("sweep_clearance"))
        reach = self.g("tine_reach") + 0.05
        if self.target is not None:
            reach = max(reach, self.hold_dist(self.target[2]) + self.target[2] + 0.05)
        half = self.g("fork_half_width")
        if self.target is not None:
            half = max(half, self.target[2] + 0.03)
        if turn is None:
            turn = wrap(yaw1 - yaw0)
        n = max(1, int(abs(turn) / 0.05))
        for i in range(n + 1):
            a = yaw0 + turn * i / n
            fa = a + math.pi if self.g("forks_first") else a
            cx, cy = math.cos(fa), math.sin(fa)
            d = 0.30
            while d <= reach:
                for l in (-half, 0.0, half):
                    if not self.grid_free(grid, rx + cx * d - cy * l,
                                          ry + cy * d + cx * l):
                        return True
                d += 0.05
        return False

    def behind_clear(self, rx, ry, ryaw):
        """Room to back straight out, chassis first, away from the forks?"""
        if self.map_blocked is None:
            return True
        grid = self.blocked_grid(self.g("sweep_clearance"))
        a = ryaw if self.g("forks_first") else ryaw + math.pi
        cx, cy = math.cos(a), math.sin(a)
        d = 0.20
        while d <= 0.55:
            for l in (-0.20, 0.0, 0.20):
                if not self.grid_free(grid, rx + cx * d - cy * l,
                                      ry + cy * d + cx * l):
                    return False
            d += 0.05
        return True

    def stalled(self, rx, ry, limit):
        if self.last_xy is None:
            self.last_xy, self.last_move = (rx, ry), self.now()
        if math.hypot(rx - self.last_xy[0], ry - self.last_xy[1]) > self.g("stall_dist") \
                or self.spinning:
            # a deliberate turn on the spot is progress, not a stall
            self.last_xy, self.last_move = (rx, ry), self.now()
        return (self.now() - self.last_move) > limit

    def carried_xy(self, rx, ry, ryaw):
        """Where the held object is: out in front of the robot."""
        reach = self.hold_dist(self.target[2])
        return (rx + math.cos(ryaw) * self.sgn * reach,
                ry + math.sin(ryaw) * self.sgn * reach)

    # ------------------------------------------------------------ main loop

    def tick(self):
        if self.manual:
            return            # teleop is driving; publish nothing at all
        rp = self.pose()
        if rp is None:
            return
        rx, ry, ryaw = rp
        s = self.state

        if s == "WAIT":
            self.stop()
            lidar_finished = (self.lidar_delivered >= self.g("lidar_objects")
                              or self.lidar_exhausted)
            red_finished = self.red_done or not self.g("use_camera")
            # finish only on real deliveries - a failed attempt never counts
            if lidar_finished and red_finished:
                if self.g("return_home"):
                    self.get_logger().info("all objects delivered - returning to the start pad")
                    self.fork(self.g("fork_down"))
                    self.tine(self.g("tine_in"))
                    self.jaw(self.g("jaw_rest"))
                    self.nav_sent = False
                    self.go("HOME_NAV")
                else:
                    self.go("FINISHED")
                return
            if self.red_in_way():
                self.divert_to_red()
                return

            t = self.pick_target(rx, ry)
            if t is not None:
                self.target = t
                self.hold_override = None
                self.get_logger().info(
                    "target: (%.2f, %.2f) d=%.2fm" % (t[0], t[1], 2 * t[2]))
                self.fork(self.g("fork_down"))
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_rest"))
                self.attempted.append((t[0], t[1]))
                self.nav_sent = False
                self.red_mode = False
                self.go("STAGE")
            elif (self.g("use_camera") and not self.red_done
                  and lidar_finished and self.elapsed() > 6.0):
                # the laser-visible objects are delivered; what is left is the
                # small sphere, which sits below the scan plane
                self.get_logger().info(
                    "laser-visible objects delivered - hunting the red sphere "
                    "with the camera")
                self.fork(self.g("fork_down"))
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_rest"))
                self.red_mode = True
                self.go("SEARCH_RED")
            elif self.elapsed() > 8.0:
                # nothing confirmed from here - go and look instead of sitting
                self.go("SEARCH_LIDAR")

        elif s == "STAGE":
            # watch for the red sphere the whole way - the laser and the
            # costmap cannot see it, so this is the only thing that will
            if self.red_in_way():
                self.divert_to_red()
                return
            sx, sy, byaw, _ = self.staging_pose(self.target)
            if not self.nav_sent:
                if self.now() < self.retry_at:
                    return
                if self.send_nav(sx, sy, byaw):
                    self.nav_sent = True
                return
            if self.nav_result is None and self.elapsed() > self.g("stage_timeout"):
                # Nav2 has been trying for too long - typically swaying back and
                # forth near a goal it cannot settle on.  Give up on this goal.
                self.get_logger().warn(
                    "Nav2 could not reach the staging pose in %.0f s - cancelling"
                    % self.g("stage_timeout"))
                self.cancel_nav()
                self.nav_result = "failed"
            if self.nav_result is not None:
                if self.nav_result == "rejected":
                    # back off rather than hammering Nav2 ten times a second
                    self.get_logger().warn("staging goal rejected - retrying in 3 s")
                    self.nav_sent = False
                    self.retry_at = self.now() + 3.0
                    return
                if self.nav_result == "failed":
                    # try the same object again a couple of times (Nav2 often
                    # gets there on a second go, especially once AMCL has
                    # settled), and only then give up on it
                    tx, ty = self.target[0], self.target[1]
                    n = 1
                    for i, (fx, fy, c) in enumerate(self.stage_fails):
                        if math.hypot(fx - tx, fy - ty) < 0.5:
                            n = c + 1
                            self.stage_fails[i] = (fx, fy, n)
                            break
                    else:
                        self.stage_fails.append((tx, ty, 1))
                    self.stop()
                    self.target = None
                    if n < 3:
                        self.get_logger().warn(
                            "could not reach the staging pose - will try again "
                            "(%d of 3)" % n)
                        self.attempted = [a for a in self.attempted
                                          if math.hypot(a[0] - tx, a[1] - ty) > 0.5]
                        self.retry_at = self.now() + 5.0
                    else:
                        self.get_logger().warn(
                            "could not reach the staging pose 3 times - giving up "
                            "on this object")
                    self.go("WAIT")
                    return
                self.stop()
                self.go("ALIGN")

        elif s == "ALIGN":
            # The detector occasionally reports a short-lived phantom off the
            # edge of a pillar.  By the time the robot has driven here, a real
            # object is still in the list and a phantom is not - so check.
            near = [o for o in self.objects
                    if math.hypot(o[0] - self.target[0], o[1] - self.target[1]) < 0.6]
            if not near:
                self.get_logger().warn("target is no longer detected - abandoning it")
                self.stop()
                self.target = None
                self.go("WAIT")
                return
            self.target = min(near, key=lambda o: math.hypot(o[0] - self.target[0],
                                                             o[1] - self.target[1]))
            ox, oy, _ = self.target
            want = math.atan2(oy - ry, ox - rx)
            if self.g("forks_first"):
                want = wrap(want + math.pi)
            err = wrap(want - ryaw)
            if abs(err) > self.g("yaw_tol"):
                self.drive(0.0, max(-self.g("turn_speed"),
                                    min(self.g("turn_speed"), 1.2 * err)))
            else:
                self.stop()
                self.go("OPEN")

        elif s == "OPEN":
            self.jaw(self.g("jaw_wide"))
            self.tine(self.g("tine_out"))
            # a heavy sphere is gripped at its equator, so raise the fork to
            # that height now, before going in
            self.fork(self.grip_height())
            self.stop()
            if self.elapsed() > (3.5 if self.heavy() else 2.0):
                self.approach_from = (rx, ry)
                self.go("APPROACH")

        elif s == "APPROACH":
            # Keep refreshing the target from the live detections and steer all
            # the way in.  Driving a fixed straight line leaves any lateral
            # error uncorrected, which is what put the ball against one tine
            # instead of between both.
            near = [o for o in self.objects
                    if math.hypot(o[0] - self.target[0],
                                  o[1] - self.target[1]) < 0.5]
            committed = (math.hypot(self.target[0] - rx, self.target[1] - ry)
                         - self.hold_dist(self.target[2])
                         <= self.g("approach_lock"))
            if near and not committed:
                self.target = min(near,
                                  key=lambda o: math.hypot(o[0] - self.target[0],
                                                           o[1] - self.target[1]))
            ox, oy, r = self.target
            d_now = math.hypot(ox - rx, oy - ry)
            want = self.hold_dist(r)

            if d_now > want and self.elapsed() >= 35.0:
                # never got there - this was not a real object.  Do NOT grip:
                # gripping thin air is what produced a fake "delivery".
                self.get_logger().warn("could not reach the object - abandoning it")
                self.stop()
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_rest"))
                self.target = None
                self.go("WAIT")
                return
            if d_now > want:
                remaining = d_now - want
                ease = max(0.35, min(1.0, remaining / 0.30))
                if remaining <= self.g("approach_lock"):
                    # committed: hold the heading and run straight in
                    self.drive(self.sgn * self.g("approach_speed") * ease, 0.0)
                else:
                    bearing = math.atan2(oy - ry, ox - rx)
                    if self.g("forks_first"):
                        bearing = wrap(bearing + math.pi)
                    err = wrap(bearing - ryaw)
                    self.drive(self.sgn * self.g("approach_speed") * ease,
                               max(-0.30, min(0.30,
                                              self.g("approach_turn_gain") * err)))
            else:
                self.stop()
                self.go("GRIP")

        elif s == "GRIP":
            # close gradually: a slow squeeze lets the object settle centred
            # between the pads instead of being knocked or levered upwards
            dur = self.g("heavy_grip_close_sec") if self.heavy() \
                else self.g("grip_close_sec")
            k = min(1.0, self.elapsed() / dur)
            self.jaw(self.g("jaw_wide") + (self.g("jaw_grip") - self.g("jaw_wide")) * k)
            self.stop()
            if self.elapsed() > dur + 1.0:
                self.go("LIFT")

        elif s == "LIFT":
            # every load is lifted.  The heavy sphere is already held at its
            # equator, so it only goes up a little more from there.
            if self.heavy():
                self.fork(self.grip_height() + self.g("heavy_lift"))
            else:
                self.fork(self.g("fork_carry"))
            self.stop()
            if self.elapsed() > 2.0:
                self.last_xy = (rx, ry)
                self.last_move = self.now()
                self.plan = None          # plan afresh for this carry
                self.backoff_used = 0.0
                self.spin_latch = False
                self.go("CARRY")

        elif s == "CARRY":
            # leg 1: out to a point on the bay's centre line, well clear of it.
            # A heavy load goes chassis-first, so braking pushes it into the
            # carriage rather than out of the jaws.
            back = self.heavy() and self.g("heavy_reverse")
            ux, uy = self.bay_axis()
            d = self.g("axis_standoff")
            ax, ay = self.g("bay_x") + ux * d, self.g("bay_y") + uy * d

            # plan once per carry, on the saved map, around every pillar
            if self.plan is None:
                route = self.plan_route(rx, ry, ax, ay)
                self.plan = route if route else [(ax, ay)]
                self.plan_i = 0
                self.publish_plan()

            if math.hypot(ax - rx, ay - ry) <= self.g("entry_radius") \
                    or self.stalled(rx, ry, 10.0) or self.elapsed() > 240.0:
                self.stop()
                self.last_xy, self.last_move = (rx, ry), self.now()
                self.go("TURN_IN" if back else "CARRY_LINE")
                return

            # look ahead roughly as far as the load sits, so the load itself
            # tracks the planned route rather than cutting the corners
            look = max(0.60, self.hold_dist(self.target[2]) + 0.15)
            wx, wy = self.pursue(rx, ry, look)
            self.head_to(wx, wy, rx, ry, ryaw, self.spd(self.g("carry_speed")),
                         avoid=True, turn=self.spd(self.g("carry_turn_speed")),
                         back=back)

        elif s == "TURN_IN":
            # Bring the forks round to face the bay, very slowly.  Done out here,
            # 2.2 m from the bay, not at the mouth: the load swings through a
            # circle of almost a metre while turning and would clip the bay
            # walls if it turned any closer.
            ux, uy = self.bay_axis()
            travel = math.atan2(-uy, -ux)              # into the bay
            want = wrap(travel + math.pi) if self.sgn < 0 else travel
            err = wrap(want - ryaw)
            if abs(err) <= 0.05 or self.elapsed() > 60.0:
                self.stop()
                self.last_xy, self.last_move = (rx, ry), self.now()
                self.go("CARRY_LINE")
                return
            ht = self.g("heavy_turn_speed")
            self.drive(0.0, max(-ht, min(ht, 0.8 * err)))

        elif s == "CARRY_LINE":
            # leg 2: straight down the centre line to the mouth
            ex, ey = self.g("bay_entry_x"), self.g("bay_entry_y")
            if math.hypot(ex - rx, ey - ry) <= self.g("entry_radius") * 0.8 \
                    or self.stalled(rx, ry, 8.0) or self.elapsed() > 60.0:
                self.stop()
                self.last_xy, self.last_move = (rx, ry), self.now()
                self.go("CARRY_IN")
                return
            self.head_to(ex, ey, rx, ry, ryaw,
                         self.spd(self.g("approach_speed") * 2.0), avoid=True,
                         turn=self.spd(self.g("carry_turn_speed")))

        elif s == "CARRY_IN":
            # leg 3: in through the opening.  No avoidance here - the bay walls
            # are supposed to be close.
            #
            # The bay is packed from the back wall outwards.  Each object goes
            # as deep as it can without touching the wall or the object already
            # there, which leaves the most room for whatever comes next.
            ux, uy = self.bay_axis()
            wx0 = self.g("bay_x") - ux * self.bay_back     # back wall, centre line
            wy0 = self.g("bay_y") - uy * self.bay_back
            r = self.target[2]
            gap = self.g("bay_gap")
            beyond = self.g("tine_reach") - self.hold_dist(r)
            want = max(self.bay_fill + gap + r,            # clear of the last one
                       max(r, beyond) + gap)               # clear of the wall
            delivered = self.lidar_delivered + (1 if self.red_done else 0)
            if self.bay_len is not None and delivered >= 2:
                # last object: make sure all of it is well past the yellow line
                inner = self.bay_len - self.g("strip_width") - self.g("last_push")
                if want + r > inner:
                    if self.elapsed() < 0.15:
                        self.get_logger().info(
                            "last object - pushing it %.2f m further in so it is "
                            "clearly past the yellow line" % (want + r - inner))
                    want = max(max(r, beyond) + gap, inner - r)
            tx, ty = wx0 + ux * want, wy0 + uy * want

            cx, cy = self.carried_xy(rx, ry, ryaw)
            depth = (cx - wx0) * ux + (cy - wy0) * uy      # object, from the wall
            if depth <= want + 0.03 \
                    or self.stalled(rx, ry, self.g("stall_sec")) \
                    or self.elapsed() > 60.0:
                self.stop()
                self.drop_depth = depth
                self.get_logger().info(
                    "set down %.2f m from the back wall (planned %.2f)" % (depth, want))
                if self.bay_len is not None and depth + r > self.bay_len:
                    self.get_logger().warn(
                        "this object sticks %.2f m out of the %.2f m deep bay"
                        % (depth + r - self.bay_len, self.bay_len))
                self.go("RELEASE")
                return
            # taper the speed over the last metre: a heavy load that is still
            # moving when the robot stops will push it onward and scrub
            taper = max(0.30, min(1.0, (depth - want) / 1.00))
            self.head_to(tx, ty, rx, ry, ryaw,
                         max(0.03, self.spd(self.g("approach_speed") * 1.2) * taper),
                         turn=self.spd(self.g("carry_turn_speed")))

        elif s == "RELEASE":
            t = self.elapsed()
            if t < 2.0:
                # stand still first and let a heavy load settle
                self.stop()
            elif self.heavy() and t < 6.5:
                # Big sphere: open the jaws FIRST, then lower the empty fork.
                # Lowering while still gripping pressed the ball into the floor
                # and levered the robot's front end up.
                self.tine(self.g("tine_out"))
                self.stop()
                if t < 4.5:
                    self.jaw(self.g("jaw_wide"))
                else:
                    self.jaw(self.g("jaw_wide"))
                    self.fork(self.g("fork_down"))
            elif t < 4.0:
                # set it down before letting go, so it does not drop or roll
                self.fork(self.g("fork_down"))
                self.stop()
            elif t < 6.5:
                # open fully and keep the tines extended, so the load is
                # clear of every surface before the robot backs off
                self.tine(self.g("tine_out"))
                self.jaw(self.g("jaw_wide") if self.g("release_full_open")
                         else self.jaw_for_release())
                self.stop()
            elif t < 11.0:
                self.tine(self.g("tine_out"))
                self.drive(-self.sgn * self.g("approach_speed") * 1.5, 0.0)
            else:
                self.stop()
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_rest"))
                self.done.append((self.target[0], self.target[1]))
                if self.drop_depth is not None:
                    # the next object stops short of this one
                    self.bay_fill = max(self.bay_fill,
                                        self.drop_depth + self.target[2])
                    self.drop_depth = None
                if self.red_mode:
                    self.red_done = True
                    self.red_mode = False
                    self.get_logger().info("delivered the red sphere")
                else:
                    self.lidar_delivered += 1
                    self.get_logger().info(
                        "delivered %d of %d laser-visible objects"
                        % (self.lidar_delivered, self.g("lidar_objects")))
                self.target = None
                self.hold_override = None
                self.go("WAIT")

        elif s == "SEARCH_LIDAR":
            self.target = None
            if self.red_in_way():
                self.divert_to_red()
                return
            if self.pick_target(rx, ry) is not None:
                self.stop()
                self.go("WAIT")
                return
            if self.elapsed() > self.g("lidar_search_timeout"):
                self.get_logger().info("nothing more the laser can find")
                self.stop()
                # move on to the camera stage even if fewer were found
                self.lidar_exhausted = True
                self.go("WAIT")
                return
            phase = self.elapsed() % 26.0
            if phase < 14.0:
                self.drive(0.0, self.g("red_search_speed"))
            else:
                self.head_to(rx + math.cos(ryaw) * self.sgn * 2.0,
                             ry + math.sin(ryaw) * self.sgn * 2.0,
                             rx, ry, ryaw, self.g("carry_speed"), avoid=True)

        elif s == "SEARCH_RED":
            if self.red_fresh():
                self.stop()
                self.go("CENTRE_RED")
                return
            if self.elapsed() > self.g("red_search_timeout"):
                self.get_logger().warn("gave up looking for the red sphere")
                self.red_done = True
                self.go("WAIT")
                return
            # sweep on the spot, and every so often move to a new vantage so a
            # pillar cannot hide the ball indefinitely
            phase = self.elapsed() % 26.0
            if phase < 20.0:
                self.drive(0.0, self.g("red_search_speed"))
            else:
                self.head_to(rx + math.cos(ryaw) * self.sgn * 2.0,
                             ry + math.sin(ryaw) * self.sgn * 2.0,
                             rx, ry, ryaw, self.g("carry_speed"), avoid=True)

        elif s == "CENTRE_RED":
            age = self.now() - self.red_seen if self.red is not None else 1e9
            if age > self.g("red_hold_sec"):
                self.go("SEARCH_RED")
                return
            off = self.red[1] * self.g("bearing_sign")
            if age > 0.3:
                # Lost it for a moment.  This happens when the sweep's own
                # momentum carries a ball that was seen at the edge of the
                # frame back out of view.  Stopping here (as before) left it
                # out of view until the 2 s timeout sent the robot back to the
                # sweep, which turns the other way - so it swung from side to
                # side for ever.  Instead keep turning slowly towards where
                # it was last seen, which brings it straight back into frame.
                self.drive(0.0, -0.20 if off > 0 else 0.20)
                return
            if abs(off) <= self.g("red_centre_tol"):
                self.stop()
                if self.red_needs_detour(rx, ry, ryaw):
                    return
                self.go("OPEN_RED")
                return
            self.drive(0.0, max(-self.g("turn_speed"),
                                min(self.g("turn_speed"),
                                    -self.g("red_turn_gain") * off)))

        elif s == "STAGE_RED":
            # Nav2 round the wall to a clear spot facing the red sphere, then
            # find it with the camera again and carry on as normal
            sx, sy, syaw = self.red_goal
            if not self.nav_sent:
                if self.now() >= self.retry_at and self.send_nav(sx, sy, syaw):
                    self.nav_sent = True
                return
            if self.nav_result is not None:
                if self.nav_result == "rejected":
                    self.nav_sent = False
                    self.retry_at = self.now() + 3.0
                    return
                if self.nav_result == "failed":
                    self.get_logger().warn("could not reach the red staging spot")
                self.stop()
                self.go("SEARCH_RED")

        elif s == "OPEN_RED":
            self.jaw(self.g("jaw_wide"))
            self.tine(self.g("tine_out"))
            self.stop()
            if self.elapsed() > 2.0:
                self.go("APPROACH_RED")

        elif s == "APPROACH_RED":
            if self.red_fresh():
                off = self.red[1] * self.g("bearing_sign")
                if self.red[2] >= self.g("red_grip_width"):
                    self.stop()
                    self.go("CREEP_RED")
                    return
                self.drive(self.sgn * self.g("red_approach_speed"),
                           max(-0.5, min(0.5, -self.g("red_turn_gain") * off)))
            elif self.now() - self.red_seen > 1.0:
                # it has dropped below the bottom of the frame, which means it
                # is close - finish the last stretch blind
                self.go("CREEP_RED")
            if self.elapsed() > 60.0:
                self.go("CREEP_RED")

        elif s == "CREEP_RED":
            if self.elapsed() < self.g("red_creep_sec"):
                self.drive(self.sgn * self.g("red_approach_speed"), 0.0)
            else:
                self.stop()
                reach = self.g("red_hold_dist")
                self.hold_override = reach
                self.target = (rx + math.cos(ryaw) * self.sgn * reach,
                               ry + math.sin(ryaw) * self.sgn * reach,
                               0.10)
                self.go("GRIP")

        elif s == "HOME_NAV":
            # Nav2 to a point lined up in front of the start pad, facing so
            # that the last stretch can be driven in reverse (chassis first)
            hx, hy, hyaw = self.g("home_x"), self.g("home_y"), self.g("home_yaw")
            a = self.g("home_approach")
            px, py = hx - math.cos(hyaw) * a, hy - math.sin(hyaw) * a
            if not self.nav_sent:
                if self.now() >= self.retry_at and self.send_nav(px, py, hyaw):
                    self.nav_sent = True
                return
            if self.nav_result is not None:
                if self.nav_result == "rejected":
                    self.nav_sent = False
                    self.retry_at = self.now() + 3.0
                    return
                self.stop()
                self.last_xy, self.last_move = (rx, ry), self.now()
                self.go("HOME_IN")

        elif s == "HOME_IN":
            # reverse straight onto the pad
            hx, hy = self.g("home_x"), self.g("home_y")
            hyaw = self.g("home_yaw")
            # how far is still to go along the pad's own heading
            togo = (hx - rx) * math.cos(hyaw) + (hy - ry) * math.sin(hyaw)
            if togo <= 0.03 or self.stalled(rx, ry, self.g("stall_sec")) \
                    or self.elapsed() > 40.0:
                self.stop()
                self.go("HOME_ALIGN")
                return
            self.head_to(hx, hy, rx, ry, ryaw,
                         max(0.03, min(self.g("approach_speed"), togo * 0.4)),
                         back=True)

        elif s == "HOME_ALIGN":
            # square up on the pad
            err = wrap(self.g("home_yaw") - ryaw)
            if abs(err) <= 0.03 or self.elapsed() > 20.0:
                self.stop()
                self.get_logger().info("parked on the start pad")
                self.go("FINISHED")
                return
            self.drive(0.0, max(-0.25, min(0.25, 0.8 * err)))

        elif s == "FINISHED":
            self.stop()


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
