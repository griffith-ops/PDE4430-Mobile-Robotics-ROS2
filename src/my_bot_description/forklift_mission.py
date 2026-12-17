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
  WAIT      wait for the detector to confirm a target that is not already done
  STAGE     Nav2 goal to a standoff pose BEHIND the object, forks facing it,
            positioned so that driving forward pushes the object toward the bay
  ALIGN     fine rotation so the forks point exactly at the object
  OPEN      jaws wide, tines extended
  APPROACH  creep forward (forks first) until the object sits between the jaws
  GRIP      close the jaws
  CARRY     drive to the bay under direct heading control
  RELEASE   open the jaws and back away
  DONE      remember this object, look for the next

Nav2 is used only for the long leg to the staging pose.  The approach, carry
and release are direct /cmd_vel control: once the object is held it sits right
in front of the robot, and Nav2's costmap would treat it as an obstacle and
refuse to move.

Topics in : /detected_markers, /scan, TF map->base_footprint
Topics out: /cmd_vel, /jaw_cmd, /tine_cmd, /fork_cmd, /mission_status
Action    : navigate_to_pose
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

import numpy as np
from std_msgs.msg import Float64, String
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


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
        p("fork_down", 0.0)
        p("fork_carry", 0.10)      # m - small lift to unload the object while
                                   #     carrying.  KEEP THIS SMALL: the fork
                                   #     carriage tops out at 328 mm and the
                                   #     laser plane is at 350 mm, so lifting
                                   #     more than ~0.02 m puts the carriage
                                   #     back into the scan and blinds SLAM
                                   #     forwards while the robot is driving.
        p("lift_max_radius", 0.22) # m - only lift objects smaller than this;
                                   #     the 600 mm sphere has only 25-37 mm of
                                   #     tipping margin if lifted, so it is
                                   #     carried on the ground instead

        # --- speeds ---------------------------------------------------------
        p("approach_speed", 0.08)
        p("carry_speed", 0.16)
        p("turn_speed", 0.45)
        p("yaw_tol", 0.06)         # rad
        p("done_tol", 0.80)        # m - detections this close to a finished
                                   #     object are the same object
        p("settle_sec", 1.0)
        p("max_objects", 3)
        p("target_order", "nearest")   # "nearest" or "largest"
        p("stall_sec", 5.0)        # s - no progress for this long = arrived
        p("stall_dist", 0.06)      # m - movement below this counts as stalled

        self.g = lambda n: self.get_parameter(n).value
        self.sgn = -1.0 if self.g("forks_first") else 1.0

        self.objects = []          # [(x, y, radius)] latest confirmed
        self.done = []             # [(x, y)] already delivered
        self.target = None
        self.state = "WAIT"
        self.t_state = 0.0
        self.nav_result = None
        self.nav_sent = False
        self.approach_from = None
        self.scan = None
        self.last_xy = None
        self.last_move = 0.0

        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

        self.create_subscription(MarkerArray, "/detected_markers", self.on_markers, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_jaw = self.create_publisher(Float64, "/jaw_cmd", 10)
        self.pub_tine = self.create_publisher(Float64, "/tine_cmd", 10)
        self.pub_fork = self.create_publisher(Float64, "/fork_cmd", 10)
        self.pub_status = self.create_publisher(String, "/mission_status", 10)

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

    def on_scan(self, msg):
        self.scan = msg

    def pose(self):
        try:
            t = self.tfbuf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def drive(self, lin, ang):
        t = Twist()
        t.linear.x = lin
        t.angular.z = ang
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
                   for dx, dy in self.done)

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
        bx, by = self.g("bay_x"), self.g("bay_y")
        ux, uy = bx - ox, by - oy
        n = math.hypot(ux, uy)
        if n < 1e-6:
            ux, uy, n = 1.0, 0.0, 1.0
        ux, uy = ux / n, uy / n
        d = self.g("standoff") + r
        sx, sy = ox - ux * d, oy - uy * d
        # forks must point along +u, and the forks are on base_link -X,
        # so base_link +X points along -u
        heading = math.atan2(uy, ux)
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
        handle.get_result_async().add_done_callback(self.on_nav_done)

    def on_nav_done(self, fut):
        self.nav_result = "done"

    # ------------------------------------------------------------ main loop

    def tick(self):
        rp = self.pose()
        if rp is None:
            return
        rx, ry, ryaw = rp
        s = self.state

        if s == "WAIT":
            self.stop()
            if len(self.done) >= self.g("max_objects"):
                self.go("FINISHED")
                return
            t = self.pick_target(rx, ry)
            if t is not None:
                self.target = t
                self.get_logger().info(
                    "target: (%.2f, %.2f) d=%.2fm" % (t[0], t[1], 2 * t[2]))
                self.fork(self.g("fork_down"))
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_grip"))
                self.nav_sent = False
                self.go("STAGE")

        elif s == "STAGE":
            sx, sy, byaw, _ = self.staging_pose(self.target)
            if not self.nav_sent:
                if self.send_nav(sx, sy, byaw):
                    self.nav_sent = True
                return
            if self.nav_result is not None:
                if self.nav_result == "rejected":
                    self.get_logger().warn("staging goal rejected - retrying")
                    self.nav_sent = False
                    return
                self.stop()
                self.go("ALIGN")

        elif s == "ALIGN":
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
            self.stop()
            if self.elapsed() > 2.0:
                self.approach_from = (rx, ry)
                self.go("APPROACH")

        elif s == "APPROACH":
            ox, oy, r = self.target
            # how far the robot still has to travel so the object sits between
            # the jaws; measured from where the approach began, so losing sight
            # of the object at close range does not stall the run
            d_now = math.hypot(ox - rx, oy - ry)
            want = self.g("jaw_offset") + r
            if d_now > want and self.elapsed() < 25.0:
                self.drive(self.sgn * self.g("approach_speed"), 0.0)
            else:
                self.stop()
                self.go("GRIP")

        elif s == "GRIP":
            self.jaw(self.g("jaw_grip"))
            self.stop()
            if self.elapsed() > 2.0:
                self.go("LIFT")

        elif s == "LIFT":
            # lift only small objects; see lift_max_radius above
            if self.target[2] <= self.g("lift_max_radius"):
                self.fork(self.g("fork_carry"))
            self.stop()
            if self.elapsed() > 2.0:
                self.last_xy = (rx, ry)
                self.last_move = self.now()
                self.go("CARRY")

        elif s == "CARRY":
            bx, by = self.g("bay_x"), self.g("bay_y")

            # The object is held out in front of the robot, so the robot itself
            # can never reach the bay centre.  Judge arrival by where the
            # CARRIED OBJECT is, not where the robot is.
            fx = math.cos(ryaw) * self.sgn
            fy = math.sin(ryaw) * self.sgn
            reach = self.g("jaw_offset") + self.target[2]
            cx, cy = rx + fx * reach, ry + fy * reach
            d_obj = math.hypot(bx - cx, by - cy)

            # stall guard: if the robot stops making progress it has run into
            # the bay wall or the object has jammed - release there rather than
            # pushing indefinitely
            if self.last_xy is None:
                self.last_xy, self.last_move = (rx, ry), self.now()
            if math.hypot(rx - self.last_xy[0], ry - self.last_xy[1]) > self.g("stall_dist"):
                self.last_xy, self.last_move = (rx, ry), self.now()
            stalled = (self.now() - self.last_move) > self.g("stall_sec")

            if d_obj <= self.g("bay_radius") or stalled or self.elapsed() > 120.0:
                if stalled:
                    self.get_logger().info("no further progress - releasing here")
                self.stop()
                self.go("RELEASE")
                return

            want = math.atan2(by - ry, bx - rx)
            if self.g("forks_first"):
                want = wrap(want + math.pi)
            err = wrap(want - ryaw)
            if abs(err) > 0.35:
                self.drive(0.0, max(-self.g("turn_speed"),
                                    min(self.g("turn_speed"), 1.2 * err)))
            else:
                self.drive(self.sgn * self.g("carry_speed"),
                           max(-0.4, min(0.4, 1.0 * err)))

        elif s == "RELEASE":
            t = self.elapsed()
            if t < 2.0:
                # set it down before letting go, so it does not drop or roll
                self.fork(self.g("fork_down"))
                self.stop()
            elif t < 4.0:
                self.jaw(self.g("jaw_wide"))
                self.stop()
            elif t < 8.0:
                self.drive(-self.sgn * self.g("approach_speed") * 2.0, 0.0)
            else:
                self.stop()
                self.tine(self.g("tine_in"))
                self.jaw(self.g("jaw_grip"))
                self.done.append((self.target[0], self.target[1]))
                self.get_logger().info("delivered %d of %d"
                                       % (len(self.done), self.g("max_objects")))
                self.target = None
                self.go("WAIT")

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
