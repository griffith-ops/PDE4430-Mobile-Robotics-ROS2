#!/usr/bin/env python3
"""
object_detector.py  -  PDE4430 Mobile Robotics

Finds the movable target objects in the assessment arena using ONLY the
robot's own LiDAR, by comparing the live scan against a previously saved
map of the EMPTY arena.

Principle
---------
The static map (arena_map.pgm) was recorded with the target objects removed,
so it contains the perimeter walls, the pillars and the loading bay and
nothing else.  Every laser return that lands on a cell the static map calls
"free" therefore comes from something that was not there at mapping time -
i.e. one of the target objects.  Walls and pillars cancel out automatically.

No Gazebo pose topics and no hardcoded object coordinates are used.

Publishes
---------
/detected_objects   geometry_msgs/PoseArray     confirmed object centres (map frame)
/detected_markers   visualization_msgs/MarkerArray   same, for RViz

Run AFTER localization (map_server + AMCL) is up, not SLAM - SLAM would map
the objects into the walls and they would stop being "new".
"""

import math
import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data

import numpy as np
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseArray, Pose
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapMask:
    """Occupancy mask of the static, object-free arena."""

    def __init__(self, mask, res, ox, oy):
        self.mask, self.res, self.ox, self.oy = mask, res, ox, oy
        self.h, self.w = mask.shape

    @staticmethod
    def read_pgm(path):
        with open(path, "rb") as f:
            raw = f.read()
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
        magic, w, h, maxv = tok[0], int(tok[1]), int(tok[2]), int(tok[3])
        i += 1
        if magic == b"P5":
            dt = np.uint8 if maxv < 256 else ">u2"
            img = np.frombuffer(raw[i:i + w * h * (1 if maxv < 256 else 2)],
                                dtype=dt).reshape(h, w).astype(np.float64)
        elif magic == b"P2":
            img = np.array(raw[i:].split(), dtype=np.float64)[:w * h].reshape(h, w)
        else:
            raise ValueError("unsupported PGM magic %s" % magic)
        return img / float(maxv)

    @classmethod
    def from_yaml(cls, yaml_path, inflation_m):
        yaml_path = os.path.expanduser(yaml_path)
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img_path = meta["image"]
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(yaml_path), img_path)

        img = cls.read_pgm(img_path)
        if int(meta.get("negate", 0)):
            img = 1.0 - img

        # map_saver writes free space as 254 (near white), occupied as 0 and
        # UNKNOWN as 205.  Only near-white counts as known-free floor; occupied
        # and unknown are both "mapped" so returns there are ignored.  Doing it
        # by palette rather than by occupied_thresh/free_thresh matters, because
        # 205 evaluates below the usual free threshold and would otherwise be
        # read as open floor, turning every shadowed pocket into a phantom object.
        mask = ~(img >= 0.9)
        mask = np.flipud(mask)                                   # row 0 is max y in PGM

        res = float(meta["resolution"])
        cells = int(round(inflation_m / res))
        for _ in range(max(0, cells)):
            m = mask.copy()
            m[1:, :] |= mask[:-1, :]
            m[:-1, :] |= mask[1:, :]
            m[:, 1:] |= mask[:, :-1]
            m[:, :-1] |= mask[:, 1:]
            mask = m

        o = meta["origin"]
        return cls(mask, res, float(o[0]), float(o[1])), cells


class Track:
    """A candidate object, confirmed only after being seen repeatedly."""
    __slots__ = ("x", "y", "r", "hits", "last")

    def __init__(self, x, y, r, t):
        self.x, self.y, self.r = x, y, r
        self.hits = 1
        self.last = t


class ObjectDetector(Node):

    def __init__(self):
        super().__init__("object_detector")

        p = self.declare_parameter
        p("scan_topic", "/scan")
        p("map_topic", "/map")
        p("static_map_file", "")      # set this to use a map file instead of /map
        p("novel_warn_frac", 0.18)    # warn if this fraction of returns looks "new"
        p("publish_static_map", True) # re-publish the loaded map on /static_map
        p("static_inflation", 0.25)   # m - ignore returns this close to mapped walls
        p("cluster_tol", 0.18)        # m - gap that splits one cluster from the next
        p("min_points", 3)
        p("min_extent", 0.05)         # m - smaller than this is noise
        p("max_extent", 0.95)         # m - larger than this is a wall, not an object
        p("min_range", 0.35)          # m - ignore anything this close (own hardware)
        p("confirm_hits", 25)         # ~2.5 s of continuous sighting at 10 Hz
        p("track_tol", 0.35)          # m - same-object association radius
        p("forget_sec", 5.0)          # s - drop a track not seen for this long
        p("report_period", 2.0)       # s - how often to print the object list

        self.g = lambda n: self.get_parameter(n).value

        self.mm = None            # MapMask of the static arena
        self.tracks = []

        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

        map_qos = QoSProfile(depth=1)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = QoSReliabilityPolicy.RELIABLE

        mf = self.g("static_map_file")
        if mf:
            self.mm, cells = MapMask.from_yaml(mf, self.g("static_inflation"))
            self.get_logger().info(
                "static map loaded from file: %dx%d at %.3f m/cell, "
                "origin (%.2f, %.2f), inflated by %d cells"
                % (self.mm.w, self.mm.h, self.mm.res, self.mm.ox, self.mm.oy, cells))
        else:
            self.mm = None
            self.create_subscription(OccupancyGrid, self.g("map_topic"),
                                     self.on_map, map_qos)
        self.create_subscription(LaserScan, self.g("scan_topic"), self.on_scan,
                                 qos_profile_sensor_data)

        if self.mm is not None and self.g("publish_static_map"):
            self.pub_static = self.create_publisher(OccupancyGrid, "/static_map", map_qos)
            self.create_timer(2.0, self.publish_static)

        self.pub_poses = self.create_publisher(PoseArray, "/detected_objects", 10)
        self.pub_marks = self.create_publisher(MarkerArray, "/detected_markers", 10)
        self.create_timer(self.g("report_period"), self.report)

        self.get_logger().info("object_detector up - waiting for map and scan")

    # ------------------------------------------------------------------ map

    def on_map(self, msg):
        w, h = msg.info.width, msg.info.height
        occ = np.array(msg.data, dtype=np.int16).reshape(h, w)

        # Treat occupied AND unknown as "mapped" - a return from unknown space
        # tells us nothing useful and is usually just outside the arena.
        mask = (occ >= 50) | (occ < 0)

        cells = int(round(self.g("static_inflation") / msg.info.resolution))
        for _ in range(max(0, cells)):
            m = mask.copy()
            m[1:, :] |= mask[:-1, :]
            m[:-1, :] |= mask[1:, :]
            m[:, 1:] |= mask[:, :-1]
            m[:, :-1] |= mask[:, 1:]
            mask = m

        self.mm = MapMask(mask, msg.info.resolution,
                          msg.info.origin.position.x, msg.info.origin.position.y)
        self.get_logger().info(
            "map received: %dx%d at %.3f m/cell, inflated by %d cells"
            % (w, h, msg.info.resolution, cells))

    def is_mapped(self, xs, ys):
        """True where a map-frame point falls on (inflated) mapped structure."""
        m = self.mm
        cx = ((xs - m.ox) / m.res).astype(np.int32)
        cy = ((ys - m.oy) / m.res).astype(np.int32)
        inside = (cx >= 0) & (cy >= 0) & (cx < m.w) & (cy < m.h)
        out = np.ones(xs.shape, dtype=bool)        # outside the map -> ignore
        out[inside] = m.mask[cy[inside], cx[inside]]
        return out

    # ----------------------------------------------------------------- scan

    def on_scan(self, scan):
        if self.mm is None:
            return
        try:
            tf = self.tfbuf.lookup_transform("map", scan.header.frame_id,
                                             rclpy.time.Time.from_msg(scan.header.stamp))
        except Exception:
            try:
                tf = self.tfbuf.lookup_transform("map", scan.header.frame_id,
                                                 rclpy.time.Time())
            except Exception:
                return

        r = np.asarray(scan.ranges, dtype=np.float64)
        n = r.size
        a = scan.angle_min + np.arange(n) * scan.angle_increment

        ok = np.isfinite(r) & (r > max(scan.range_min * 1.02, self.g("min_range"))) \
            & (r < scan.range_max * 0.99)
        if not ok.any():
            return
        r, a = r[ok], a[ok]

        th = yaw_of(tf.transform.rotation)
        ox, oy = tf.transform.translation.x, tf.transform.translation.y
        xs = ox + r * np.cos(a + th)
        ys = oy + r * np.sin(a + th)

        novel = ~self.is_mapped(xs, ys)
        frac = float(novel.sum()) / float(novel.size)
        if frac > self.g("novel_warn_frac"):
            self.get_logger().warn(
                "%.0f%% of returns do not match the static map - the pose has "
                "probably drifted; detections this cycle are unreliable"
                % (100.0 * frac))
        if not novel.any():
            self.age_out()
            return

        self.cluster(xs[novel], ys[novel], ox, oy)

    # ------------------------------------------------------------- clustering

    def cluster(self, xs, ys, ox, oy):
        tol = self.g("cluster_tol")
        pts = np.stack([xs, ys], axis=1)

        groups, cur = [], [0]
        for i in range(1, len(pts)):
            if np.hypot(*(pts[i] - pts[i - 1])) <= tol:
                cur.append(i)
            else:
                groups.append(cur)
                cur = [i]
        groups.append(cur)

        # the scan wraps around, so the first and last group may be one object
        if len(groups) > 1 and np.hypot(*(pts[groups[0][0]] - pts[groups[-1][-1]])) <= tol:
            groups[0] = groups[-1] + groups[0]
            groups.pop()

        now = self.get_clock().now().nanoseconds * 1e-9
        for gidx in groups:
            if len(gidx) < self.g("min_points"):
                continue
            q = pts[gidx]
            extent = float(np.hypot(*(q.max(axis=0) - q.min(axis=0))))
            if not (self.g("min_extent") <= extent <= self.g("max_extent")):
                continue

            c = q.mean(axis=0)
            # we only ever see the near face, so push the centre away from the
            # robot by the estimated radius
            d = c - np.array([ox, oy])
            nrm = np.linalg.norm(d)
            if nrm < 1e-6:
                continue
            rad = extent / 2.0
            centre = c + (d / nrm) * rad
            self.associate(float(centre[0]), float(centre[1]), rad, now)

        self.age_out()
        self.publish()

    def associate(self, x, y, r, now):
        tol = self.g("track_tol")
        for t in self.tracks:
            if math.hypot(t.x - x, t.y - y) <= tol:
                k = 0.4
                t.x += k * (x - t.x)
                t.y += k * (y - t.y)
                t.r += k * (r - t.r)
                t.hits = min(t.hits + 1, 200)
                t.last = now
                return
        self.tracks.append(Track(x, y, r, now))

    def age_out(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.tracks = [t for t in self.tracks
                       if now - t.last <= self.g("forget_sec")]

    def confirmed(self):
        return [t for t in self.tracks if t.hits >= self.g("confirm_hits")]

    # ---------------------------------------------------------------- output

    def publish(self):
        objs = self.confirmed()
        stamp = self.get_clock().now().to_msg()

        pa = PoseArray()
        pa.header.frame_id = "map"
        pa.header.stamp = stamp
        for t in objs:
            ps = Pose()
            ps.position.x, ps.position.y = t.x, t.y
            ps.orientation.w = 1.0
            pa.poses.append(ps)
        self.pub_poses.publish(pa)

        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for i, t in enumerate(objs):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = stamp
            m.ns = "objects"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y = t.x, t.y
            m.pose.position.z = 0.35
            m.pose.orientation.w = 1.0
            d = max(0.1, 2.0 * t.r)
            m.scale.x = m.scale.y = m.scale.z = d
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.55
            ma.markers.append(m)
        self.pub_marks.publish(ma)

    def publish_static(self):
        """Re-publish the inflated static mask so it can be eyeballed in RViz.

        Add a Map display on /static_map.  If it does not sit exactly on top of
        the live walls, the saved map and the current map frame are misaligned
        and every mismatched return will be reported as a phantom object.
        """
        m = self.mm
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = m.res
        g.info.width = m.w
        g.info.height = m.h
        g.info.origin.position.x = m.ox
        g.info.origin.position.y = m.oy
        g.info.origin.orientation.w = 1.0
        g.data = np.where(m.mask, 100, 0).astype(np.int8).ravel().tolist()
        self.pub_static.publish(g)

    def report(self):
        objs = self.confirmed()
        if not objs:
            self.get_logger().info("no objects confirmed yet (%d candidate tracks)"
                                   % len(self.tracks))
            return
        txt = ", ".join("(%.2f, %.2f) d=%.2fm" % (t.x, t.y, 2 * t.r) for t in objs)
        self.get_logger().info("%d object(s): %s" % (len(objs), txt))


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
