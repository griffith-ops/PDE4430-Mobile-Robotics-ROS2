#!/usr/bin/env python3
"""
check_self_hits.py  -  does the lidar see any part of the robot?

Gazebo reports any hit closer than range_min AS range_min, so a reading sitting
exactly at range_min is the robot seeing itself.  Run this with the robot parked
on the start pad, fork DOWN, nothing within half a metre of it.

  0 self-hits            -> the mast is invisible to the lidar; keep the change
  hits near +/-160 deg   -> the lidar is seeing the mast rails; run
                            close_mast_slit.py --undo
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Check(Node):
    def __init__(self):
        super().__init__("check_self_hits")
        self.done = False
        self.create_subscription(LaserScan, "/scan", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        if self.done:
            return
        self.done = True
        lim = m.range_min + 0.02
        hits = []
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and r <= lim:
                hits.append(math.degrees(m.angle_min + i * m.angle_increment))
        print("range_min %.2f m, %d readings in the scan" % (m.range_min, len(m.ranges)))
        if not hits:
            print("0 self-hits: the lidar cannot see the robot.  Keep the change.")
        else:
            print("%d self-hits at angles (deg): %s" % (
                len(hits), ", ".join("%.0f" % a for a in hits[:40])))
            print("The lidar is seeing part of the robot.  "
                  "Run: python3 close_mast_slit.py --undo")


def main():
    rclpy.init()
    n = Check()
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=1.0)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
