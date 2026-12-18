#!/usr/bin/env python3
"""
bay_counter_display.py - show the bay checker's count in Gazebo and RViz.

DISPLAY ONLY.  It reads /assessment/bay_status from the teacher's bay_checker
(the marking tool, which uses ground truth) and shows it.  The robot's own
nodes never read it.

  Gazebo: a small traffic light on a pole on the bay's back wall, one lamp per
          object in that object's colour (blue / green / red).  A lamp glows
          once its object is inside the yellow line, and is dark until then.
  RViz:   "Objects in bay: n / 3" text above the bay (/bay_counter, Marker).

    ros2 launch assessment_bay bay_checker.launch.py      # the counter itself
    python3 bay_counter_display.py                          # this display
"""
import re
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker

NAMES = {"large_sphere": "blue sphere", "small_sphere": "red sphere",
         "cylinder": "green cylinder"}


class CounterDisplay(Node):
    def __init__(self):
        super().__init__("bay_counter_display")
        # where to draw the label, in Gazebo WORLD coordinates (above the bay)
        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 2.3)
        self.declare_parameter("z", 1.6)
        self.declare_parameter("world", "assessment_bay")
        # the same label in RViz, in the MAP frame (above the bay)
        self.declare_parameter("map_x", -4.89)
        self.declare_parameter("map_y", 0.02)
        self.declare_parameter("gz_service", "/marker")
        # traffic light on the bay's back wall (Gazebo WORLD frame)
        self.declare_parameter("light_x", 0.02)   # centre of the bay's back wall
        self.declare_parameter("light_y", 2.82)
        self.drawn_frame = False
        self.rviz = self.create_publisher(Marker, "/bay_counter", 10)
        self.last = None
        self.create_subscription(String, "/assessment/bay_status", self.on_status, 10)
        self.create_timer(5.0, self.refresh)      # re-send in case the GUI restarted
        self.show("Bay: waiting for bay_checker ...")
        self.get_logger().info("drawing the bay counter in Gazebo")

    def on_status(self, msg):
        self.raw = msg.data
        text = self.pretty(msg.data)
        if text != self.last:
            self.get_logger().info(text.replace("\n", " | "))
            self.show(text)

    def refresh(self):
        if self.last:
            self.show(self.last, force=True)

    def show_rviz(self, text):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = "bay_counter", 1
        m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.x = float(self.get_parameter("map_x").value)
        m.pose.position.y = float(self.get_parameter("map_y").value)
        m.pose.position.z = 1.2
        m.pose.orientation.w = 1.0
        m.scale.z = 0.35                      # text height (m)
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.85, 0.0, 1.0
        m.text = text
        self.rviz.publish(m)

    @staticmethod
    def pretty(raw):
        """Turn the checker's one-line summary into a short label.  The exact
        wording of the summary is the checker's, so anything not recognised is
        shown as it is."""
        m = re.search(r"(\d)\s*/\s*3", raw)
        # bay_checker format: '3/3 in bay | large_sphere: IN, small_sphere: IN, ...'
        inside = [NAMES[k] for k in NAMES
                  if re.search(r"\b%s\b[^,;|]*\b(in|inside|yes|true|delivered)\b" % k,
                               raw, re.I)]
        if m:
            label = "Objects in bay: %s / 3" % m.group(1)
            if inside:
                label += "\n" + ", ".join(inside)
            return label
        return "Bay: " + raw

    # A small "traffic light" on a pole on the bay's back wall: one lamp per
    # object, in that object's colour.  A lamp glows once its object is inside
    # the yellow line and is dark until then.  (Text markers do not render with
    # the ogre2 engine the LiDAR needs, so the Gazebo counter uses shapes.)
    LAMPS = [  # key, colour, height of the lamp centre
        ("large_sphere", (0.15, 0.40, 1.00), 1.12),
        ("cylinder", (0.10, 0.90, 0.25), 0.98),
        ("small_sphere", (1.00, 0.12, 0.12), 0.84),
    ]

    def show_slots(self, raw):
        x = self.get_parameter("light_x").value
        y = self.get_parameter("light_y").value
        if True:
            # pole and housing
            # short post standing on the bay's back wall, and a thin back
            # plate; the lamps stick out through both faces so they show
            # from the front and the back
            self.gz(self.marker(20, "CYLINDER", (0.04, 0.04, 0.42), (x, y, 0.55),
                                (0.25, 0.25, 0.25, 1)))
            self.gz(self.marker(21, "BOX", (0.18, 0.05, 0.44), (x, y, 0.98),
                                (0.08, 0.08, 0.08, 1)))
        for i, (key, (r, g, b), z) in enumerate(self.LAMPS):
            lit = re.search(r"\b%s\s*:\s*IN\b" % key, raw) is not None
            k = 1.0 if lit else 0.18          # dark lamp = same colour, dimmed
            self.gz(self.marker(10 + i, "SPHERE", (0.12, 0.12, 0.12), (x, y, z),
                                (r * k, g * k, b * k, 1)))

    @staticmethod
    def marker(mid, typ, scale, pos, rgba):
        r, g, b, a = rgba
        return ('ns: "bay_light", id: %d, action: ADD_MODIFY, type: %s, '
                'scale: {x: %.3f, y: %.3f, z: %.3f}, '
                'pose: {position: {x: %.2f, y: %.2f, z: %.2f}}, '
                'material: {ambient: {r: %.2f, g: %.2f, b: %.2f, a: %.2f}, '
                'diffuse: {r: %.2f, g: %.2f, b: %.2f, a: %.2f}, '
                'emissive: {r: %.2f, g: %.2f, b: %.2f, a: %.2f}}'
                % (mid, typ, scale[0], scale[1], scale[2], pos[0], pos[1], pos[2],
                   r, g, b, a, r, g, b, a, r * 0.6, g * 0.6, b * 0.6, a))

    def gz(self, req):
        try:
            subprocess.Popen(["gz", "service", "-s",
                              self.get_parameter("gz_service").value,
                              "--reqtype", "gz.msgs.Marker",
                              "--reptype", "gz.msgs.Empty",
                              "--timeout", "1000", "--req", req],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            self.get_logger().error("'gz' command not found")

    def show(self, text, force=False):
        if text == self.last and not force:
            return
        self.last = text
        self.show_rviz(text)
        self.show_slots(getattr(self, "raw", ""))


def main():
    rclpy.init()
    node = CounterDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
