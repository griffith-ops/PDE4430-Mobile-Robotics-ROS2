#!/usr/bin/env python3
"""
mission_control.py - a small always-on-top control panel for the forklift.

    python3 mission_control.py

  [ GO MANUAL ]   pauses the autonomous mission (it cancels its Nav2 goal and
                  stops sending /cmd_vel) and opens the keyboard teleop in a
                  new terminal window.
  [ BACK TO AUTO ] closes the teleop window and resumes the mission from its
                  WAIT state - objects already in the bay count as delivered.

It talks to forklift_mission.py over /mission_manual (std_msgs/Bool) and shows
the mission's current state from /mission_status.

Needs Tk:  sudo apt install python3-tk
"""
import os
import shutil
import signal
import subprocess
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

SRC = os.path.expanduser("~/pde4430_ws/src/my_bot_description")
TELEOP = os.path.join(SRC, "forklift_teleop.py")


class Control(Node):
    def __init__(self):
        super().__init__("mission_control")
        self.pub = self.create_publisher(Bool, "/mission_manual", 10)
        self.status = "waiting for mission ..."
        self.create_subscription(String, "/mission_status", self.on_status, 10)

    def on_status(self, msg):
        self.status = msg.data

    def set_manual(self, on):
        # publish a few times so it is not missed
        for _ in range(3):
            self.pub.publish(Bool(data=on))


def open_teleop():
    cmd = ("source /opt/ros/jazzy/setup.bash; "
           "source ~/pde4430_ws/install/setup.bash 2>/dev/null; "
           "python3 %s" % TELEOP)
    for term in (["gnome-terminal", "--title=Forklift teleop", "--wait", "--",
                  "bash", "-c", cmd],
                 ["xterm", "-T", "Forklift teleop", "-e", "bash", "-c", cmd]):
        if shutil.which(term[0]):
            return subprocess.Popen(term, start_new_session=True)
    return None


def main():
    rclpy.init()
    node = Control()
    teleop = {"proc": None}

    root = tk.Tk()
    root.title("Forklift control")
    root.attributes("-topmost", True)          # stays above the Gazebo window
    root.geometry("+40+120")
    root.configure(bg="#1e1e1e")

    mode = tk.StringVar(value="AUTO")
    state = tk.StringVar(value="")

    tk.Label(root, text="FORKLIFT", fg="#f2c200", bg="#1e1e1e",
             font=("DejaVu Sans", 11, "bold")).pack(padx=14, pady=(10, 0))
    mode_lbl = tk.Label(root, textvariable=mode, fg="#4caf50", bg="#1e1e1e",
                        font=("DejaVu Sans", 16, "bold"))
    mode_lbl.pack(padx=14)
    tk.Label(root, textvariable=state, fg="#bbbbbb", bg="#1e1e1e",
             font=("DejaVu Sans Mono", 9)).pack(padx=14, pady=(0, 6))

    def go_manual():
        node.set_manual(True)
        mode.set("MANUAL")
        mode_lbl.configure(fg="#ff5252")
        btn.configure(text="BACK TO AUTO", bg="#2e7d32", command=go_auto)
        if teleop["proc"] is None or teleop["proc"].poll() is not None:
            teleop["proc"] = open_teleop()
            if teleop["proc"] is None:
                state.set("no terminal found - run forklift_teleop.py yourself")

    def go_auto():
        p = teleop["proc"]
        if p is not None and p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except Exception:
                pass
        # the teleop keeps publishing /cmd_vel while it runs, so it must be
        # stopped before the mission takes the wheel again
        subprocess.run(["pkill", "-f", "forklift_teleop.py"])
        teleop["proc"] = None
        node.set_manual(False)
        mode.set("AUTO")
        mode_lbl.configure(fg="#4caf50")
        btn.configure(text="GO MANUAL", bg="#c62828", command=go_manual)

    btn = tk.Button(root, text="GO MANUAL", command=go_manual, width=16,
                    bg="#c62828", fg="white", activebackground="#e53935",
                    font=("DejaVu Sans", 12, "bold"), relief="flat")
    btn.pack(padx=14, pady=(0, 12))

    def poll():
        rclpy.spin_once(node, timeout_sec=0.0)
        state.set("Mission: " + node.status)
        root.after(100, poll)

    def on_close():
        if mode.get() == "MANUAL":
            go_auto()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    poll()
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
