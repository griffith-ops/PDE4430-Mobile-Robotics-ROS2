#!/usr/bin/env python3
"""
Simple keyboard control for the forklift.  Run:  python3 forklift_teleop.py

  Drive (forks first)          Fork                 Gripper
        w                        r : fork up          g : grip (close fully)
    a   s   d                    f : fork down        o : normal open
  q / e : forward + turn                              u : go WIDE (past the body)
  space or x : STOP                                   [ / ] : jaws out / in 2 cm

  Reach (tines slide forwards; the robot spawns retracted to meet the 0.5 m footprint)
    y : reach OUT (full)      h : reach IN (retracted)      ; / ' : out / in 5 cm
  + / - : faster / slower      Ctrl+C : quit

Press a key once: the forklift keeps doing it until you press another key or space.
Keep this terminal window clicked/active while driving.
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

FORKS_FIRST = True      # forks are on the robot's -x side, so flip "forward"
FORK_MIN, FORK_MAX = 0.0, 0.40   # match fork_lift_max in the URDF (m)
FORK_STEP = 0.02                 # m per key press
JAW_CLOSED = 0.08                # match jaw_close_max in the URDF (m)
JAW_WIDE = -0.25                 # match -jaw_open_max in the URDF (m)
JAW_STEP = 0.02
TINE_OUT = 0.345                 # match tine_reach in the URDF (m)
TINE_STEP = 0.05

# key: (linear, angular) as fractions of current speed
MOVES = {
    'w': (1, 0), 's': (-1, 0),
    'a': (0, 1), 'd': (0, -1),
    'q': (1, 1), 'e': (1, -1),
    ' ': (0, 0), 'x': (0, 0),
}


def get_key(timeout=0.1):
    if select.select([sys.stdin], [], [], timeout)[0]:
        return sys.stdin.read(1)
    return ''


def main():
    rclpy.init()
    node = rclpy.create_node('forklift_teleop')
    cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
    fork_pub = node.create_publisher(Float64, '/fork_cmd', 10)
    jaw_pub = node.create_publisher(Float64, '/jaw_cmd', 10)
    tine_pub = node.create_publisher(Float64, '/tine_cmd', 10)

    lin_speed, ang_speed = 0.2, 0.6   # m/s, rad/s
    lin, ang = 0.0, 0.0
    fork = 0.0
    jaw = 0.0
    tine = 0.0
    sign = -1.0 if FORKS_FIRST else 1.0

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(__doc__)
    try:
        while rclpy.ok():
            key = get_key().lower()
            if key == '\x03':
                break
            if key in MOVES:
                lin, ang = MOVES[key]
                state = {(0, 0): 'STOP'}.get((lin, ang), f'drive {key}')
                print(f'\r{state:<12} speed {lin_speed:.2f} m/s      ', end='', flush=True)
            elif key in ('+', '='):
                lin_speed = min(lin_speed + 0.05, 0.6)
                ang_speed = min(ang_speed + 0.1, 1.5)
                print(f'\rspeed {lin_speed:.2f} m/s              ', end='', flush=True)
            elif key == '-':
                lin_speed = max(lin_speed - 0.05, 0.05)
                ang_speed = max(ang_speed - 0.1, 0.2)
                print(f'\rspeed {lin_speed:.2f} m/s              ', end='', flush=True)
            elif key in ('r', 'f'):
                fork += FORK_STEP if key == 'r' else -FORK_STEP
                fork = min(max(fork, FORK_MIN), FORK_MAX)
                fork_pub.publish(Float64(data=fork))
                print(f'\rfork height {fork:.2f} m          ', end='', flush=True)
            elif key in ('y', 'h', ';', "'"):
                if key in (';', "'"):
                    tine += TINE_STEP if key == ';' else -TINE_STEP
                else:
                    tine = TINE_OUT if key == 'y' else 0.0
                tine = min(max(tine, 0.0), TINE_OUT)
                tine_pub.publish(Float64(data=tine))
                print(f'\rreach {tine*1000:.0f} mm out            ', end='', flush=True)
            elif key in ('g', 'o', 'u', '[', ']'):
                if key in ('[', ']'):
                    jaw += JAW_STEP if key == ']' else -JAW_STEP
                else:
                    jaw = {'g': JAW_CLOSED, 'o': 0.0, 'u': JAW_WIDE}[key]
                jaw = min(max(jaw, JAW_WIDE), JAW_CLOSED)
                jaw_pub.publish(Float64(data=jaw))
                gap = (0.22 - 2 * jaw) * 1000
                label = {'g': 'GRIP', 'o': 'OPEN', 'u': 'WIDE'}.get(key, 'JAW')
                print(f'\r{label:<5} tine gap {gap:.0f} mm        ', end='', flush=True)

            t = Twist()
            t.linear.x = sign * lin * lin_speed
            t.angular.z = ang * ang_speed
            cmd_pub.publish(t)
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        cmd_pub.publish(Twist())   # stop the robot on exit
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print('\nstopped')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
