#!/usr/bin/env python3
"""Measure the loading bay from the saved map and print the pose parameters.

Walks outward from a point you clicked inside the bay, perpendicular to the
bay axis, until it meets wall on each side.  The true centre line is the
midpoint of those two walls - which is what stops objects being set down
hard against one side.
"""
import math, os, sys, yaml
import numpy as np

YAML = os.path.expanduser(
    "~/pde4430_ws/src/my_bot_description/maps/arena_map.yaml")
INSIDE = (-4.88, 0.22)     # a point you know is inside the bay
ENTRY = (-3.82, 0.15)      # a point outside the mouth (sets the axis)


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
        tok.append(raw[i:j]); i = j
    w, h, mx = int(tok[1]), int(tok[2]), int(tok[3])
    i += 1
    img = np.frombuffer(raw[i:i + w * h], dtype=np.uint8).reshape(h, w)
    return img / float(mx)


meta = yaml.safe_load(open(YAML))
img = read_pgm(os.path.join(os.path.dirname(YAML), meta["image"]))
blocked = np.flipud(~(img >= 0.9))          # occupied or unknown
res = float(meta["resolution"])
ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
H, W = blocked.shape


def hit(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    if not (0 <= cx < W and 0 <= cy < H):
        return True
    return bool(blocked[cy, cx])


ux, uy = ENTRY[0] - INSIDE[0], ENTRY[1] - INSIDE[1]
n = math.hypot(ux, uy); ux, uy = ux / n, uy / n      # axis, pointing out
px, py = -uy, ux                                     # perpendicular

def walk(dx, dy):
    d = 0.0
    while d < 2.5:
        d += res / 2
        if hit(INSIDE[0] + dx * d, INSIDE[1] + dy * d):
            return d
    return 2.5

left, right = walk(px, py), walk(-px, -py)
back = walk(-ux, -uy)
print("from the point you clicked, (%.2f, %.2f):" % INSIDE)
print("  wall to one side   : %.2f m" % left)
print("  wall to the other  : %.2f m" % right)
print("  back wall behind   : %.2f m" % back)

shift = (left - right) / 2.0
cx = INSIDE[0] + px * shift
cy = INSIDE[1] + py * shift
print("\n  lateral correction : %.2f m" % shift)

depth = max(0.0, back - 0.55)
dx, dy = cx - ux * depth, cy - uy * depth
ex, ey = cx + ux * 1.10, cy + uy * 1.10
print("\nUse these:")
print("  -p bay_x:=%.2f -p bay_y:=%.2f \\" % (dx, dy))
print("  -p bay_entry_x:=%.2f -p bay_entry_y:=%.2f" % (ex, ey))
