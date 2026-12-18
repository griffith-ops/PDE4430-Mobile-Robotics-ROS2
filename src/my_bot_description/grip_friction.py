#!/usr/bin/env python3
"""Give the gripper pads a high friction coefficient so a heavy object is held
by friction rather than by clamping force alone.  Edits the xacro in place."""
import re, subprocess, sys, shutil, os

XACRO = os.path.expanduser("~/pde4430_ws/src/my_bot_description/urdf/fork_bot.urdf.xacro")

r = subprocess.run(["xacro", XACRO], capture_output=True, text=True)
if r.returncode:
    sys.exit("xacro failed:\n" + r.stderr)

links = re.findall(r'<link\s+name="([^"]+)"', r.stdout)
pads = [l for l in links
        if any(k in l.lower() for k in ("pad", "jaw", "tine", "fork"))
        and "carriage" not in l.lower()]
print("all links :", links)
print("gripping  :", pads)
if not pads:
    sys.exit("no pad/jaw/tine links found - paste the link list above to Claude")

src = open(XACRO).read()
src = re.sub(r'\n  <!-- GRIP FRICTION START -->.*?<!-- GRIP FRICTION END -->\n',
             '\n', src, flags=re.S)
b = ["\n  <!-- GRIP FRICTION START -->"]
for l in pads:
    b.append('  <gazebo reference="%s">\n'
             '    <mu1>2.0</mu1>\n    <mu2>2.0</mu2>\n'
             '    <kp>1e6</kp>\n    <kd>10.0</kd>\n'
             '    <minDepth>0.002</minDepth>\n  </gazebo>' % l)
b.append("  <!-- GRIP FRICTION END -->\n")
i = src.rfind("</robot>")
shutil.copy(XACRO, XACRO + ".bak2")
open(XACRO, "w").write(src[:i] + "\n".join(b) + src[i:])
print("\nEdited", XACRO, "- backup at .bak2")
