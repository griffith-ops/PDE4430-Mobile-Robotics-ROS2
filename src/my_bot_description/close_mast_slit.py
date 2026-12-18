#!/usr/bin/env python3
"""
close_mast_slit.py  -  make the fork mast continuous, without the lidar seeing it.

Until now each mast rail had a 10 mm slit cut at the 350 mm laser plane, because
Gazebo's GPU lidar renders VISUAL geometry and reports anything closer than
range_min AS range_min: a solid rail would come back as a phantom obstacle that
moves with the robot and stops Nav2.  The slit made the upper mast, crossbar and
camera look as if they were floating.

This uses the SDF visibility mask instead (sdformat 12+, so Gazebo Harmonic):
  * every visual of the robot body gets visibility flag 0x00010000
  * the lidar's visibility_mask excludes that one bit
so the GUI and the robot's camera draw the body as normal, but the lidar looks
straight through it.  The rails can then be solid from floor to camera.

    python3 close_mast_slit.py          apply (makes a backup first)
    python3 close_mast_slit.py --undo   put the original file back

ALWAYS run check_self_hits.py afterwards.  If the lidar still sees the rails,
run --undo: nothing else in the project depends on this change.
"""
import os
import re
import shutil
import subprocess
import sys

XACRO = os.path.expanduser(
    "~/pde4430_ws/src/my_bot_description/urdf/fork_bot.urdf.xacro")
BACKUP = XACRO + ".bak_slit"
FLAG = 65536                       # 0x00010000 - an unreserved bit
MASK = 0xFFFFFFFF & ~FLAG          # everything except that bit

if "--undo" in sys.argv:
    if not os.path.exists(BACKUP):
        sys.exit("no backup found at %s - nothing to undo" % BACKUP)
    shutil.copy(BACKUP, XACRO)
    print("restored the original from", BACKUP)
    print("now rebuild:  cd ~/pde4430_ws && colcon build --packages-select "
          "my_bot_description && source ~/.bashrc")
    sys.exit(0)

src = open(XACRO).read()
if "LIDAR-INVISIBLE BODY START" in src:
    sys.exit("already applied - run with --undo first if you want to redo it")

# 1. one solid rail instead of two pieces with a gap at the laser plane
rail_re = re.compile(
    r'(<xacro:macro name="mast_rail" params="side">).*?(</xacro:macro>)', re.S)
if not rail_re.search(src):
    sys.exit("could not find the mast_rail macro - file left untouched")
solid = r'''\1
    <!-- one solid rail, floor to mast head.  The lidar cannot see it: see the
         visibility flags at the end of this file. -->
    <visual>
      <origin xyz="${rail_cx} ${side*rail_y} ${rail_cz}" rpy="0 0 0"/>
      <geometry><box size="${rail_t} ${rail_w} ${rail_h}"/></geometry>
      <material name="steel_grey"/>
    </visual>
  \2'''
src = rail_re.sub(solid, src, count=1)

# 2. the lidar ignores visuals carrying FLAG
lidar_re = re.compile(r'(type="gpu_lidar">.*?<lidar>)', re.S)
if not lidar_re.search(src):
    sys.exit("could not find the gpu_lidar <lidar> block - file left untouched")
src = lidar_re.sub(
    r'\1\n        <visibility_mask>%d</visibility_mask>   '
    r'<!-- blind to the robot body -->' % MASK, src, count=1)

# 3. tag every body visual with FLAG
block = '''
  <!-- LIDAR-INVISIBLE BODY START
       Every visual of the robot body carries this flag; the lidar's
       visibility_mask leaves it out, so the laser cannot see the body, the mast
       rails or the camera mount, while the GUI and the camera draw them as
       usual.  This is the simulator's equivalent of a self-filter on a real
       scanner.  The fork, tines and jaws are separate moving links and are not
       affected. -->
  <gazebo reference="base_link">
    <visual>
      <visibility_flags>%d</visibility_flags>
    </visual>
  </gazebo>
  <!-- LIDAR-INVISIBLE BODY END -->
''' % FLAG
i = src.rfind("</robot>")
if i < 0:
    sys.exit("no </robot> tag - file left untouched")
src = src[:i] + block + src[i:]

shutil.copy(XACRO, BACKUP)
open(XACRO, "w").write(src)
print("edited", XACRO)
print("backup at", BACKUP)

# make sure it still expands before anyone launches it
r = subprocess.run(["xacro", XACRO], capture_output=True, text=True)
if r.returncode:
    shutil.copy(BACKUP, XACRO)
    sys.exit("xacro failed, original restored:\n" + r.stderr)
print("xacro expands cleanly")
print("\nnext:  cd ~/pde4430_ws && colcon build --packages-select "
      "my_bot_description && source ~/.bashrc")
print("then launch the world and run check_self_hits.py")
