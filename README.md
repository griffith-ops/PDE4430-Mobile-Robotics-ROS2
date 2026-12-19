# Autonomous Forklift – PDE4430 Mobile Robotics

A forklift robot for ROS 2 Jazzy and Gazebo Harmonic. It runs autonomously in the `assessment_bay` world, using only its own sensors:

- It finds the three target objects (large blue sphere, green cylinder, small red sphere).
- It carries each one into the loading bay, past the yellow line.
- It then reverses back onto its start pad.

<p align="center">
  <a href="https://drive.google.com/file/d/104GcD9dVkLoLnzZdMJ9-dEkxCX3rPRm1/view?usp=drive_link" title="Watch the 5-minute demo">
    <img src="src/my_bot_description/Photos/Thumbnail.gif" alt="PDE4430 Mobile Robotics coursework - autonomous forklift (click to watch the demo)" width="90%">
  </a>
</p>

<p align="center">
  <a href="https://drive.google.com/file/d/104GcD9dVkLoLnzZdMJ9-dEkxCX3rPRm1/view?usp=drive_link">
    <img src="https://img.shields.io/badge/%E2%96%B6%20Watch%20the%205--min%20demo-Google%20Drive-F2C200?style=for-the-badge&logo=googledrive&logoColor=black&labelColor=121212" alt="Watch the 5-minute demo">
  </a>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113?style=flat-square" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Nav2-MPPI-1E88E5?style=flat-square" alt="Nav2">
  <img src="https://img.shields.io/badge/SLAM-slam__toolbox-2E7D32?style=flat-square" alt="SLAM Toolbox">
  <img src="https://img.shields.io/badge/RViz-2-7B1FA2?style=flat-square" alt="RViz 2">
  <img src="https://img.shields.io/badge/Python-3-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Ubuntu-24.04-E95420?style=flat-square&logo=ubuntu&logoColor=white" alt="Ubuntu 24.04">
</p>

<p align="center">
  <b>Griffith Arambhan</b> &nbsp;·&nbsp; M01144663 &nbsp;·&nbsp; <a href="https://github.com/griffith-ops/PDE4430-Mobile-Robotics-ROS2">GitHub repository</a>
</p>

---








## Contents

<p align="center">
  <a href="#quick-start-one-command"><img src="https://img.shields.io/badge/⚡%20Quick%20start-one%20command-F2C200?style=for-the-badge&labelColor=121212" alt="Quick start"></a>
  <a href="#6-robot-design-urdffork_boturdfxacro"><img src="https://img.shields.io/badge/🤖%20Robot-design-F2C200?style=for-the-badge&labelColor=121212" alt="Robot design"></a>
  <a href="#8-mission-forklift_missionpy"><img src="https://img.shields.io/badge/🧠%20Mission-logic-F2C200?style=for-the-badge&labelColor=121212" alt="Mission logic"></a>
  <a href="#11-testing"><img src="https://img.shields.io/badge/✅%20Testing-results-F2C200?style=for-the-badge&labelColor=121212" alt="Testing"></a>
</p>

<table>
<tr><th width="33%">🧭&nbsp;&nbsp;Overview</th><th width="33%">🚀&nbsp;&nbsp;Get started</th><th width="33%">🤖&nbsp;&nbsp;The robot</th></tr>
<tr><td valign="top">

<b><a href="#1-what-it-does">1&nbsp;·&nbsp;What it does</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#the-three-target-objects">The three target objects</a></sub><br>
<b><a href="#2-rule-compliance-no-ground-truth">2&nbsp;·&nbsp;Rule compliance: no ground truth</a></b>

</td><td valign="top">

<b><a href="#3-requirements">3&nbsp;·&nbsp;Requirements</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#get-the-code-and-build">Get the code and build</a></sub><br>
<b><a href="#4-running-the-full-mission">4&nbsp;·&nbsp;Running the full mission</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#quick-start-one-command">Quick start: one command</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#step-by-step-manual">Step by step (manual)</a></sub>

</td><td valign="top">

<b><a href="#6-robot-design-urdffork_boturdfxacro">6&nbsp;·&nbsp;Robot design</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#dimensions">Dimensions</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#photos">Photos</a></sub><br>
<b><a href="#7-perception">7&nbsp;·&nbsp;Perception</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#lidar-objects-map-differencing-object_detectorpy">LiDAR objects: map differencing</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#red-sphere-camera">Red sphere: camera</a></sub>

</td></tr>
<tr><th width="33%">🧠&nbsp;&nbsp;How it works</th><th width="33%">📁&nbsp;&nbsp;Project</th><th width="33%">🎬&nbsp;&nbsp;Demo</th></tr>
<tr><td valign="top">

<b><a href="#5-system-overview">5&nbsp;·&nbsp;System overview</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#nodes-and-topics">Nodes and topics</a></sub><br>
<b><a href="#8-mission-forklift_missionpy">8&nbsp;·&nbsp;Mission</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#how-close-the-robot-gets">How close the robot gets</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#loading-order">Loading order</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#safety-nets">Safety nets</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#returning-to-the-start-pad">Returning to the start pad</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#manual-control-go-manual">Manual control: GO MANUAL</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#bay-counter-traffic-light">Bay counter: traffic light</a></sub><br>
<b><a href="#9-navigation-and-localisation">9&nbsp;·&nbsp;Navigation and localisation</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#costmap">Costmap</a></sub><br>
&nbsp;&nbsp;&nbsp;<sub>↳ <a href="#global-and-local-planners">Global and local planners</a></sub>

</td><td valign="top">

<b><a href="#10-repository-layout">10&nbsp;·&nbsp;Repository layout</a></b><br>
<b><a href="#11-testing">11&nbsp;·&nbsp;Testing</a></b><br>
<b><a href="#12-known-limitations">12&nbsp;·&nbsp;Known limitations</a></b><br>
<b><a href="#13-development-history">13&nbsp;·&nbsp;Development history</a></b><br>
<b><a href="#14-acknowledgement-of-ai-use">14&nbsp;·&nbsp;Acknowledgement of AI use</a></b>

</td><td valign="top">

<b><a href="https://drive.google.com/file/d/104GcD9dVkLoLnzZdMJ9-dEkxCX3rPRm1/view?usp=drive_link">▶&nbsp;Watch the 5-minute video</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ full autonomous run, random layout</sub><br>
<b><a href="#quick-start-one-command">⚡&nbsp;Run it yourself</a></b><br>
&nbsp;&nbsp;&nbsp;<sub>↳ one command</sub>

</td></tr>
</table>

---

## 1. What it does

| Object | Size | How it is found | How it is carried |
|---|---|---|---|
| Large blue sphere | Ø 600 mm | LiDAR (map differencing) | Fork raised to the ball's equator, gripped between the jaw pads, slow and low-acceleration carry |
| Green cylinder | Ø 200 mm × 400 mm | LiDAR (map differencing) | Held at the tine tips |
| Small red sphere | Ø 200 mm | **Camera only**: it sits below the 350 mm laser plane | Visual servoing, then held at the tine tips |

The mission runs with no human input from start to finish:

1. Find a target.
2. Nav2 to a staging pose behind it.
3. Align, open the jaws, extend the tines, approach.
4. Grip and lift.
5. Carry along a planned route that keeps clear of the pillars.
6. Drive down the bay's centre line and put the object down.
7. Back out and repeat.
8. Once all objects are delivered, reverse onto the start pad.

### The three target objects

| Object | Size | Mass | Found by |
|---|---|---|---|
| Large blue sphere | Ø 600 mm | 1 kg | LiDAR |
| Green cylinder | Ø 200 mm × 400 mm long | 0.5 kg | LiDAR |
| Small red sphere | Ø 200 mm | 0.3 kg | Camera only (below the 350 mm laser plane) |

<table><tr>
<td align="center"><img src="src/my_bot_description/Photos/blue-sphere.png" width="260"><br><b>Large blue sphere</b><br>Ø 600 mm</td>
<td align="center"><img src="src/my_bot_description/Photos/green-cylinder.png" width="260"><br><b>Green cylinder</b><br>Ø 200 mm × 400 mm long</td>
<td align="center"><img src="src/my_bot_description/Photos/red-sphere.png" width="260"><br><b>Small red sphere</b><br>Ø 200 mm</td>
</tr></table>








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 2. Rule compliance: no ground truth

The robot never uses Gazebo's knowledge of where the objects are.

- None of the robot's nodes subscribe to `/world/.../pose/info`, `/world/.../dynamic_pose/info` or `/model/<object>/pose`.
- No object coordinates are hard-coded. The layout can be randomised (`layout:=random`) and the same code runs unchanged.
- The robot's only inputs are `/scan`, `/camera/image_raw`, odometry/TF and a map of the **empty** arena that the robot recorded itself with SLAM.

You can check this:
```bash
grep -rn "model/.*pose\|pose/info\|bay_status" src/my_bot_description/ --include=*.py --include=*.yaml
# prints nothing
```

The teacher's `bay_checker` (ground truth, for marking only) runs alongside, in a separate terminal. It is used only to confirm the result; the robot never reads its output.








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 3. Requirements

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- `ros-jazzy-ros-gz`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-slam-toolbox`, `ros-jazzy-xacro`
- Python: `numpy`, `pyyaml`
- The `assessment_bay` package, in the same workspace

### Get the code and build

Clone into `~/pde4430_ws`: some scripts expect that folder name. `--recurse-submodules` also fetches the teacher's `ros2_assessment_world` package (the `assessment_bay` world).

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-xacro python3-numpy python3-yaml python3-tk
git clone --recurse-submodules https://github.com/griffith-ops/PDE4430-Mobile-Robotics-ROS2.git ~/pde4430_ws
cd ~/pde4430_ws
colcon build
source install/setup.bash
ros2 launch my_bot_description mission_all.launch.py layout:=random
```

Already cloned without `--recurse-submodules`? Run `git submodule update --init` inside `~/pde4430_ws`, then build.








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 4. Running the full mission

### Quick start: one command

The whole system starts from one launch file, `mission_all.launch.py`. It opens every other part in order, and each part waits until the one before it is ready:

```bash
cd ~/pde4430_ws && source install/setup.bash
ros2 launch my_bot_description mission_all.launch.py layout:=random
```

| Order | What starts | Starts when |
|---|---|---|
| 1 | Gazebo world + forklift, spawned on the start pad | Immediately |
| 2 | Bay checker + traffic-light counter (marking display only) | After 12 s |
| 3 | Localisation: `map_server` + AMCL on the saved map | After 12 s |
| 4 | Start-pad pose sent to AMCL, repeated until AMCL confirms it | Once AMCL is running |
| 5 | Nav2 + RViz | After 20 s |
| 6 | Object detector | Once the start pose is set and Nav2 is ready |
| 7 | Mission | 15 s after Nav2 is ready |
| 8 | Control panel: **GO MANUAL** / **BACK TO AUTO** | With the mission |

| Option | Default | Effect |
|---|---|---|
| `layout:=fixed` / `layout:=random` | `fixed` | Object layout from the teacher's world |
| `seed:=N` | `-1` | Repeatable random layout (`-1` = new every run) |
| `rviz:=false` | `true` | Run without RViz |
| `checker:=false` | `true` | No bay checker or traffic light |
| `control:=false` | `true` | No control panel |

**Ctrl+C** in that terminal stops everything. To watch the official count, run `ros2 topic echo /assessment/bay_status` in a second terminal.

Optional shortcut: add this line to `~/.bashrc` once, and every run becomes `forklift layout:=random`. It also cleans up anything left from a previous run.

```bash
alias forklift="pkill -f ros2; pkill -f gz; pkill -f ruby; pkill -f forklift_mission; pkill -f object_detector; pkill -f forklift_teleop; pkill -f mission_control; ros2 daemon stop; ros2 daemon start; source ~/pde4430_ws/install/setup.bash; ros2 launch my_bot_description mission_all.launch.py"
```

### Step by step (manual)

Open each step in its own terminal, and run `source ~/pde4430_ws/install/setup.bash` in each one first.

```bash
# 1. World + robot  (layout:=fixed for the standard layout)
ros2 launch my_bot_description forklift_bay.launch.py layout:=random

# 2. (Marking only) bay checker - counts objects inside the yellow line, 0 -> 3
ros2 launch assessment_bay bay_checker.launch.py
ros2 topic echo /assessment/bay_status

# 3. Localisation on the saved empty-arena map (map_server + AMCL)
ros2 launch my_bot_description localization.launch.py

# 4. Tell AMCL the robot is on the start pad (the map origin)
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
 "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, covariance: [0.05,0,0,0,0,0, 0,0.05,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}"

# 5. Nav2  (wait for "Managed nodes are active")
ros2 launch my_bot_description nav2.launch.py

# 6. Object detector
python3 src/my_bot_description/object_detector.py --ros-args -p use_sim_time:=true

# 7. Mission
python3 src/my_bot_description/forklift_mission.py --ros-args \
  -p use_sim_time:=true \
  -p bay_x:=-4.89 -p bay_y:=0.02 -p bay_entry_x:=-3.80 -p bay_entry_y:=-0.05 \
  -p bay_done_radius:=1.00 -p target_order:=largest \
  -p jaw_wide:=-0.25 -p jaw_grip:=0.08 -p tine_out:=0.345
```

To drive the robot by hand, run `python3 forklift_teleop.py` (keyboard control of the base, fork, tines and jaws).

The map was built once with `slam.launch.py`, with the objects removed, and saved to `maps/arena_map.yaml`.








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 5. System overview

```mermaid
flowchart LR
  subgraph Gazebo
    L[gpu_lidar /scan] --> B
    C[camera /camera/image_raw] --> B
    O[diff drive odom + TF] --> B
    B[ros_gz_bridge]
  end
  B --> AMCL[map_server + AMCL<br/>saved empty map]
  B --> DET[object_detector.py<br/>scan minus map]
  DET -->|/detected_markers| MIS[forklift_mission.py<br/>state machine]
  B -->|camera| MIS
  AMCL -->|map→odom| MIS
  MIS -->|NavigateToPose| NAV[Nav2<br/>MPPI controller]
  NAV -->|/cmd_vel| B
  MIS -->|/cmd_vel /fork_cmd /tine_cmd /jaw_cmd| B
```










### Nodes and topics

<p align="center"><img src="src/my_bot_description/Photos/ros_graph.png" alt="ROS 2 node and topic graph of the forklift project" width="100%"></p>

| Node | Package | Subscribes to | Publishes | Why it is used |
|---|---|---|---|---|
| `ros_gz_bridge` | ros_gz_bridge | `/cmd_vel` (Twist), `/fork_cmd` `/tine_cmd` `/jaw_cmd` (Float64) | `/scan` (LaserScan), `/camera/image_raw` (Image), `/odom` (Odometry), `/tf`, `/joint_states`, `/clock` | Connects Gazebo to ROS 2, set up in `config/forklift_bridge.yaml` |
| `robot_state_publisher` | robot_state_publisher | `/joint_states` | `/tf`, `/robot_description` | Turns the URDF and joint angles into the robot's TF tree |
| `map_server` | nav2_map_server | – | `/map` (OccupancyGrid) | Serves the empty-arena map I built once with slam_toolbox |
| `amcl` | nav2_amcl | `/scan`, `/map`, `/initialpose` | `/tf` (map → odom), `/amcl_pose` | Works out where the robot is on the map from the laser alone |
| Nav2 | nav2_bringup | `/scan`, `/map`, `/odom`, `/tf`, `navigate_to_pose` goals | `/cmd_vel` | Drives to staging spots, red-sphere detours and home (NavFn planner, MPPI controller) |
| **`object_detector`** | my_bot_description | `/scan`, `/map`, `/tf` | `/detected_markers` (MarkerArray), `/detected_objects` (PoseArray), `/static_map` | Finds the LiDAR objects: laser points that are not on the saved map |
| **`forklift_mission`** | my_bot_description | `/detected_markers`, `/scan`, `/camera/image_raw`, `/mission_manual` (Bool), `/tf` | `/cmd_vel`, `/fork_cmd`, `/tine_cmd`, `/jaw_cmd`, `/mission_status` (String), `/carry_plan` (Path); sends `navigate_to_pose` goals | The state machine: picks targets, finds the red sphere by camera, carries, packs the bay, returns home |
| **`mission_control`** | my_bot_description | `/mission_status` | `/mission_manual` | The GO MANUAL / BACK TO AUTO panel; opens and closes teleop |
| **`forklift_teleop`** | my_bot_description | – | `/cmd_vel`, `/fork_cmd`, `/tine_cmd`, `/jaw_cmd` | Keyboard control in manual mode |
| **`bay_counter_display`** | my_bot_description | `/assessment/bay_status` (String) | `/bay_counter` (Marker), Gazebo `/marker` service | Traffic light and RViz counter. Display only |
| `bay_checker` | assessment_bay (provided) | `/model/<object>/pose` | `/assessment/bay_status` | Marking only. The robot never reads it |

Nodes in **bold** are the ones I wrote. The start-pad pose is sent to `/initialpose` by a small command inside `mission_all.launch.py`.

**Live ROS graph.** Generated from the running system (`ros2 node info` on every project node while the full mission was running), with ROS-internal topics such as `/bond` and `/rosout` left out. The `navigate_to_pose` action and Nav2's internal links are not reported this way; they are shown in the diagram above.

<p align="center"><img src="src/my_bot_description/Photos/rqt_graph.png" alt="Live ROS graph of the running forklift mission" width="100%"></p>


<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 6. Robot design (`urdf/fork_bot.urdf.xacro`)

- **CAD model.** I designed the forklift in **Autodesk Fusion 360**: the body, wheels, fork carriage and tines. Each part is exported as an STL mesh in `meshes/`. The URDF/xacro then puts these parts together as one robot and adds the moving joints (wheels, fork lift, tine slide, jaws), the LiDAR and camera, and the collision shapes, masses and friction that Gazebo needs.
- **Base.** Differential drive on the front wheels, with low-friction rear wheels acting as casters so turns don't skid. At spawn the robot fits inside a 0.5 m × 0.5 m footprint.
- **Fork mechanism.** It has three actuators, each controlled by its own topic:
  - The fork lifts up and down (`/fork_cmd`).
  - The tines extend and retract (`/tine_cmd`). They fold back no narrower than the body, as on a real forklift.
  - The jaws open and close (`/jaw_cmd`).
  
  The grip surfaces have a high friction coefficient so loads don't slip.
- **LiDAR.** A `gpu_lidar` sits 0.35 m above the floor. It needs the `ogre2` render engine (with `ogre` every ray returns `range_min`).
  - Its minimum range is 0.45 m, so the robot's own mast is never reported as an obstacle.
  - The mast is a solid rail with no slit for the laser. The robot's body visuals carry a `visibility_flags` bit that the LiDAR's `visibility_mask` excludes, so the laser sees through the robot's own body while the GUI still draws it. A check script confirmed 0 self-hits.
- **Camera.** It sits on top of the mast at 0.80 m, tilted 25° down and looking over the forks. That height lets it see the red sphere, which the LiDAR cannot.

### Dimensions

| Item | Value |
|---|---|
| Footprint at spawn (tines retracted) | Fits within 0.50 m × 0.50 m (length ≈ 0.49 m) |
| Length with tines fully extended | ≈ 0.83 m |
| Body (cab) length | 0.36 m |
| Body height (top of cab) | 0.29 m |
| Mast height (top of rails) | 0.78 m |
| Wheelbase / track (wheel centres) | 0.22 m / 0.11 m |
| Wheel diameter / width | 89 mm / 28 mm |
| Drive | Differential, front wheels; rear wheels low-friction casters |
| Fork lift travel | 0 – 0.40 m |
| Tine length / extra reach | 0.45 m / 0.345 m sliding out |
| Jaw opening (gap between tines) | 60 mm – 720 mm |
| Grip force | Up to 25 N per tine |
| Body mass | 8.0 kg (+ 4 × 0.5 kg wheels, 0.6 kg fork) |
| LiDAR | `gpu_lidar`, 0.35 m above the floor, 0.45 m minimum range |
| Camera | 0.80 m above the floor on the mast, tilted 25° down, 640 × 480, 69° horizontal FOV |

### Photos

| Spawn (fits 0.5 m × 0.5 m) | Fork raised |
|---|---|
| ![Spawn](src/my_bot_description/Photos/forklift-spawn.png) | ![Fork up](src/my_bot_description/Photos/fork-up.png) |

| Tines narrow | Tines mid | Tines wide |
|---|---|---|
| ![Narrow](src/my_bot_description/Photos/tynes-narrow.png) | ![Mid](src/my_bot_description/Photos/tynes-mid.png) | ![Wide](src/my_bot_description/Photos/tynes-wide.png) |

**Teleop controls**

![Teleop](src/my_bot_description/Photos/teleop-functions.png)








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 7. Perception

### LiDAR objects: map differencing (`object_detector.py`)
1. The robot first maps the empty arena (walls, pillars and bay only).
2. Each scan is projected into the map frame, using the TF at the scan's own timestamp. Without this, objects appear "smeared" during turns.
3. Returns that land on cells the inflated static map marks as free must be new things, which means the target objects. Walls and pillars cancel out.
4. Returns are clustered. A cluster is confirmed after 25 hits and forgotten after 5 s without one, which removes the short-lived phantoms at pillar edges.
5. The detector publishes the confirmed objects' centres and sizes on `/detected_objects` and `/detected_markers`.

### Red sphere: camera
- The image is checked every 4th pixel with a simple colour test: R > 90 and R > 1.5·G and R > 1.5·B. Nothing else in the arena is red.
- A blob needs 40 pixels to be **found**. Once locked on, it is **tracked** down to 12 pixels, and a missed frame does not count as "lost". This stops the robot swinging between searching and centring.
- Once centred, the sphere's **distance** is worked out from the image row it sits at, using the camera height, the tilt and the field of view. No extra sensor or calibration is needed. That gives its position on the map, which is used for staging.








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 8. Mission (`forklift_mission.py`)

```mermaid
stateDiagram-v2
  [*] --> WAIT
  WAIT --> STAGE: target chosen
  STAGE --> ALIGN
  ALIGN --> OPEN
  OPEN --> APPROACH
  APPROACH --> GRIP
  GRIP --> LIFT
  LIFT --> CARRY
  CARRY --> CARRY_LINE
  CARRY_LINE --> CARRY_IN
  CARRY_IN --> RELEASE
  RELEASE --> WAIT
  WAIT --> SEARCH_LIDAR: nothing seen
  WAIT --> SEARCH_RED: laser objects done
  SEARCH_RED --> CENTRE_RED
  CENTRE_RED --> STAGE_RED: far away or wall in the way
  STAGE_RED --> SEARCH_RED
  CENTRE_RED --> OPEN_RED
  OPEN_RED --> APPROACH_RED
  APPROACH_RED --> CREEP_RED
  CREEP_RED --> GRIP
  WAIT --> HOME_NAV: all delivered
  HOME_NAV --> HOME_IN
  HOME_IN --> HOME_ALIGN
  HOME_ALIGN --> FINISHED
```

**Staging (Nav2).** The robot drives to a pose 0.95 m behind the object, forks facing it, on the line towards the bay mouth. Only a real `STATUS_SUCCEEDED` counts as arriving, so the robot can't "arrive" at an unreachable goal and grip thin air.

**Approach.** The robot steers on the live detection, then holds its heading for the last 0.40 m, where the centre estimate jitters. If it hasn't reached the object after 35 s, it abandons it instead of gripping.

**Grip and lift.**
- **Blue sphere:** the fork is raised to the ball's equator before going in. Gripping lower makes the jaws act as a wedge and push the ball up onto the tines. The jaws then close slowly over 3.5 s, and the fork lifts another 4 cm.
- **Small objects:** held near the tine tips, so the tines don't stick out past them. That lets them go right up to the bay's back wall.

**Carry, without touching a pillar.**
- **Planned route.** A* plans on the saved map with every pillar and wall grown by a margin: 0.65 m (0.75 m for the blue sphere). If no route fits, the margin is reduced step by step. The robot follows the route by pure pursuit (it aims at a point ahead on the route), so it rounds corners instead of spinning on the spot.
- **Swing check.** Before any on-the-spot turn while carrying, the robot checks the whole sweep of the forks and load against the map. If the sweep would touch anything, it first backs straight out the way it came.
- **Gentle driving.** Velocity and acceleration are ramped, and much lower for the blue sphere, so braking never throws the load out of the jaws.
- **Scan avoidance.** The live scan adds a steering nudge away from anything ahead.

**Bay entry and packing.**
- The robot first goes to a point 2.2 m out on the bay's centre line, then drives straight down the line through the mouth, so it never cuts across a corner post.
- The bay's depth (1.19 m) and back wall are measured from the map at startup.
- Objects are packed from the back wall outwards: each one stops a small gap short of the previous one.

**Release.**
- **Small objects:** lower, open fully, then back out with the tines still extended.
- **Blue sphere:** open the jaws first, then lower the empty fork. Lowering while still gripping pressed the ball into the floor and lifted the robot's front end.

**Red sphere.**
- It is centred in the image, and then its distance and map position are estimated.
- If it's further than 1.6 m away, or the straight line to it crosses a wall (the camera can see it over the low bay walls), Nav2 first takes the robot, tines folded, to a clear spot 1.2 m away. That spot must have a clear straight run to the sphere.
- The tines are extended only for the final approach.
- If the robot sees the red sphere close by during any other task, it deals with it first, because neither the costmap nor the LiDAR can see it.




### How close the robot gets

| Situation | Distance kept |
|---|---|
| **Nav2 driving** (staging, detours, going home) | Robot treated as a circle of radius `robot_radius`; it also avoids the costmap's inflation zone where it can (see the Costmap section) |
| **Staging spot** before a pickup | Robot centre at least **0.55 m** from any pillar or wall. If the spot straight behind the object is too close, it tries other approach angles in 15° steps |
| **Run in with the tines out** | The straight line to the object stays **0.32 m** clear on each side |
| **Carrying** (own planned route) | Robot centre **0.65 m** from pillars and walls, **0.75 m** with the big sphere. In tight spots this drops in 0.10 m steps, never below 0.35 m (0.45 m with the sphere) |
| **Turning on the spot** with a load | The whole swing of forks and load stays **5 cm** clear. If not, it turns the long way round, or backs straight out first |
| **Scan avoidance** while carrying | Starts steering away from anything within **1.15 m** ahead |
| **Inside the bay** | No avoidance: it enters on the centre line from 2.2 m out. The first object stops **4 cm** from the back wall, each later one 4 cm from the one before |
| **Last object** | Pushed in until its whole footprint is **12 cm** past the yellow line's inner edge |

### Loading order

The order is not random. It follows a fixed rule, applied to what the sensors can see at that moment.

- **Normally: blue sphere → green cylinder → red sphere.** With `target_order:=largest` the robot takes the biggest LiDAR object it has confirmed. The red sphere is invisible to the LiDAR, so the camera hunt starts only after both LiDAR objects are delivered.
- **The red sphere seen close by** while heading somewhere else: the robot cancels that goal and handles the red sphere first, because neither the laser nor Nav2 can see it. The other object is fetched afterwards. (This happens in the demo video.)
- **The blue sphere not seen yet**, for example hidden behind a pillar: the cylinder goes first.
- **An object that can't be reached:** retried up to 3 times (below), then skipped.

### Safety nets

- **Staging timeout:** if Nav2 hasn't reached a staging spot within **90 s**, the goal is cancelled and retried after 5 s, up to **3 times**.
- **Approach timeout:** if the object isn't reached within **35 s**, the robot gives up instead of gripping thin air.
- **Only real arrivals count:** a Nav2 goal must report `STATUS_SUCCEEDED`.
- **Stall checks:** if the robot stops making progress while carrying, it moves on to the next stage. Turning on the spot doesn't count as a stall.
- **Turns are finished before driving on**, so it never creeps forward halfway through a turn near a pillar.

### Returning to the start pad

Once all three objects are delivered, the mission:

1. Lowers the fork, folds the tines and sets the jaws to rest;
2. Sends Nav2 to a point **0.8 m** in front of the start pad, facing out;
3. Reverses straight onto the pad, slowing as it arrives (at most 0.08 m/s);
4. Turns on the spot to square up with the pad, and logs `parked on the start pad`.

### Manual control: GO MANUAL

<p align="center"><img src="src/my_bot_description/Photos/control-panel.png" alt="Forklift control panel showing AUTO mode, the mission state and the GO MANUAL button" width="45%"></p>

A small control panel (`mission_control.py`) floats on top of Gazebo. It shows the mode (**AUTO** or **MANUAL**) and the mission's current state.

- **GO MANUAL** pauses the mission at once: it cancels any Nav2 goal and stops sending drive commands. Keyboard teleop then opens in a new terminal window.
- **BACK TO AUTO** closes the teleop window and resumes the mission from its WAIT state. Objects already in the bay count as delivered.




### Bay counter: traffic light

<p align="center"><img src="src/my_bot_description/Photos/traffic-light.png" alt="Traffic-light bay counter on top of the loading bay wall in Gazebo" width="55%"></p>

A traffic light stands on top of the loading bay's back wall in Gazebo, so you can see the score at a glance during a run. It has one lamp for each object:

| Lamp | Object |
|---|---|
| 🔵 **Blue** (top) | Large blue sphere |
| 🟢 **Green** (middle) | Green cylinder |
| 🔴 **Red** (bottom) | Small red sphere |

All three lamps start **dim**. A lamp **lights up** as soon as its object is delivered into the bay past the yellow line, so after a full run all three are lit. The order they light up in shows the order the robot delivered the objects.

The light is driven by `bay_counter_display.py`. It reads `/assessment/bay_status` from the provided `bay_checker` and draws the light with Gazebo markers. It also shows "Objects in bay: n / 3" as text in RViz. **It is for display only:** the robot never reads it, so the mission still uses no ground truth.





<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 9. Navigation and localisation

- **Map.** `slam_toolbox` was run once, with no objects in the arena, and the map was saved as `maps/arena_map.pgm/.yaml`.
- **Localisation.** `map_server` with AMCL on that map. The motion noise is `alpha1–5 = 0.2`.
- **Nav2.** It uses the MPPI controller with `PreferForwardCritic` disabled, because the robot often travels forks-first (its −X direction).
- Nav2 is used only for long free-space legs: staging, the red-sphere detours and returning home. Once an object is held, it sits in front of the robot, and Nav2's costmap would treat it as an obstacle. So the approach, carry and release are direct `/cmd_vel` control.



### Costmap

<p align="center"><img src="src/my_bot_description/Photos/costmap.png" alt="Nav2 global costmap of the arena in RViz" width="80%"></p>

Nav2 turns the saved map into a **costmap**: every cell gets a cost that says how risky it is for the robot's centre to be there. In RViz (Map display, colour scheme `costmap`) the colours read:

| Colour | Meaning |
|---|---|
| **Dark purple outline** | The wall or pillar itself, from the map (lethal) |
| **Cyan** | The robot's centre here means its body would touch the obstacle (inscribed). Nav2 never plans through it |
| **Pink → purple → blue fade** | Allowed, but costly. The closer to an obstacle, the higher the cost, so Nav2 prefers the grey areas |
| **Grey** | Free space, no extra cost |
| **Red dots** | The live LiDAR scan |

| Setting (from `config/nav2_params.yaml`) | Global costmap | Local costmap |
|---|---|---|
| `robot_radius`: the robot treated as a circle | 0.28 m | 0.28 m |
| `inflation_radius`: how far the cost fades out | 0.7 m | 0.7 m |
| `cost_scaling_factor`: how fast it fades (higher = steeper) | 3.0 | 3.0 |
| `resolution`: cell size | 0.05 m | 0.05 m |
| Size | Whole saved map | 3 m × 3 m window that moves with the robot |

The **global costmap** covers the whole arena, built from the saved map, and is used to plan routes. The **local costmap** is a small window around the robot, rebuilt from the live laser scan, and is used to steer around anything new.

### Global and local planners

- **Global planner:** `NavfnPlanner` plans a route across the global costmap from the robot to the goal (staging spots, red-sphere detours, the start pad).
- **Local controller:** `MPPIController` follows that route, sampling many possible velocity commands each cycle and picking the one that stays on the path and out of the costly cells. `PreferForwardCritic` is off, because the robot often drives forks-first.
- **While carrying an object** Nav2 is not used: the held object would show up as an obstacle right in front of the robot. The mission plans its own route instead (A* on the saved map, below), and follows it with pure pursuit.
- **Localisation:** AMCL compares each laser scan with the saved map to keep the robot's position correct. The launch file sends the start-pad pose and repeats it until AMCL confirms it.







<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 10. Repository layout

```
my_bot_description/
├── urdf/fork_bot.urdf.xacro      robot model, sensors, Gazebo plugins
├── launch/
│   ├── mission_all.launch.py     ONE command: starts everything below in order
│   ├── forklift_bay.launch.py    teacher's world + spawn forklift (layout, seed passed through)
│   ├── slam.launch.py            mapping
│   ├── localization.launch.py    map_server + AMCL on the saved map
│   └── nav2.launch.py            Nav2 navigation stack
├── config/
│   ├── forklift_bridge.yaml      ROS <-> Gazebo topics
│   ├── nav2_params.yaml
│   └── slam_params.yaml
├── maps/arena_map.{pgm,yaml}     empty-arena map
├── meshes/
├── object_detector.py            LiDAR object detection
├── forklift_mission.py           autonomous mission
├── forklift_teleop.py            keyboard teleoperation
├── mission_control.py            control panel: GO MANUAL / BACK TO AUTO
├── bay_counter_display.py        traffic-light counter on the bay wall (display only)
└── Photos/                       screenshots and the thumbnail used in this README
```








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 11. Testing

Each run was scored by the provided `bay_checker` (`/assessment/bay_status`) and shown live on the traffic light. It was tested on both the fixed layout and random layouts.

| Layout | Objects in bay | Notes |
|---|---|---|
| Fixed | **3/3** | All three objects picked up and placed past the yellow line (blue sphere, green cylinder, red sphere found by camera), then parked on the start pad. Shown in the demo video. |
| Random | **3/3** | All three objects picked up and placed past the yellow line with the objects in random positions (`layout:=random`). |




<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 12. Known limitations

- The bay position (`bay_x/y`, `bay_entry_x/y`) is given as a parameter, measured once from the saved map. It belongs to the arena, not to the objects.
- `lidar_objects:=2` tells the mission how many objects the laser can see. The red sphere is always found by camera.
- When the bay is nearly full, a late small object can end up on the yellow strip, depending on how earlier objects settled (for example, a cylinder that tipped over takes up more depth).
- The red sphere's distance comes from a flat-floor camera model. It's accurate enough for staging, but the final metres are done by visual servoing.
- If AMCL loses track of the robot (for example, after a hard collision), the planned routes become wrong. That's why the carry is designed to keep well clear of pillars.








<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 13. Development history

Work on this project started on **16 Nov 2026**, when the `my_bot_description` package was created. It was then developed and tested locally over the following weeks.

| First worked on | Stage |
|---|---|
| 16 Nov 2026 | Robot model (Fusion 360 meshes, URDF), Gazebo bridge and teleop |
| 16 Dec 2026 | SLAM mapping of the arena |
| 16 Dec 2026 | Localisation (AMCL) and Nav2 set-up |
| 17 Dec 2026 | LiDAR object detection by map differencing |
| 18 Dec 2026 | Fixes from testing: LiDAR self-hits, grip friction, bay centre |
| 18 Dec 2026 | Mission state machine (pick, carry, bay packing, red sphere by camera, return home) |
| 19 Dec 2026 | One-command launch, traffic-light bay counter, GO MANUAL control panel |

The dates above are the creation dates of the files for each stage, taken from my computer.

The code was only pushed to GitHub near the deadline: the first commit is dated **17 Dec 2026** (31 commits so far). For that reason the early commits contain several of the stages above at once, and only the later commits show changes one by one. The commit dates show when the work was uploaded, not when it was done.

Problems found in testing and fixed along the way: fake deliveries on unreachable goals, wheel skid (caster friction), phantom detections while turning, the large sphere slipping out of the jaws, pillar contact while carrying (planned routes, swing check), the red-sphere camera search, bay packing, staging time-outs and returning home.





<sub><a href="#contents">↑ Back to contents</a></sub>

---

## 14. Acknowledgement of AI use

I used generative AI (Anthropic's Claude) as an additional tool during this project, alongside lecture material, the ROS 2 / Nav2 / Gazebo documentation and my own testing. All design decisions, testing and the final submission are my own.

**My work**
- Chose the overall approach: a forklift that finds objects with LiDAR and camera only, with no ground-truth poses.
- Designed the forklift body, wheels, fork carriage and tines in Autodesk Fusion 360 and brought them into the URDF.
- Ran every test in Gazebo, recorded what went wrong (screenshots and screen recordings) and decided what had to change. Examples: the blue-sphere release sequence, never touching a pillar, pushing the last object past the yellow line, the spawn position.
- Specified the extra features (one-command launch, traffic-light counter on the bay wall, GO MANUAL control panel) and accepted or rejected each change after testing it.
- Tuned the values against the simulation, integrated everything in my workspace and managed the GitHub repository.
- Recorded and narrated the demo video.

**What AI helped with**
- Drafting and debugging parts of the Python code (mission state machine, launch file, display and control-panel nodes) from my descriptions of the behaviour I wanted and the problems I saw.
- Explaining ROS 2 / Nav2 concepts and error messages.
- Drafting and formatting this README and the video thumbnail.

Every AI suggestion was reviewed, run and tested by me before it was kept. Many were changed or rejected after testing, and I am responsible for the final code and documentation.
