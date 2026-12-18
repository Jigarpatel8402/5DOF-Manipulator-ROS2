# manipulator_description

5-DOF arm + 1-DOF parallel gripper (5+1). ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

## Build
```bash
cp -r manipulator_description ~/arm_ws/src/
cd ~/arm_ws
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
colcon build --symlink-install
source install/setup.bash
chmod +x src/manipulator_description/scripts/gripper_command.py   # once, needed with --symlink-install
```

## Run
```bash
ros2 launch manipulator_description display.launch.py                  # RViz + sliders, no physics
ros2 launch manipulator_description gazebo.launch.py                   # Gazebo + controllers
ros2 launch manipulator_description gazebo.launch.py headless:=true rviz:=true   # weak GPU / VirtualBox
```

## Move it
```bash
ros2 control list_controllers      # joint_state_broadcaster, arm_controller, gripper_controller = active

ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint1,joint2,joint3,joint4,joint5], points: [{positions: [0.5,0.4,-0.3,0.2,0.0], time_from_start: {sec: 2}}]}"

ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 1.0}"   # open
ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 0.0}"   # close
```

## What was changed from the SolidWorks export
| Export | Here | Why |
|---|---|---|
| Y-up | `world` link + roll 90 deg | Gazebo/ROS are Z-up |
| `join1`, `join3` | `joint1`, `joint3` | typos |
| effort = 0, velocity = 0 | 5/5/3/1/1 N*m, 2 rad/s | zero = joint cannot move. **Replace with your servo specs** (top of xacro) |
| gripper closed loops | loop broken, 8 joints follow one angle | URDF is a tree |
| `jaw*link12`, `jaw*link22` | removed | duplicates of `jaw*link1/2` created by loop-breaking |
| `end1`, `end2` (empty STL, 0.73 kg each) | massless `tcp` frame | placeholders with bogus mass |
| gear1 limit [-3.08, 0.52] | [-0.52, 0.98] | from mesh geometry: widest at -0.52, jaws touch at ~1.0. Edit `g_open`/`g_closed` if your servo differs |
| base collision = 6.8k-face mesh | box | faster physics |

Arm limits for joints 1-5 are exactly as exported.

## Gripper
One logical DOF (gear1 angle theta). Multipliers: gear1 +1, gear2 -1, jaw1 -1, jaw2 +1, jaw1 bars +1, jaw2 bars -1.
`scripts/gripper_command.py` converts `/gripper/command` (0 closed .. 1 open) into the 8 joint targets.
In RViz mode (`sim:=false`) the same relation is expressed with `<mimic>` tags.

## Next
MoveIt 2: run the MoveIt Setup Assistant on `urdf/manipulator.urdf.xacro` (planning group `arm` = joint1..joint5, tip link `tcp`).

---

# Dynamic TCP (`scripts/tcp_calculator.py`)

The grasping point of the gripper is the **intersection of the extended Y axis of `end1`** (fixed to `link5`)
**and the extended X axis of `end2`** (fixed to `jaw1`). `end2` moves with the gripper, so the TCP slides relative to
`end1`. The node starts automatically from both launch files.

## How it works
1. Every cycle it looks up `end1 <- end2` in TF. TF comes from `robot_state_publisher`, which uses the *measured*
   `/joint_states` (joint_state_publisher_gui in RViz mode, `joint_state_broadcaster` in Gazebo). Commanded gripper
   values are never used.
2. In the `end1` frame it intersects line 1 (`end1` origin, direction Y) with line 2 (`end2` origin, direction = X axis
   of `end2`, rotated into `end1`). The general closest-point solution is used, so non-perpendicular and rotated
   frames are handled.
3. The result is **rejected (nothing published)** if: the axes are parallel/nearly parallel
   (`|sin angle| < 0.01`), skew (closest-point gap > 0.5 mm), further than 0.5 m, non-finite, or the TF is missing or
   older than 1 s. `/tcp/status` says why and the node logs a throttled warning.
4. It queries `base_link <- end1` at the **same timestamp** as the gripper transform, so arm and gripper data are from
   one instant. All outputs carry that TF timestamp (sim time in Gazebo, wall time in RViz mode). One output per new
   stamp, at most `publish_rate` (50 Hz).

What the model geometry actually does (verified from your URDF): `end2` keeps exactly the orientation of `end1` at every
gripper angle (parallelogram linkage), so the two axes stay perpendicular and in one plane. The TCP therefore lies on the
`end1` Y axis and slides from **11.0 mm (open) to 41.7 mm (closed)** along it. The code does not rely on this; it is
checked numerically every cycle.

## Interfaces
| Interface | Type | Meaning |
|---|---|---|
| `/tcp/position` | `geometry_msgs/PointStamped` | TCP in `base_link` |
| `/tcp/pose` | `geometry_msgs/PoseStamped` | TCP in `base_link`; orientation = orientation of `end1` |
| TF `end1 -> tcp_dynamic` | dynamic TF | translation = TCP offset, identity rotation |
| `/tcp/offset` | `geometry_msgs/PointStamped` | same offset, in the `end1` frame |
| `/tcp/status` | `diagnostic_msgs/DiagnosticStatus` | OK/ERROR, reason, gap, sin(angle), s, t |
| `/tcp/target_pose` (in) -> `/tcp/end1_target_pose` (out) | `PoseStamped` | MoveIt helper, see below |

Parameters (`--ros-args -p name:=value`): `base_frame`, `ref_frame`, `axis_frame`, `tcp_frame`, `end1_axis` (y),
`end2_axis` (x), `publish_rate`, `parallel_sin_tolerance`, `skew_tolerance`, `max_distance`, `max_age`, `tf_timeout`.

## Files changed vs. your uploaded package
| File | Change |
|---|---|
| `scripts/tcp_calculator.py` | **new** |
| `launch/display.launch.py` | starts the node (`use_sim_time:=false`) |
| `launch/gazebo.launch.py` | starts the node (`use_sim_time:=true`) |
| `rviz/manipulator.rviz` | `tcp_dynamic` added to the enabled TF frames |
| `CMakeLists.txt` | installs `tcp_calculator.py` |
| `package.xml` | adds `geometry_msgs`, `diagnostic_msgs`, `tf2_ros`, `tf2_ros_py`, `python3-numpy` |
| `README.md` | this section |

**Not changed:** `manipulator.urdf.xacro`, `manipulator.ros2_control.xacro`, `controllers.yaml`, `gripper_command.py`,
meshes, all joint origins/axes/limits. `end1`/`end2` already have no mass, inertia or collision. There is no `tcp` link
in your current URDF, so `tcp_dynamic` cannot conflict with anything. (`manipulator.ros2_control.xacro` still has the old
joint names but is not included by your xacro, so it is unused.)

## Build and run
```bash
cd ~/Robotics/Manipulator/workspace
rosdep install --from-paths src --ignore-src -r -y      # or: sudo apt install ros-jazzy-tf2-ros-py ros-jazzy-diagnostic-msgs
colcon build --symlink-install && source install/setup.bash
ros2 launch manipulator_description display.launch.py   # RViz mode
ros2 launch manipulator_description gazebo.launch.py rviz:=true
```

## Validation procedure
Open a second terminal (`source install/setup.bash`).
```bash
ros2 node list                          # expect /tcp_calculator
ros2 topic list | grep tcp              # /tcp/position /tcp/pose /tcp/offset /tcp/status /tcp/end1_target_pose /tcp/target_pose
ros2 param get /tcp_calculator use_sim_time      # true in Gazebo launch, false in display launch
ros2 topic echo /tcp/status --once               # level 0, "TCP valid", gap_mm ~ 0.0003
ros2 topic echo /tcp/position
ros2 topic echo /tcp/pose
ros2 run tf2_ros tf2_echo end1 end2
ros2 run tf2_ros tf2_echo end1 tcp_dynamic
ros2 run tf2_ros tf2_echo base_link tcp_dynamic
ros2 topic hz /tcp/pose                          # ~50 Hz in Gazebo; about the joint_state_publisher_gui rate (typically 10 Hz) in RViz mode
```

**Gripper sweep (Gazebo).** Command the gripper and compare `tf2_echo end1 tcp_dynamic`. The translation must be
`(0, y, 0)` with:

| `/gripper/command` | gear1 angle | expected `y` (end1 frame) |
|---|---|---|
| 1.0 (open) | -0.520 rad | 11.10 mm |
| 0.75 | -0.145 | 22.36 mm |
| 0.5 | +0.230 | 32.03 mm |
| 0.25 | +0.605 | 38.79 mm |
| 0.0 (closed) | +0.980 | 41.67 mm |

```bash
for v in 1.0 0.75 0.5 0.25 0.0; do
  ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: $v}"; sleep 3
  ros2 run tf2_ros tf2_echo end1 tcp_dynamic --once 2>/dev/null | grep -A1 Translation
done
```
In RViz mode drag the `gear1_joint` slider (range -0.52 .. 0.99) instead.

**Arm motion.** Move the arm (see "Move it" above) and watch `/tcp/position` change while `/tcp/offset` stays
constant (the offset depends only on the gripper). Reference values with the gripper at 0 rad and a zero arm pose:
`/tcp/position` = (0.00515, 0.44852, -0.00688) in `base_link`. With `joint2 = 0.5 rad` it becomes
(0.00515, 0.40836, 0.16414). Note: `base_link` keeps the SolidWorks axes (Y is up) because your
`world_to_base` joint rotates it into the Z-up `world` frame.

**TF conflicts / timestamps.**
```bash
ros2 topic info /tf -v | grep "Node name"        # robot_state_publisher and tcp_calculator only
ros2 run tf2_tools view_frames                   # tcp_dynamic must have exactly one parent: end1
ros2 run tf2_ros tf2_monitor end1 tcp_dynamic    # small average delay, no "extrapolation" or "jump back" errors
ros2 topic echo /tcp/pose --field header.stamp   # Gazebo: must track `ros2 topic echo /clock`; RViz mode: wall time
```
**Invalid-case check.** Parameters are read at start-up, so start a second, throw-away instance whose axes are
parallel (it stays silent on TF and `/tcp/*` and only reports on a remapped status topic):
```bash
python3 $(ros2 pkg prefix manipulator_description)/lib/manipulator_description/tcp_calculator.py --ros-args \
  -r __node:=tcp_test -p end2_axis:=y -p tcp_frame:=     tcp_test_frame -p use_sim_time:=true \
  -r /tcp/status:=/tcp_test/status          # use_sim_time:=false in RViz mode
ros2 topic echo /tcp_test/status --once     # level 2 (ERROR), "axes parallel or nearly parallel ..."
```
`tcp_test_frame` and the main `/tcp/*` topics must NOT update from this instance. Stop it with Ctrl+C.

## MoveIt 2 notes (not implemented)
* A dynamic TF frame is **not** a planning tip: MoveIt plans for a link of the URDF. Plan for **`end1`** (fixed
  relative to `link5`) and treat the TCP as `end1` plus a gripper-dependent offset.
* `/tcp/offset` gives that offset in the `end1` frame. It depends only on the gripper opening, not on the arm.
* To place the TCP at a pose `T_base_tcp`, send it to `/tcp/target_pose`. `/tcp/end1_target_pose` returns
  `T_base_end1 = T_base_tcp * inverse(T_end1_tcp)` with `T_end1_tcp = [I | offset]` (TCP orientation = `end1`
  orientation). Use that as the MoveIt goal for `end1`. It is exact for the gripper opening at that instant; if the gripper
  opens or closes during the motion, recompute.
* For a physical gripper encoder, publish the gripper joint angles in `/joint_states`; nothing in this node changes.
  Only `gear1_joint` and `jaw1_joint` affect `end2`.
