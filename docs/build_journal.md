# Build journal (chronological, append-only)

## Thu 26 Nov
- Installed ros-humble-ros-gz, robot_localization, py_trees_ros, twist_mux (Parth ran apt; sudo
  needs his password).
- Skeleton: 9 packages, colcon build OK (2d9ccae).
- Xacro + sensors + corridor world + bridge (eeb8446). Headless test found three problems: sensor
  frame names after fixed-joint lumping, ultrasonic floor hits, LaserScan conversion dropping rows.
  All fixed (see docs/design/01_robot_and_sensors.md).
- Parth confirmed GUI + teleop works.

## Mon 30 Nov
- Switched to build-first mode. Background subagents started for coverage maths, safety package
  and the three worlds.
