# Isaac Sim ROS2 Test Script

This directory contains `isaacsim_ros2_test.py`, a lightweight Isaac Sim script to emulate your robot's topics for end-to-end testing of the workspace.

It publishes:

- `/joint_states` (sensor_msgs/JointState)
- `/vectornav/raw/common` (vectornav_msgs/CommonGroup) — if the custom message is available
- `/joy` (sensor_msgs/Joy)

It subscribes to:

- `/joint_cmds` (interfaces/CustomJointState) — if available
- `/joint_cmd_debug` (sensor_msgs/JointState)

## Prerequisites

- Isaac Sim installed on Linux (tested with 2023.x/4.0+).
- ROS 2 Humble (or matching version used by your workspace).
- Build this workspace and source it so Python can import custom messages (`interfaces`, `vectornav_msgs`).

## Quick Start

1. In a terminal, source ROS and your workspace:

```bash
source /opt/ros/humble/setup.bash
cd /home/humanoid/HoangAnh/sandbox_ws
source install/setup.bash
```

2. Launch your ROS 2 stack (e.g., the planner):

```bash
ros2 launch launch_scripts test_all.launch.py
```

3. In another terminal, start Isaac Sim with the test script:

```bash
cd <ISAAC_SIM_ROOT>
./python.sh /home/humanoid/HoangAnh/sandbox_ws/src/launch_scripts/isaacsim/isaacsim_ros2_test.py
```

If you prefer to start via `isaac-sim.sh`, you can use:

```bash
./isaac-sim.sh --/app/isaacsim.script="/home/humanoid/HoangAnh/sandbox_ws/src/launch_scripts/isaacsim/isaacsim_ros2_test.py"

or in ws2
/home/humanoid2/Downloads/isaac-sim-standalone-4.5.0-linux-x86_64/python.sh /home/humanoid2/Marsha/ros2_ws/src/launch_scripts/isaacsim/isaacsim_lowerbody_imitationlearning.py
```

## Notes

- The script does not load a specific robot USD; it emulates the signals your code expects, which is ideal for topic-level integration tests.
- If `interfaces` or `vectornav_msgs` are not found, the script will continue using only standard messages and log a warning.
- Joint names are derived from your `robot_controller.yaml` and fixed in the script for convenience.
