# Sawyer ROS 2 SDK

![ROS2 Jazzy](https://img.shields.io/badge/ROS2_Jazzy-compatible-brightgreen?logo=ros&logoColor=white)
![ROS2 Kilted](https://img.shields.io/badge/ROS2_Kilted-compatible-brightgreen?logo=ros&logoColor=white)
![ROS2 Lyrical](https://img.shields.io/badge/ROS2_Lyrical-compatible-brightgreen?logo=ros&logoColor=white)
![MoveIt2](https://img.shields.io/badge/MoveIt2-compatible-blue)

Open source ROS 2 SDK for the Rethink Robotics Sawyer 7-DOF collaborative robot.
Supports ROS 2 **Jazzy**, **Kilted**, and **Lyrical** on Ubuntu 24.04 and 26.04 with
[sawyer_zenoh](https://github.com/RethoughtRobotics/sawyer_zenoh). Looking for Baxter? See
[BaxterSDK](https://github.com/RethoughtRobotics/BaxterSDK).

## Packages

- `intera_common`, `intera_core_msgs`, `intera_motion_msgs`, `intera_tools_description`: ROS 2 interfaces (with `ros1_bridge` mapping rules) and tool meshes.
- `sawyer_description`, `sawyer_moveit_config`: URDF/xacro, `sawyer.ros2_control.xacro`, and MoveIt 2 config.
- `sawyer_ros2_control`: C++ `ros2_control` `SystemInterface` bridging `/robot/joint_states` and `/robot/limb/right/joint_command`.
- `sawyer_teleop`: End-effector teleoperation (VR, kinesthetic cuff, and policy path streaming) with Pinocchio FK/Jacobian and bounded least-squares differential IK.
- `sawyer_bringup`: Idiomatic ROS 2 launch bringup (`robot.launch.py`) and YAML defaults.
- `intera_interface`, `intera_tools`, `intera_examples`, `intera_external_devices`: Python SDK, CLI tools, and examples.

## Quick start

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
```

### Launch bringup

```bash
# VR teleoperation
ros2 launch sawyer_bringup robot.launch.py mode:=vr

# Kinesthetic cuff teaching
ros2 launch sawyer_bringup robot.launch.py mode:=hand

# Policy plan execution
ros2 launch sawyer_bringup robot.launch.py mode:=policy

# ros2_control with JointTrajectoryController (use sim:=true for mock hardware)
ros2 launch sawyer_bringup robot.launch.py control:=ros2_control
```

## Documentation

Build the Sphinx documentation locally:

```bash
pip install -r docs/requirements.txt
sphinx-build -W -b html docs docs/_build/html
```
