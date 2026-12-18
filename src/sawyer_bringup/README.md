# sawyer_bringup

Idiomatic ROS 2 launch bringup for Rethink Robotics Sawyer.

## Usage

```bash
# VR teleoperation (default)
ros2 launch sawyer_bringup robot.launch.py mode:=vr

# Kinesthetic cuff teaching
ros2 launch sawyer_bringup robot.launch.py mode:=hand

# Policy plan execution
ros2 launch sawyer_bringup robot.launch.py mode:=policy

# ros2_control hardware interface and JointTrajectoryController
ros2 launch sawyer_bringup robot.launch.py control:=ros2_control

# Mock hardware simulation (no physical robot)
ros2 launch sawyer_bringup robot.launch.py control:=ros2_control sim:=true
```
