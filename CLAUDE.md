# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

This is a ROS 2 (Foxy) workspace that ports the Rethink Robotics Intera SDK (originally ROS 1 / Noetic) to ROS 2. The robot is a Sawyer arm. The ROS 1 originals live in `~/ros_bridge/rethink_ws/src/intera_sdk` and serve as the reference during porting.

The full runtime environment bridges ROS 1 and ROS 2 via `ros1_bridge`:
- Sawyer robot runs a ROS 1 master at `10.42.0.2:11311`
- `ros1_bridge dynamic_bridge` (in `~/bridge_ws`) bridges topics/services between the two stacks
- This workspace (`ros2_ws`) contains the ported ROS 2 SDK

## Build & Run

```bash
# Source ROS 2 environment
source /opt/ros/foxy/setup.bash

# Build all packages
cd ~/ros_bridge/ros2_ws
colcon build --symlink-install

# Build a single package
colcon build --symlink-install --packages-select intera_interface

# Source the workspace
source install/setup.bash
```

## Linting & Tests

```bash
# Run ament linting tests for a package (flake8, pep257, mypy, copyright)
cd ~/ros_bridge/ros2_ws
colcon test --packages-select intera_interface
colcon test-result --verbose

# Run just mypy
python3 -m mypy src/intera_interface/intera_interface/

# Ruff (line length 120, single quotes, LF line endings — see .ruff.toml)
ruff check src/
ruff format src/
```

The `.ruff.toml` at the workspace root enforces: 120-char lines, 4-space indent, single quotes, LF endings, rules E4/E7/E9/F/I.

## Architecture

### Package layout

| Package | Purpose |
|---|---|
| `intera_interface` | Core Python SDK — all hardware interface classes |
| `intera_examples` | Runnable example scripts (entry points in setup.py) |
| `intera_tools` | Standalone nodes: `enable_robot`, `joint_trajectory_action_server` |
| `intera_common/intera_core_msgs` | Custom ROS 2 message/service definitions (ported from ROS 1) |
| `intera_common/intera_motion_msgs` | Motion-specific message definitions |
| `intera_common/intera_tools_description` | Tool/gripper URDF descriptions |
| `sawyer_description` | Sawyer robot URDF and meshes |
| `sawyer_moveit_config` | MoveIt 2 configuration and launch files |

### intera_interface sub-packages

The `intera_interface` Python package contains several sub-packages:

- **`intera_interface/`** — hardware interface classes: `Limb`, `Cuff`, `Head`, `HeadDisplay`, `Lights`, `Navigator`, `Gripper`, `DigitalIO`, `RobotEnable`, `RobotParams`, `JointLimits`
- **`intera_io/`** — low-level IO base layer: `IOInterface` (subscribes to `IODeviceConfiguration`/`IODeviceStatus`, publishes `IOComponentCommand`), `IODeviceInterface` extends it per-device
- **`intera_control/`** — `PID` controller
- **`intera_dataflow/`** — utilities: `Signal` (observer pattern using weak references), `wait_for()` (polls a predicate via `rclpy.spin_once`)
- **`intera_joint_trajectory_action/`** — `JointTrajectoryActionServer` implementing `FollowJointTrajectory` action, plus `minjerk` and `bezier` interpolation helpers
- **`intera_motion_interface/`** — higher-level motion planning: `MotionTrajectory`, `MotionWaypoint`, `MotionWaypointOptions`, `MotionControllerActionClient`, `InteractionOptions`, `InteractionPublisher`

### Key design patterns

**Node injection**: Unlike the original rospy SDK (which used global ROS state), all ported classes accept a `node: Node` parameter in `__init__`. The caller creates and owns the node; interface objects store `self._node` and call `self._node.create_subscription(...)`, `self._node.create_publisher(...)`, etc.

**RobotParams bootstrap**: `RobotParams(node)` is always constructed first. It declares `robot_config.*` parameters on the node and populates them by subscribing to `/joint_states` (to infer joint/limb names) since there is no ROS 2 parameter server equivalent to the ROS 1 one. Most other interface classes call `RobotParams` internally to discover joint names.

**QoS profiles**: IO state topics use `TRANSIENT_LOCAL` durability (latched equivalent). Config topics use `BEST_EFFORT`. Match these when adding new subscriptions.

**Signal pattern**: `intera_dataflow.Signal` is used for config/state change callbacks within `IOInterface`. Connect with `signal.connect(callback)`.

### Bridge environment

The robot network uses:

```
ROS_MASTER_URI=http://10.42.0.2:11311
ROS_IP=10.42.0.1
```

Topic/service names mirror the original Intera SDK (e.g., `robot/limb/right/follow_joint_trajectory`, `io/robot/cuff/config`), since the bridge forwards them unchanged.

## Porting Notes

When porting a file from `~/ros_bridge/rethink_ws/src/intera_sdk/`:
1. Replace `import rospy` with `import rclpy` and add `from rclpy.node import Node`
2. Replace `rospy.Publisher`/`rospy.Subscriber` with `node.create_publisher`/`node.create_subscription`
3. Replace `rospy.get_param` with `node.get_parameter(...).value` (declare first if needed)
4. Replace `rospy.Rate`/`rospy.sleep` with `rclpy`-based equivalents or `intera_dataflow.wait_for`
5. Replace `rospy.loginfo/logwarn/logerr` with `node.get_logger().info/warn/error`
6. Add `node: Node` as first parameter to `__init__` and propagate it to sub-objects
