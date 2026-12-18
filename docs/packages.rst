Packages
========

Core Interfaces and Descriptions
--------------------------------

- ``intera_common``: Metapackage for shared Intera message and tool definitions.
- ``intera_core_msgs``: Core ROS 2 message and service interfaces for Sawyer (with ``ros1_bridge`` mapping rules).
- ``intera_motion_msgs``: Motion trajectory and waypoint action/message definitions.
- ``intera_tools_description``: End-effector and electric gripper meshes and URDF macros.
- ``sawyer_description``: Sawyer URDF, xacro macros, meshes, and ``sawyer.ros2_control.xacro``.

Control, Bringup, and Teleoperation
-----------------------------------

- ``sawyer_ros2_control``: C++ ``hardware_interface::SystemInterface`` bridging ``/robot/joint_states`` and ``/robot/limb/right/joint_command`` for Jazzy, Kilted, and Lyrical.
- ``sawyer_bringup``: Idiomatic ROS 2 launch bringup (``robot.launch.py``) and YAML defaults.
- ``sawyer_teleop``: Pinocchio FK/Jacobian, bounded least-squares differential IK, and jerk-limited setpoint streaming for VR, cuff, and policy control.
- ``sawyer_moveit_config``: MoveIt 2 SRDF, kinematics, and planning configuration.

Python SDK, Tools, and Examples
-------------------------------

- ``intera_interface``: Python client library (``Limb``, ``Gripper``, ``Head``, ``HeadDisplay``, ``Cuff``, ``Navigator``, ``Cameras``, ``RobotEnable``, ``intera_motion_interface``).
- ``intera_tools``: CLI utilities (``enable_robot``, ``home_joints``, ``calibrate_arm``).
- ``intera_examples``: Reference scripts for Cartesian motion, playback, cameras, and I/O.
- ``intera_external_devices``: Joystick input adapters.
