Concepts
========

Architecture Overview
---------------------

Sawyer runs Intera (ROS 1) onboard. The ``sawyer_zenoh`` container runs ``ros1_bridge`` and
``rmw_zenohd`` on the host workstation, exposing Sawyer's native ROS 1 topics, services, and
actions directly to ROS 2 over ``rmw_zenoh_cpp``.

Joint Layout and Kinematic Chain
--------------------------------

Sawyer has a single 7-DOF arm named ``right`` with joints ``right_j0`` through ``right_j6``,
terminating at the ``right_hand`` frame.

Control Modes
-------------

``intera_core_msgs/msg/JointCommand`` supports four control modes:

1. **Position Mode (1):** Commands joint positions (``position[]``, rad) through Sawyer's onboard
   safety and collision-avoidance filter.
2. **Velocity Mode (2):** Commands joint velocities (``velocity[]``, rad/s).
3. **Torque Mode (3):** Commands joint torques (``effort[]``, Nm) directly.
4. **Trajectory Mode (4):** Commands synchronized position, velocity, and acceleration setpoints.

``sawyer_ros2_control`` exposes position, velocity, and effort command interfaces and maps them
directly to ``POSITION_MODE``, ``VELOCITY_MODE``, and ``TORQUE_MODE``.
