Configuration Guide
===================

Bringup Defaults (``sawyer_bringup/config/robot.yaml``)
-------------------------------------------------------

.. code-block:: yaml

   mode: vr              # vr, hand, or policy
   control: direct       # direct or ros2_control
   electric_gripper: false
   sim: false

Teleop Settings (``sawyer_teleop/config/teleop.yaml``)
------------------------------------------------------

Defines Sawyer's 7-DOF joint position, velocity, and acceleration limits (``right_j0`` through
``right_j6``), bounded least-squares IK damping and nullspace posture gain, TCP frame offset,
and home pose.

VR and Policy Topics (``sawyer_teleop/config/vr.yaml``)
-------------------------------------------------------

Configures VR target, trigger, home button, and policy path topics along with default linear
(``0.3 m/s``) and angular (``1.0 rad/s``) speed limits.

ros2_control Controllers (``sawyer_ros2_control/config/ros2_controllers.yaml``)
-------------------------------------------------------------------------------

Configures ``controller_manager`` at 100 Hz with ``joint_state_broadcaster`` and
``right_arm_controller`` (``joint_trajectory_controller/JointTrajectoryController``).
