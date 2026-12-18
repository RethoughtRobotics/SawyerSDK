Tutorials
=========

End-Effector Teleoperation
--------------------------

Launch Sawyer teleoperation through ``sawyer_bringup``:

.. code-block:: bash

   # VR teleoperation
   ros2 launch sawyer_bringup robot.launch.py mode:=vr

   # Kinesthetic cuff teaching
   ros2 launch sawyer_bringup robot.launch.py mode:=hand

   # Policy plan execution
   ros2 launch sawyer_bringup robot.launch.py mode:=policy

ros2_control and MoveIt 2
-------------------------

Launch the ``sawyer_ros2_control`` hardware interface and ``JointTrajectoryController``:

.. code-block:: bash

   # Real hardware (via sawyer_zenoh bridge)
   ros2 launch sawyer_bringup robot.launch.py control:=ros2_control

   # Mock hardware (no physical robot required)
   ros2 launch sawyer_bringup robot.launch.py control:=ros2_control sim:=true

SDK Examples
------------

.. code-block:: bash

   # Wobble the head display
   ros2 run intera_examples head_wobbler

   # Move to a Cartesian pose via intera_motion_interface
   ros2 run intera_examples go_to_cartesian_pose

   # Record and play back joint trajectories
   ros2 run intera_examples joint_recorder -f demo.csv
   ros2 run intera_examples joint_position_file_playback -f demo.csv

   # Display hand or head camera feed
   ros2 run intera_examples camera_display
