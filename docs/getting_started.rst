Getting Started
===============

This guide walks from unboxing and Ethernet setup to enabling Sawyer, running ``ros2_control``,
and teleoperating the arm.

Supported Platforms
-------------------

- **ROS 2 distributions:** Jazzy (Ubuntu 24.04), Kilted (Ubuntu 24.04), Lyrical (Ubuntu 26.04)
- **Middleware:** ``rmw_zenoh_cpp``
- **Bridge container:** ``ghcr.io/rethoughtrobotics/sawyer-zenoh:<distro>`` (``jazzy``, ``kilted``)

1. Set Up the Bridge
--------------------

Clone `sawyer_zenoh <https://github.com/RethoughtRobotics/sawyer_zenoh>`_ and run the one-time
Ethernet and Zenoh setup:

.. code-block:: bash

   git clone https://github.com/RethoughtRobotics/sawyer_zenoh.git ~/sawyer_zenoh
   source /opt/ros/${ROS_DISTRO}/setup.bash
   bash ~/sawyer_zenoh/setup.sh
   source ~/.bashrc

Start the bridge in a dedicated terminal:

.. code-block:: bash

   sawyer_start

2. Build SawyerSDK
------------------

.. code-block:: bash

   git clone https://github.com/RethoughtRobotics/SawyerSDK.git ~/SawyerSDK
   cd ~/SawyerSDK
   source /opt/ros/${ROS_DISTRO}/setup.bash
   rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -r -y
   colcon build --base-paths src --symlink-install
   source install/setup.bash

3. Verify Connection and Enable
-------------------------------

.. code-block:: bash

   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   unset ROS_DOMAIN_ID
   ros2 topic echo /robot/state --once
   ros2 run intera_tools enable_robot -e
   ros2 run intera_tools home_joints
