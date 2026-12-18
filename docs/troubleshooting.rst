Troubleshooting
===============

No Topics Visible in ROS 2
--------------------------

Verify that ``RMW_IMPLEMENTATION=rmw_zenoh_cpp`` is exported, ``ROS_DOMAIN_ID`` is unset, and
the ``sawyer_zenoh`` bridge container is running on the same ROS 2 distro tag as your host:

.. code-block:: bash

   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   unset ROS_DOMAIN_ID
   docker ps
   ros2 topic list

Cannot Reach ``10.42.0.2``
--------------------------

Check that the Ethernet cable is connected directly to Sawyer and the ``Rethink`` NetworkManager
profile is active:

.. code-block:: bash

   nmcli connection up Rethink
   ping -c 2 10.42.0.2

Message Type Hash Mismatch Over Zenoh
-------------------------------------

``rmw_zenoh_cpp`` requires identical ROS 2 message definitions on the host and inside the bridge
container. Rebuild ``SawyerSDK`` and pull the matching ``ghcr.io/rethoughtrobotics/sawyer-zenoh``
image for your ROS 2 distribution.
