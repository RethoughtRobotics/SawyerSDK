About
=====

This is an open source ROS 2 port of the Sawyer (Intera) SDK originally developed by Rethink
Robotics. It supports ROS 2 Jazzy, Kilted, and Lyrical on Ubuntu 24.04 and 26.04 without
requiring ROS 1 on the developer workstation.

The project is hosted on GitHub under `RethoughtRobotics <https://github.com/RethoughtRobotics>`_.

ROS 1 Heritage
--------------

Sawyer runs Intera (ROS 1) onboard. The `Sawyer Bridge <https://github.com/RethoughtRobotics/sawyer_zenoh>`_
runs in a container to bridge Sawyer's ROS 1 topics, services, and actions to ROS 2 over Zenoh
(``rmw_zenoh_cpp``).

Original Rethink Robotics Documentation Archive
-----------------------------------------------

The original ``sdk.rethinkrobotics.com`` Intera wiki is no longer online, but snapshots are
preserved on the Internet Archive Wayback Machine and on GitHub:

- `Original Intera SDK Wiki Home (Wayback Machine) <https://web.archive.org/web/20230128035024/https://sdk.rethinkrobotics.com/intera/Main_Page>`_
- `Sawyer Hardware Specifications (Wayback Machine) <https://web.archive.org/web/20221126215159/https://sdk.rethinkrobotics.com/intera/Hardware_Specifications>`_
- `RethinkRobotics GitHub Organization <https://github.com/RethinkRobotics>`_

Legal Notice and Disclaimer
---------------------------

This is an independent, community-maintained open source project. It is not affiliated
with, sponsored by, endorsed by, or associated with Rethink Robotics, Rethink Robotics
GmbH, the Hahn Group, or any of their subsidiaries, affiliates, or successors.

The original code, documentation, and tooling authored in this repository are not the
intellectual property of Rethink Robotics.

Sawyer, Baxter, Intera, and Rethink Robotics are trademarks or registered trademarks of their
respective owners.

THIS SOFTWARE AND DOCUMENTATION ARE PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE, SAFETY, REGULATORY COMPLIANCE, AND NONINFRINGEMENT.
IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE FOR ANY CLAIM, DAMAGES, OR OTHER
LIABILITY ARISING FROM THE USE OF THIS SOFTWARE OR HARDWARE.
