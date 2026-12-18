// Copyright 2026 Andnet DeBoer
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hardware_interface/version.h"
#include "rclcpp/rclcpp.hpp"
#include "sawyer_ros2_control/sawyer_hardware.hpp"

namespace
{

hardware_interface::HardwareInfo make_info(const std::vector<std::string> & joints)
{
  hardware_interface::HardwareInfo info;
  info.name = "SawyerSystem";
  info.type = "system";
  for (const auto & name : joints) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    joint.type = "joint";
    for (const auto & iface :
         {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT})
    {
      hardware_interface::InterfaceInfo ci;
      ci.name = iface;
      joint.command_interfaces.push_back(ci);
      joint.state_interfaces.push_back(ci);
    }
    info.joints.push_back(joint);
  }
  return info;
}

hardware_interface::CallbackReturn init_hw(
  sawyer_ros2_control::SawyerSystemHardware & hw, const hardware_interface::HardwareInfo & info)
{
#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = info;
  return hw.on_init(params);
#else
  return hw.on_init(info);
#endif
}

}  // namespace

TEST(SawyerHardwareTest, InitializesRightArmAndSwitchesModes)
{
  sawyer_ros2_control::SawyerSystemHardware hw;
  const auto info = make_info({"right_j0", "right_j1", "right_j2", "right_j3", "right_j4", "right_j5", "right_j6"});
  EXPECT_EQ(init_hw(hw, info), hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    hw.prepare_command_mode_switch({"right_j0/position", "right_j1/position"}, {}),
    hardware_interface::return_type::OK);
  EXPECT_EQ(
    hw.prepare_command_mode_switch({"right_j0/position", "right_j1/velocity"}, {}),
    hardware_interface::return_type::ERROR);
  EXPECT_EQ(hw.prepare_command_mode_switch({"unknown_j0/position"}, {}), hardware_interface::return_type::ERROR);
}

TEST(SawyerHardwareTest, RejectsNonRightArmJoint)
{
  sawyer_ros2_control::SawyerSystemHardware hw;
  EXPECT_EQ(init_hw(hw, make_info({"left_s0"})), hardware_interface::CallbackReturn::ERROR);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int res = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return res;
}
