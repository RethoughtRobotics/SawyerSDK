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

#include "sawyer_ros2_control/sawyer_hardware.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace sawyer_ros2_control
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
std::string param_or(
  const std::unordered_map<std::string, std::string> & params, const std::string & key, const std::string & fallback)
{
  const auto it = params.find(key);
  return it != params.end() ? it->second : fallback;
}

int32_t to_sawyer_mode(ControlMode mode)
{
  switch (mode) {
    case ControlMode::kVelocity:
      return intera_core_msgs::msg::JointCommand::VELOCITY_MODE;
    case ControlMode::kEffort:
      return intera_core_msgs::msg::JointCommand::TORQUE_MODE;
    case ControlMode::kPosition:
    default:
      return intera_core_msgs::msg::JointCommand::POSITION_MODE;
  }
}
}  // namespace

SawyerSystemHardware::~SawyerSystemHardware()
{
  stop_bridge();
}

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
CallbackReturn SawyerSystemHardware::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
#else
CallbackReturn SawyerSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
#endif

  joint_states_topic_ = param_or(info_.hardware_parameters, "joint_states_topic", "/robot/joint_states");
  command_topic_ = param_or(info_.hardware_parameters, "command_topic", "/robot/limb/right/joint_command");
  collision_topic_ =
    param_or(info_.hardware_parameters, "collision_topic", "/robot/limb/right/collision_avoidance_state");

  joint_names_.clear();
  joint_index_.clear();
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string & name = info_.joints[i].name;
    if (name.rfind("right_", 0) != 0) {
      RCLCPP_ERROR(
        rclcpp::get_logger("sawyer_ros2_control"), "Joint '%s' does not match Sawyer right_* prefix", name.c_str());
      return CallbackReturn::ERROR;
    }
    joint_names_.push_back(name);
    joint_index_[name] = i;
  }

  if (joint_names_.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("sawyer_ros2_control"), "No joints configured");
    return CallbackReturn::ERROR;
  }

  const std::size_t n = joint_names_.size();
  rx_pos_.assign(n, 0.0);
  rx_vel_.assign(n, 0.0);
  rx_eff_.assign(n, 0.0);
  pos_state_.assign(n, 0.0);
  vel_state_.assign(n, 0.0);
  eff_state_.assign(n, 0.0);
  pos_cmd_.assign(n, 0.0);
  vel_cmd_.assign(n, 0.0);
  eff_cmd_.assign(n, 0.0);
  rx_received_ = false;
  state_synced_ = false;
  return CallbackReturn::SUCCESS;
}

#if !HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
std::vector<hardware_interface::StateInterface> SawyerSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_state_[i]);
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_state_[i]);
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &eff_state_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> SawyerSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_cmd_[i]);
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_cmd_[i]);
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &eff_cmd_[i]);
  }
  return interfaces;
}
#endif

CallbackReturn SawyerSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  stop_bridge();

  rclcpp::NodeOptions opts;
  opts.use_global_arguments(false);
  bridge_node_ = std::make_shared<rclcpp::Node>("sawyer_hardware_bridge", opts);
  bridge_exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();

  const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  joint_state_sub_ = bridge_node_->create_subscription<sensor_msgs::msg::JointState>(
    joint_states_topic_, state_qos, std::bind(&SawyerSystemHardware::on_joint_states, this, std::placeholders::_1));
  cmd_pub_ = bridge_node_->create_publisher<intera_core_msgs::msg::JointCommand>(command_topic_, rclcpp::QoS(1));
  in_collision_ = false;
  collision_summary_.clear();
  collision_sub_ = bridge_node_->create_subscription<intera_core_msgs::msg::CollisionAvoidanceState>(
    collision_topic_, state_qos, std::bind(&SawyerSystemHardware::on_collision_state, this, std::placeholders::_1));

  bridge_exec_->add_node(bridge_node_);
  bridge_thread_ = std::thread([this]() { bridge_exec_->spin(); });
  return CallbackReturn::SUCCESS;
}

CallbackReturn SawyerSystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_bridge();
  return CallbackReturn::SUCCESS;
}

CallbackReturn SawyerSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  const std::size_t n = joint_names_.size();
  pos_state_handles_.assign(n, nullptr);
  vel_state_handles_.assign(n, nullptr);
  eff_state_handles_.assign(n, nullptr);
  pos_cmd_handles_.assign(n, nullptr);
  vel_cmd_handles_.assign(n, nullptr);
  eff_cmd_handles_.assign(n, nullptr);
  for (std::size_t i = 0; i < n; ++i) {
    const std::string & j = joint_names_[i];
    if (has_state(j + "/position")) {
      pos_state_handles_[i] = get_state_interface_handle(j + "/position");
    }
    if (has_state(j + "/velocity")) {
      vel_state_handles_[i] = get_state_interface_handle(j + "/velocity");
    }
    if (has_state(j + "/effort")) {
      eff_state_handles_[i] = get_state_interface_handle(j + "/effort");
    }
    if (has_command(j + "/position")) {
      pos_cmd_handles_[i] = get_command_interface_handle(j + "/position");
    }
    if (has_command(j + "/velocity")) {
      vel_cmd_handles_[i] = get_command_interface_handle(j + "/velocity");
    }
    if (has_command(j + "/effort")) {
      eff_cmd_handles_[i] = get_command_interface_handle(j + "/effort");
    }
  }
#endif

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_synced_ = rx_received_;
    if (rx_received_) {
      pos_state_ = rx_pos_;
      vel_state_ = rx_vel_;
      eff_state_ = rx_eff_;
      pos_cmd_ = pos_state_;
    }
  }
  std::fill(vel_cmd_.begin(), vel_cmd_.end(), 0.0);
  std::fill(eff_cmd_.begin(), eff_cmd_.end(), 0.0);
  active_mode_ = ControlMode::kPosition;

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_cmd_handles_[i]) {
      set_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
    if (vel_cmd_handles_[i]) {
      set_command(vel_cmd_handles_[i], 0.0, false);
    }
    if (eff_cmd_handles_[i]) {
      set_command(eff_cmd_handles_[i], 0.0, false);
    }
  }
#endif

  active_.store(true);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SawyerSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_.store(false);
  return CallbackReturn::SUCCESS;
}

bool SawyerSystemHardware::parse_interface(const std::string & full_name, std::string & joint, ControlMode & mode)
{
  const auto slash = full_name.rfind('/');
  if (slash == std::string::npos || slash == 0) {
    return false;
  }
  joint = full_name.substr(0, slash);
  const std::string iface = full_name.substr(slash + 1);
  if (iface == hardware_interface::HW_IF_POSITION) {
    mode = ControlMode::kPosition;
    return true;
  }
  if (iface == hardware_interface::HW_IF_VELOCITY) {
    mode = ControlMode::kVelocity;
    return true;
  }
  if (iface == hardware_interface::HW_IF_EFFORT) {
    mode = ControlMode::kEffort;
    return true;
  }
  return false;
}

return_type SawyerSystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces, const std::vector<std::string> &)
{
  bool seen = false;
  ControlMode target_mode = active_mode_;
  std::unordered_map<std::string, int> joint_mask;

  for (const auto & key : start_interfaces) {
    std::string joint;
    ControlMode mode;
    if (!parse_interface(key, joint, mode) || joint_index_.find(joint) == joint_index_.end()) {
      return return_type::ERROR;
    }
    joint_mask[joint] |= (1 << static_cast<int>(mode));
  }

  for (const auto & [joint, mask] : joint_mask) {
    (void)joint;
    ControlMode joint_mode = ControlMode::kPosition;
    if (mask & (1 << static_cast<int>(ControlMode::kPosition))) {
      joint_mode = ControlMode::kPosition;
    } else if (mask & (1 << static_cast<int>(ControlMode::kVelocity))) {
      joint_mode = ControlMode::kVelocity;
    } else {
      joint_mode = ControlMode::kEffort;
    }

    if (!seen) {
      target_mode = joint_mode;
      seen = true;
    } else if (target_mode != joint_mode) {
      return return_type::ERROR;
    }
  }

  pending_mode_ = seen ? target_mode : active_mode_;
  return return_type::OK;
}

return_type SawyerSystemHardware::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> &)
{
  active_mode_ = pending_mode_;
  return return_type::OK;
}

void SawyerSystemHardware::on_collision_state(
  const intera_core_msgs::msg::CollisionAvoidanceState::ConstSharedPtr & msg)
{
  const bool active_collision = msg->other_arm || !msg->collision_object.empty();
  if (!active_collision) {
    if (in_collision_ && active_.load()) {
      RCLCPP_INFO(bridge_node_->get_logger(), "Sawyer onboard collision avoidance cleared");
    }
    in_collision_ = false;
    collision_summary_.clear();
    return;
  }

  std::string summary;
  for (std::size_t i = 0; i < msg->collision_object.size(); ++i) {
    if (i > 0) {
      summary += ", ";
    }
    summary += msg->collision_object[i];
  }
  if (msg->other_arm) {
    summary += summary.empty() ? "other_arm" : ", other_arm";
  }

  if (active_.load() && (!in_collision_ || collision_summary_ != summary)) {
    RCLCPP_WARN(
      bridge_node_->get_logger(),
      "Sawyer onboard collision avoidance active (%s) - commands may be held back",
      summary.c_str());
  }
  in_collision_ = true;
  collision_summary_ = summary;
}

void SawyerSystemHardware::on_joint_states(const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  bool matched = false;
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    const auto it = joint_index_.find(msg->name[i]);
    if (it == joint_index_.end()) {
      continue;
    }
    const std::size_t idx = it->second;
    if (i < msg->position.size()) {
      rx_pos_[idx] = msg->position[i];
    }
    if (i < msg->velocity.size()) {
      rx_vel_[idx] = msg->velocity[i];
    }
    if (i < msg->effort.size()) {
      rx_eff_[idx] = msg->effort[i];
    }
    matched = true;
  }
  if (matched) {
    rx_received_ = true;
  }
}

return_type SawyerSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool newly_synced = false;
  {
    std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !rx_received_) {
      return return_type::OK;
    }
    pos_state_ = rx_pos_;
    vel_state_ = rx_vel_;
    eff_state_ = rx_eff_;
    if (!state_synced_) {
      pos_cmd_ = pos_state_;
      state_synced_ = true;
      newly_synced = true;
    }
  }

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_state_handles_[i]) {
      set_state(pos_state_handles_[i], pos_state_[i], false);
    }
    if (vel_state_handles_[i]) {
      set_state(vel_state_handles_[i], vel_state_[i], false);
    }
    if (eff_state_handles_[i]) {
      set_state(eff_state_handles_[i], eff_state_[i], false);
    }
    if (newly_synced && pos_cmd_handles_[i]) {
      set_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
  }
#else
  (void)newly_synced;
#endif
  return return_type::OK;
}

return_type SawyerSystemHardware::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!active_.load() || !state_synced_ || !cmd_pub_) {
    return return_type::OK;
  }

#if HARDWARE_INTERFACE_VERSION_GTE(5, 0, 0)
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (pos_cmd_handles_[i]) {
      get_command(pos_cmd_handles_[i], pos_cmd_[i], false);
    }
    if (vel_cmd_handles_[i]) {
      get_command(vel_cmd_handles_[i], vel_cmd_[i], false);
    }
    if (eff_cmd_handles_[i]) {
      get_command(eff_cmd_handles_[i], eff_cmd_[i], false);
    }
  }
#endif

  intera_core_msgs::msg::JointCommand cmd;
  cmd.header.stamp = time;
  cmd.mode = to_sawyer_mode(active_mode_);
  cmd.names = joint_names_;
  if (active_mode_ == ControlMode::kVelocity) {
    cmd.velocity = vel_cmd_;
  } else if (active_mode_ == ControlMode::kEffort) {
    cmd.effort = eff_cmd_;
  } else {
    cmd.position = pos_cmd_;
  }
  cmd_pub_->publish(cmd);
  return return_type::OK;
}

void SawyerSystemHardware::stop_bridge()
{
  active_.store(false);
  if (bridge_exec_) {
    bridge_exec_->cancel();
  }
  if (bridge_thread_.joinable()) {
    bridge_thread_.join();
  }
  joint_state_sub_.reset();
  cmd_pub_.reset();
  collision_sub_.reset();
  bridge_exec_.reset();
  bridge_node_.reset();
}

}  // namespace sawyer_ros2_control

PLUGINLIB_EXPORT_CLASS(sawyer_ros2_control::SawyerSystemHardware, hardware_interface::SystemInterface)
