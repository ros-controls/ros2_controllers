// Copyright 2026 Mezael Docoy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include "swerve_drive_controller/swerve_drive_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace swerve_drive_controller
{

controller_interface::CallbackReturn SwerveDriveController::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Failed to initialize controller parameters: %s",
      exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveDriveController::command_interface_configuration() const
{
  std::vector<std::string> interface_names;
  interface_names.reserve(
    params_.drive_joint_names.size() + params_.steering_joint_names.size());

  for (const auto & joint_name : params_.drive_joint_names) {
    interface_names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  for (const auto & joint_name : params_.steering_joint_names) {
    interface_names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
  }

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    interface_names
  };
}

controller_interface::InterfaceConfiguration
SwerveDriveController::state_interface_configuration() const
{
  std::vector<std::string> interface_names;
  interface_names.reserve(
    params_.drive_joint_names.size() + params_.steering_joint_names.size());

  for (const auto & joint_name : params_.drive_joint_names) {
    interface_names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  for (const auto & joint_name : params_.steering_joint_names) {
    interface_names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
  }

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    interface_names
  };
}

controller_interface::CallbackReturn SwerveDriveController::on_configure(
  const rclcpp_lifecycle::State &)
{
  if (param_listener_->is_old(params_)) {
    params_ = param_listener_->get_params();
  }

  try {
    kinematics_ = std::make_unique<Kinematics>(
      params_.wheelbase, params_.wheel_track, params_.wheel_radius);

    odometry_ = std::make_unique<Odometry>(
      params_.wheelbase, params_.wheel_track, params_.wheel_radius);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Failed to configure swerve geometry: %s",
      exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  odometry_publisher_ =
    get_node()->create_publisher<nav_msgs::msg::Odometry>(
    "~/odom", rclcpp::SystemDefaultsQoS());

  realtime_odometry_publisher_ =
    std::make_shared<
    realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
    odometry_publisher_);

  auto & odometry_message = odometry_message_;
  odometry_message.header.frame_id = params_.odom_frame_id;
  odometry_message.child_frame_id = params_.base_frame_id;

  if (params_.enable_odom_tf) {
    tf_publisher_ =
      get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::SystemDefaultsQoS());

    realtime_tf_publisher_ =
      std::make_shared<
      realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
      tf_publisher_);

    auto & tf_message = tf_message_;
    tf_message.transforms.resize(1);
    tf_message.transforms[0].header.frame_id = params_.odom_frame_id;
    tf_message.transforms[0].child_frame_id = params_.base_frame_id;
  }

  constexpr size_t covariance_dimensions = 6;

  for (size_t index = 0; index < covariance_dimensions; ++index) {
    const size_t diagonal_index =
      covariance_dimensions * index + index;

    odometry_message.pose.covariance[diagonal_index] =
      params_.pose_covariance_diagonal[index];

    odometry_message.twist.covariance[diagonal_index] =
      params_.twist_covariance_diagonal[index];
  }

  publish_period_ =
    rclcpp::Duration::from_seconds(1.0 / params_.publish_rate);

  previous_publish_timestamp_ =
    rclcpp::Time(0, 0, RCL_CLOCK_UNINITIALIZED);

  velocity_command_subscriber_ =
    get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
    "~/cmd_vel",
    rclcpp::SystemDefaultsQoS(),
    std::bind(
      &SwerveDriveController::velocity_command_callback,
      this,
      std::placeholders::_1));

  received_velocity_message_.set(
    std::optional<geometry_msgs::msg::TwistStamped>{});
  command_message_.reset();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_activate(
  const rclcpp_lifecycle::State &)
{
  subscriber_is_active_ = false;
  module_handles_.clear();
  module_handles_.reserve(params_.drive_joint_names.size());

  for (size_t index = 0; index < params_.drive_joint_names.size(); ++index) {
    if (
      configure_module(
        params_.drive_joint_names[index],
        params_.steering_joint_names[index]) ==
      controller_interface::CallbackReturn::ERROR)
    {
      module_handles_.clear();
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  received_velocity_message_.set(
    std::optional<geometry_msgs::msg::TwistStamped>{});
  command_message_.reset();

  odometry_->reset();
  previous_publish_timestamp_ =
    rclcpp::Time(0, 0, RCL_CLOCK_UNINITIALIZED);

  for (auto & module : module_handles_) {
    const auto steering_position = module.steering_state.get().get_optional();

    if (!steering_position.has_value()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Unable to read steering state during activation.");
      return controller_interface::CallbackReturn::ERROR;
    }

    const bool drive_written = module.drive_command.get().set_value(0.0);
    const bool steering_written = module.steering_command.get().set_value(*steering_position);

    if (!drive_written || !steering_written) {
      RCLCPP_ERROR(get_node()->get_logger(), "Unable to initialize module commands.");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  subscriber_is_active_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  subscriber_is_active_ = false;

  received_velocity_message_.set(
    std::optional<geometry_msgs::msg::TwistStamped>{});
  command_message_.reset();

  halt();
  module_handles_.clear();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type SwerveDriveController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!std::isfinite(period.seconds()) || period.seconds() < 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "Invalid controller update period.");
    halt();
    return controller_interface::return_type::ERROR;
  }

  std::array<SwerveModuleState, Odometry::MODULE_COUNT> module_states;
  std::array<double, Kinematics::MODULE_COUNT> steering_positions;

  for (size_t index = 0; index < module_handles_.size(); ++index) {
    const auto drive_velocity =
      module_handles_[index].drive_state.get().get_optional();

    const auto steering_position =
      module_handles_[index].steering_state.get().get_optional();

    if (!drive_velocity.has_value() || !steering_position.has_value()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Unable to read module state.");
      halt();
      return controller_interface::return_type::ERROR;
    }

    if (!std::isfinite(*drive_velocity) || !std::isfinite(*steering_position)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Unable to calculate odometry from invalid module state.");
      halt();
      return controller_interface::return_type::ERROR;
    }

    module_states[index] = {
      *drive_velocity,
      *steering_position
    };

    steering_positions[index] = *steering_position;
  }

  odometry_->update(module_states, period.seconds());

  const double half_yaw = odometry_->heading() * 0.5;
  const double orientation_z = std::sin(half_yaw);
  const double orientation_w = std::cos(half_yaw);

  bool should_publish = false;

  try {
    if (
      previous_publish_timestamp_.get_clock_type() ==
      RCL_CLOCK_UNINITIALIZED ||
      previous_publish_timestamp_ + publish_period_ <= time)
    {
      previous_publish_timestamp_ = time;
      should_publish = true;
    }
  } catch (const std::runtime_error &) {
    previous_publish_timestamp_ = time;
    should_publish = true;
  }

  if (should_publish) {
    if (realtime_odometry_publisher_) {
      auto & odometry_message = odometry_message_;

      odometry_message.header.stamp = time;
      odometry_message.pose.pose.position.x = odometry_->x();
      odometry_message.pose.pose.position.y = odometry_->y();
      odometry_message.pose.pose.orientation.x = 0.0;
      odometry_message.pose.pose.orientation.y = 0.0;
      odometry_message.pose.pose.orientation.z = orientation_z;
      odometry_message.pose.pose.orientation.w = orientation_w;

      odometry_message.twist.twist.linear.x = odometry_->linear_x();
      odometry_message.twist.twist.linear.y = odometry_->linear_y();
      odometry_message.twist.twist.angular.z = odometry_->angular_z();

      realtime_odometry_publisher_->try_publish(odometry_message_);
    }

    if (
      realtime_tf_publisher_)
    {
      auto & transform =
        tf_message_.transforms[0];

      transform.header.stamp = time;
      transform.transform.translation.x = odometry_->x();
      transform.transform.translation.y = odometry_->y();
      transform.transform.translation.z = 0.0;
      transform.transform.rotation.x = 0.0;
      transform.transform.rotation.y = 0.0;
      transform.transform.rotation.z = orientation_z;
      transform.transform.rotation.w = orientation_w;

      realtime_tf_publisher_->try_publish(tf_message_);
    }
  }

  const auto received_command = received_velocity_message_.try_get();
  if (received_command.has_value()) {
    command_message_ = *received_command;
  }
  const auto command = command_message_;

  if (!command) {
    halt();
    return controller_interface::return_type::OK;
  }

  const double command_age =
    (time - rclcpp::Time(command->header.stamp)).seconds();
  if (command_age < 0.0) {
    halt();
    return controller_interface::return_type::OK;
  }


  if (params_.cmd_vel_timeout > 0.0 && command_age > params_.cmd_vel_timeout) {
    halt();
    return controller_interface::return_type::OK;
  }

  const auto module_commands = kinematics_->calculate(
    command->twist.linear.x,
    command->twist.linear.y,
    command->twist.angular.z,
    steering_positions);

  bool commands_written = true;

  for (size_t index = 0; index < module_handles_.size(); ++index) {
    const bool drive_written = module_handles_[index].drive_command.get().set_value(
      module_commands[index].drive_velocity);
    const bool steering_written = module_handles_[index].steering_command.get().set_value(
      module_commands[index].steering_position);
    commands_written &= drive_written && steering_written;
  }

  if (!commands_written) {
    RCLCPP_ERROR(get_node()->get_logger(), "Unable to write module commands.");
    halt();
    return controller_interface::return_type::ERROR;
  }

  return controller_interface::return_type::OK;
}

std::shared_ptr<
  realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
SwerveDriveController::get_realtime_odometry_publisher() const
{
  return realtime_odometry_publisher_;
}

std::shared_ptr<
  realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>
SwerveDriveController::get_realtime_tf_publisher() const
{
  return realtime_tf_publisher_;
}

void SwerveDriveController::velocity_command_callback(
  const geometry_msgs::msg::TwistStamped::SharedPtr message)
{
  if (!subscriber_is_active_) {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Velocity command received while the controller is inactive.");
    return;
  }

  if (
    !std::isfinite(message->twist.linear.x) ||
    !std::isfinite(message->twist.linear.y) ||
    !std::isfinite(message->twist.angular.z))
  {
    RCLCPP_WARN(get_node()->get_logger(), "Ignoring nonfinite velocity command.");
    return;
  }

  if (
    message->header.stamp.sec == 0 &&
    message->header.stamp.nanosec == 0)
  {
    message->header.stamp = get_node()->get_clock()->now();
  }

  received_velocity_message_.set(
    std::optional<geometry_msgs::msg::TwistStamped>{*message});
}

controller_interface::CallbackReturn SwerveDriveController::configure_module(
  const std::string & drive_joint_name,
  const std::string & steering_joint_name)
{
  const auto drive_state = std::find_if(
    state_interfaces_.cbegin(), state_interfaces_.cend(),
    [&drive_joint_name](const auto & interface) {
      return interface.get_prefix_name() == drive_joint_name &&
             interface.get_interface_name() == hardware_interface::HW_IF_VELOCITY;
    });

  const auto steering_state = std::find_if(
    state_interfaces_.cbegin(), state_interfaces_.cend(),
    [&steering_joint_name](const auto & interface) {
      return interface.get_prefix_name() == steering_joint_name &&
             interface.get_interface_name() == hardware_interface::HW_IF_POSITION;
    });

  const auto drive_command = std::find_if(
    command_interfaces_.begin(), command_interfaces_.end(),
    [&drive_joint_name](const auto & interface) {
      return interface.get_prefix_name() == drive_joint_name &&
             interface.get_interface_name() == hardware_interface::HW_IF_VELOCITY;
    });

  const auto steering_command = std::find_if(
    command_interfaces_.begin(), command_interfaces_.end(),
    [&steering_joint_name](const auto & interface) {
      return interface.get_prefix_name() == steering_joint_name &&
             interface.get_interface_name() == hardware_interface::HW_IF_POSITION;
    });

  if (
    drive_state == state_interfaces_.cend() ||
    steering_state == state_interfaces_.cend() ||
    drive_command == command_interfaces_.end() ||
    steering_command == command_interfaces_.end())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Unable to obtain required interfaces for drive joint '%s' and steering joint '%s'.",
      drive_joint_name.c_str(), steering_joint_name.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  module_handles_.push_back(
    SwerveModuleHandle{
      std::cref(*drive_state),
      std::cref(*steering_state),
      std::ref(*drive_command),
      std::ref(*steering_command)});

  return controller_interface::CallbackReturn::SUCCESS;
}

void SwerveDriveController::halt()
{
  for (auto & module : module_handles_) {
    if (!module.drive_command.get().set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Unable to stop drive joint.");
    }

    const auto steering_position = module.steering_state.get().get_optional();

    if (steering_position.has_value() &&
      !module.steering_command.get().set_value(*steering_position))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Unable to hold steering position.");
    }
  }
}

}  // namespace swerve_drive_controller

PLUGINLIB_EXPORT_CLASS(
  swerve_drive_controller::SwerveDriveController,
  controller_interface::ControllerInterface)
