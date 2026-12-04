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


#ifndef SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_
#define SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "swerve_drive_controller/kinematics.hpp"
#include "swerve_drive_controller/odometry.hpp"
#include "swerve_drive_controller/swerve_drive_controller_parameters.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace swerve_drive_controller
{

class SwerveDriveController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  std::shared_ptr<
    realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
  get_realtime_odometry_publisher() const;

  std::shared_ptr<
    realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>
  get_realtime_tf_publisher() const;

private:
  nav_msgs::msg::Odometry odometry_message_;
  tf2_msgs::msg::TFMessage tf_message_;
  struct SwerveModuleHandle
  {
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> drive_state;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> steering_state;
    std::reference_wrapper<hardware_interface::LoanedCommandInterface> drive_command;
    std::reference_wrapper<hardware_interface::LoanedCommandInterface> steering_command;
  };

  controller_interface::CallbackReturn configure_module(
    const std::string & drive_joint_name,
    const std::string & steering_joint_name);

  void velocity_command_callback(
    const geometry_msgs::msg::TwistStamped::SharedPtr message);

  void halt();

  std::vector<SwerveModuleHandle> module_handles_;

  std::unique_ptr<Kinematics> kinematics_;
  std::unique_ptr<Odometry> odometry_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;

  std::shared_ptr<
    realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
  realtime_odometry_publisher_;

  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_publisher_;

  std::shared_ptr<
    realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>
  realtime_tf_publisher_;

  rclcpp::Duration publish_period_ =
    rclcpp::Duration::from_nanoseconds(0);

  rclcpp::Time previous_publish_timestamp_{
    0, 0, RCL_CLOCK_UNINITIALIZED};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
    velocity_command_subscriber_;

  realtime_tools::RealtimeThreadSafeBox<
    std::optional<geometry_msgs::msg::TwistStamped>> received_velocity_message_;
  std::optional<geometry_msgs::msg::TwistStamped> command_message_;

  bool subscriber_is_active_ = false;

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_
