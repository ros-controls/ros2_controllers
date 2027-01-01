// Copyright (c) 2023, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

#define _USE_MATH_DEFINES

#include "test_mecanum_drive_controller.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <shared_mutex>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

using mecanum_drive_controller::NR_CMD_ITFS;
using mecanum_drive_controller::NR_REF_ITFS;
using mecanum_drive_controller::NR_STATE_ITFS;

class MecanumDriveControllerTest
: public MecanumDriveControllerFixture<TestableMecanumDriveController>
{
};

TEST_F(MecanumDriveControllerTest, when_controller_is_configured_expect_all_parameters_set)
{
  SetUpController();

  ASSERT_EQ(controller_->params_.reference_timeout, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.wheels_radius, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis, 0.0);

  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.x, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.y, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.theta, 0.0);

  ASSERT_TRUE(controller_->params_.front_left_wheel_command_joint_name.empty());
  ASSERT_TRUE(controller_->params_.front_right_wheel_command_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_right_wheel_command_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_left_wheel_command_joint_name.empty());
  ASSERT_TRUE(controller_->params_.front_left_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.front_right_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_right_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_left_wheel_state_joint_name.empty());

  ASSERT_TRUE(configure_succeeds(controller_));

  ASSERT_EQ(controller_->params_.reference_timeout, 0.9);
  ASSERT_EQ(controller_->params_.kinematics.wheels_radius, 0.5);
  ASSERT_EQ(controller_->params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis, 1.0);

  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.x, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.y, 0.0);
  ASSERT_EQ(controller_->params_.kinematics.base_frame_offset.theta, 0.0);

  ASSERT_EQ(
    controller_->params_.pose_covariance_diagonal,
    std::vector<double>({0.0, 6.0, 12.0, 18.0, 24.0, 30.0}));
  ASSERT_EQ(
    controller_->params_.twist_covariance_diagonal,
    std::vector<double>({0.0, 7.0, 14.0, 21.0, 28.0, 35.0}));

  ASSERT_EQ(
    controller_->params_.front_left_wheel_command_joint_name, TEST_FRONT_LEFT_CMD_JOINT_NAME);
  ASSERT_EQ(
    controller_->params_.front_right_wheel_command_joint_name, TEST_FRONT_RIGHT_CMD_JOINT_NAME);
  ASSERT_EQ(
    controller_->params_.rear_right_wheel_command_joint_name, TEST_REAR_RIGHT_CMD_JOINT_NAME);
  ASSERT_EQ(controller_->params_.rear_left_wheel_command_joint_name, TEST_REAR_LEFT_CMD_JOINT_NAME);
  ASSERT_THAT(controller_->command_joint_names_, testing::ElementsAreArray(command_joint_names_));

  // When state joint names are empty they are the same as the command joint names
  ASSERT_TRUE(controller_->params_.front_left_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.front_right_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_right_wheel_state_joint_name.empty());
  ASSERT_TRUE(controller_->params_.rear_left_wheel_state_joint_name.empty());
  ASSERT_THAT(controller_->state_joint_names_, testing::ElementsAreArray(command_joint_names_));
}

TEST_F(MecanumDriveControllerTest, when_controller_configured_expect_properly_exported_interfaces)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  // check command itfs configuration
  auto command_intefaces = controller_->command_interface_configuration();
  ASSERT_EQ(command_intefaces.names.size(), joint_command_values_.size());
  for (size_t i = 0; i < command_intefaces.names.size(); ++i)
  {
    EXPECT_EQ(command_intefaces.names[i], command_joint_names_[i] + "/" + interface_name_);
  }

  // check state itfs configuration
  auto state_intefaces = controller_->state_interface_configuration();
  ASSERT_EQ(state_intefaces.names.size(), joint_state_values_.size());
  for (size_t i = 0; i < state_intefaces.names.size(); ++i)
  {
    EXPECT_EQ(state_intefaces.names[i], command_joint_names_[i] + "/" + interface_name_);
  }

  // check ref itfs configuration,

  auto reference_interfaces = controller_->export_reference_interfaces();
  ASSERT_EQ(reference_interfaces.size(), NR_REF_ITFS);

  for (size_t i = 0; i < reference_interface_names.size(); ++i)
  {
    const std::string ref_itf_prefix_name =
      std::string(controller_->get_node()->get_name()) + "/" + reference_interface_names[i];
    EXPECT_EQ(reference_interfaces[i]->get_prefix_name(), ref_itf_prefix_name);
    EXPECT_EQ(
      reference_interfaces[i]->get_name(),
      ref_itf_prefix_name + "/" + hardware_interface::HW_IF_VELOCITY);
    EXPECT_EQ(reference_interfaces[i]->get_interface_name(), hardware_interface::HW_IF_VELOCITY);
  }
}

TEST_F(MecanumDriveControllerTest, configure_cleanup_configure_same_interfaces)
{
  SetUpController();

  const auto get_names = [](const auto & interfaces)
  {
    std::vector<std::string> names;
    for (const auto & itf : interfaces)
    {
      names.push_back(itf->get_name());
    }
    return names;
  };

  ASSERT_TRUE(configure_succeeds(controller_));
  const auto cmd_if_names = controller_->command_interface_configuration().names;
  const auto state_if_names = controller_->state_interface_configuration().names;
  const auto ref_if_names = get_names(controller_->export_reference_interfaces());
  ASSERT_FALSE(cmd_if_names.empty());
  ASSERT_FALSE(state_if_names.empty());
  ASSERT_FALSE(ref_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(controller_->state_interface_configuration().names, state_if_names);
  EXPECT_EQ(get_names(controller_->export_reference_interfaces()), ref_if_names);
}

TEST_F(MecanumDriveControllerTest, configure_succeeds_tf_prefix_false_covariance_test)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix_enable", rclcpp::ParameterValue(false));
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_mecanum_drive_controller", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;
  /* tf_frame_prefix_enable is false so no modifications to the frame id's */
  ASSERT_EQ(test_odom_frame_id, odom_id);
  ASSERT_EQ(test_base_frame_id, base_link_id);

  std::array<double, 36> pose_covariance = {
    {0.0, 0.0, 0.0, 0.0,  0.0, 0.0, 0.0, 6.0, 0.0, 0.0, 0.0,  0.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 18.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 24.0, 0.0, 0.0, 0.0, 0.0,  0.0, 0.0, 30.0}};

  std::array<double, 36> twist_covariance = {
    {0.0, 0.0, 0.0, 0.0,  0.0, 0.0, 0.0, 7.0, 0.0, 0.0, 0.0,  0.0, 0.0, 0.0, 14.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 21.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 28.0, 0.0, 0.0, 0.0, 0.0,  0.0, 0.0, 35.0}};

  ASSERT_EQ(odometry_message.pose.covariance, pose_covariance);
  ASSERT_EQ(odometry_message.twist.covariance, twist_covariance);
}

TEST_F(MecanumDriveControllerTest, configure_succeeds_tf_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix_enable", rclcpp::ParameterValue(true));
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_mecanum_drive_controller", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(MecanumDriveControllerTest, configure_succeeds_tf_blank_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix_enable", rclcpp::ParameterValue(true));
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_mecanum_drive_controller", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is blank so nothing added to the frame id's
  ASSERT_EQ(test_odom_frame_id, odom_id);
  ASSERT_EQ(test_base_frame_id, base_link_id);
}

TEST_F(MecanumDriveControllerTest, configure_succeeds_tf_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";

  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix_enable", rclcpp::ParameterValue(true));
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_mecanum_drive_controller", node_options, test_namespace);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's instead of the namespace
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(MecanumDriveControllerTest, configure_succeeds_tf_tilde_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "~";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix_enable", rclcpp::ParameterValue(true));
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_mecanum_drive_controller", node_options, test_namespace);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;
  std::string ns_prefix = test_namespace.erase(0, 1) + "/";

  // frame_prefix has tilde (~) character so node namespace should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, ns_prefix + odom_id);
  ASSERT_EQ(test_base_frame_id, ns_prefix + base_link_id);
}

TEST_F(MecanumDriveControllerTest, when_controller_is_activated_expect_reference_reset)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // check that the message is reset
  auto msg = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(msg.twist.linear.x));
  ASSERT_TRUE(std::isnan(msg.twist.angular.z));
}

TEST_F(MecanumDriveControllerTest, when_controller_active_and_update_called_expect_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(MecanumDriveControllerTest, when_active_controller_is_deactivated_expect_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(MecanumDriveControllerTest, when_deactivated_expect_halt_retries_until_interface_is_free)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // Hold the lock longer than the default number of set_value() tries takes,
  // halting must not give up and leave the wheel moving.
  auto & cmd_itf = command_itfs_[controller_->get_front_right_wheel_index()];
  std::unique_lock<std::shared_mutex> lock(cmd_itf->get_mutex());
  std::thread deactivate_thread([this]() { EXPECT_TRUE(deactivate_succeeds(controller_)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  lock.unlock();
  deactivate_thread.join();

  EXPECT_EQ(cmd_itf->get_optional().value(), 0.0);
}

TEST_F(
  MecanumDriveControllerTest,
  when_controller_is_reactivated_expect_cmd_itfs_not_set_and_update_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[NR_CMD_ITFS - 4].get_optional().value(), 101.101);
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[NR_CMD_ITFS - 4].get_optional().value(), 0.0);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[NR_CMD_ITFS - 4].get_optional().value(), 0.0);

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

// when update is called expect the previously set reference before calling update,
// inside the controller state message
TEST_F(MecanumDriveControllerTest, when_update_is_called_expect_status_message)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.5));

  ControllerStateMsg msg;
  subscribe_to_controller_status_execute_update_and_get_messages(msg);

  EXPECT_EQ(msg.reference_velocity.linear.x, 1.5);
}

// reference_interfaces and command_interfaces values depend on the reference_msg,
// the below test shows two cases when reference_msg is not received and when it is received.
TEST_F(
  MecanumDriveControllerTest,
  when_reference_msg_received_expect_updated_commands_and_status_message)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  // no reference_msg sent
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  ControllerStateMsg msg;
  subscribe_to_controller_status_execute_update_and_get_messages(msg);
  joint_command_values_[controller_->get_rear_left_wheel_index()] = command_lin_x;

  EXPECT_TRUE(std::isnan(msg.reference_velocity.linear.x));

  // reference_callback() is implicitly called when publish_commands() is called
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(controller_->get_node()->now());
  controller_->wait_for_commands(executor);

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // REAR LEFT vel =
  // 1.0 / params_.kinematics.wheels_radius *
  // (velocity_in_center_frame_linear_x_ + velocity_in_center_frame_linear_y_ -
  // params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis *
  // velocity_in_center_frame_angular_z_);
  //  command_interfaces_[REAR_LEFT] = 1.0 / 0.5 * (1.5 - 0.0 - 1 * 0.0)
  EXPECT_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    3.0);

  subscribe_to_controller_status_execute_update_and_get_messages(msg);

  ASSERT_EQ(msg.reference_velocity.linear.x, 1.5);
  ASSERT_EQ(msg.back_left_wheel_velocity, 0.1);
  ASSERT_EQ(msg.back_right_wheel_velocity, 0.1);
}

TEST_F(MecanumDriveControllerTest, when_no_reference_expect_halt_in_update_does_not_block)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // Without a valid reference, update() halts the wheels. It runs in the realtime loop and retries
  // in the next cycle anyway, so a locked interface must not block it.
  auto & locked_itf = command_itfs_[controller_->get_front_right_wheel_index()];
  std::unique_lock<std::shared_mutex> lock(locked_itf->get_mutex());
  auto update_result = std::async(
    std::launch::async,
    [this]()
    {
      return controller_->update(
        controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));
    });
  const bool returned =
    update_result.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
  lock.unlock();
  EXPECT_TRUE(returned) << "update() blocked on a locked command interface";
  ASSERT_EQ(update_result.get(), controller_interface::return_type::OK);

  EXPECT_EQ(command_itfs_[controller_->get_front_left_wheel_index()]->get_optional().value(), 0.0);
  EXPECT_EQ(command_itfs_[controller_->get_rear_right_wheel_index()]->get_optional().value(), 0.0);
  EXPECT_EQ(command_itfs_[controller_->get_rear_left_wheel_index()]->get_optional().value(), 0.0);

  // the next cycle halts the wheel whose interface was locked
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(locked_itf->get_optional().value(), 0.0);
}

TEST_F(
  MecanumDriveControllerTest,
  when_one_command_interface_write_fails_expect_other_interfaces_still_updated)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  publish_commands(controller_->get_node()->now());
  controller_->wait_for_commands(executor);

  // Lock one interface so set_value() on that interface returns false.
  {
    std::unique_lock<std::shared_mutex> failing_interface_lock(
      command_itfs_[controller_->get_front_right_wheel_index()]->get_mutex());

    // update() runs on another thread: try-locking a mutex the calling thread owns is undefined
    auto update_result = std::async(
      std::launch::async,
      [this]()
      {
        return controller_->update(
          controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));
      });
    ASSERT_EQ(update_result.get(), controller_interface::return_type::OK);
  }

  EXPECT_EQ(command_itfs_[controller_->get_front_left_wheel_index()]->get_optional().value(), 3.0);
  EXPECT_EQ(command_itfs_[controller_->get_rear_right_wheel_index()]->get_optional().value(), 3.0);
  EXPECT_EQ(command_itfs_[controller_->get_rear_left_wheel_index()]->get_optional().value(), 3.0);

  // This interface stayed unchanged because its write attempt failed.
  EXPECT_EQ(
    command_itfs_[controller_->get_front_right_wheel_index()]->get_optional().value(), 101.101);
}

// when too old msg is sent expect reference msg reset
TEST_F(MecanumDriveControllerTest, when_reference_msg_is_too_old_expect_unset_reference)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto reference = controller_->input_ref_.get();
  auto old_timestamp = reference.header.stamp;
  EXPECT_TRUE(std::isnan(reference.twist.linear.x));
  EXPECT_TRUE(std::isnan(reference.twist.linear.y));
  EXPECT_TRUE(std::isnan(reference.twist.angular.z));

  // reference_callback() is implicitly called when publish_commands() is called
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(
    controller_->get_node()->now() - controller_->ref_timeout_ -
    rclcpp::Duration::from_seconds(0.1));
  controller_->wait_for_commands(executor);
  ASSERT_EQ(old_timestamp, reference.header.stamp);
  EXPECT_TRUE(std::isnan(reference.twist.linear.x));
  EXPECT_TRUE(std::isnan(reference.twist.linear.y));
  EXPECT_TRUE(std::isnan(reference.twist.angular.z));
}

// when time stamp is zero expect that time stamp is set to current time stamp
TEST_F(
  MecanumDriveControllerTest,
  when_reference_msg_has_timestamp_zero_expect_reference_set_and_timestamp_set_to_current_time)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto reference = controller_->input_ref_.get();
  auto old_timestamp = reference.header.stamp;
  EXPECT_TRUE(std::isnan(reference.twist.linear.x));
  EXPECT_TRUE(std::isnan(reference.twist.linear.y));
  EXPECT_TRUE(std::isnan(reference.twist.angular.z));

  // reference_callback() is implicitly called when publish_commands() is called
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(rclcpp::Time(0));

  controller_->wait_for_commands(executor);
  reference = controller_->input_ref_.get();

  const rclcpp::Time new_timestamp(reference.header.stamp);
  EXPECT_GE(new_timestamp, rclcpp::Time(old_timestamp));
  EXPECT_LE(new_timestamp, controller_->get_node()->now());
  EXPECT_FALSE(std::isnan(reference.twist.linear.x));
  EXPECT_FALSE(std::isnan(reference.twist.angular.z));
  EXPECT_EQ(reference.twist.linear.x, 1.5);
  EXPECT_EQ(reference.twist.linear.y, 0.0);
  EXPECT_EQ(reference.twist.angular.z, 0.0);
  EXPECT_NE(reference.header.stamp.sec, 0.0);
}

// when the reference_msg has valid timestamp then the timeout check in reference_callback()
// shall pass and reference_msg is not reset
TEST_F(MecanumDriveControllerTest, when_message_has_valid_timestamp_expect_reference_set)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto reference = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(reference.twist.linear.x));
  EXPECT_TRUE(std::isnan(reference.twist.angular.z));

  // reference_callback() is implicitly called when publish_commands() is called
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(controller_->get_node()->now());

  controller_->wait_for_commands(executor);
  reference = controller_->input_ref_.get();
  EXPECT_FALSE(std::isnan(reference.twist.linear.x));
  EXPECT_FALSE(std::isnan(reference.twist.angular.z));
  EXPECT_EQ(reference.twist.linear.x, 1.5);
  EXPECT_EQ(reference.twist.linear.y, 0.0);
  EXPECT_EQ(reference.twist.angular.z, 0.0);
}

// Regression test for https://github.com/ros-controls/ros2_controllers/issues/2810
// The timeout must count from the arrival of a reference that is stamped in the future.
TEST_F(MecanumDriveControllerTest, when_reference_msg_is_in_future_expect_timeout_after_arrival)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());
  ASSERT_GT(controller_->ref_timeout_, rclcpp::Duration::from_seconds(0.0));

  const rclcpp::Duration future_offset = rclcpp::Duration::from_seconds(5.0);
  const rclcpp::Time before_arrival = controller_->get_node()->now();
  publish_commands(before_arrival + future_offset);
  controller_->wait_for_commands(executor);
  const rclcpp::Time after_arrival = controller_->get_node()->now();

  ASSERT_EQ(
    controller_->update(before_arrival, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (const auto & command_itf : command_itfs_)
  {
    EXPECT_DOUBLE_EQ(command_itf->get_optional().value(), 3.0)
      << "A reference stamped in the future should still be accepted";
  }

  ASSERT_EQ(
    controller_->update(
      after_arrival + controller_->ref_timeout_ + rclcpp::Duration::from_seconds(0.01),
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (const auto & command_itf : command_itfs_)
  {
    EXPECT_EQ(command_itf->get_optional().value(), 0.0)
      << "Wheels should halt once ref_timeout has elapsed since the reference arrived";
  }
}

// when not in chainable mode and ref_msg_timedout expect
// command_interfaces are set to 0.0 and when ref_msg is not timedout expect
// command_interfaces are set to valid command values
TEST_F(
  MecanumDriveControllerTest,
  when_ref_msg_old_expect_cmnd_itfs_set_to_zero_otherwise_to_valid_cmnds)
{
  // 1. age>ref_timeout 2. age<ref_timeout
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  // set command statically
  joint_command_values_[controller_->get_rear_left_wheel_index()] = command_lin_x;

  ControllerReferenceMsg msg, msg_2;

  msg.header.stamp = controller_->get_node()->now() - controller_->ref_timeout_ -
                     rclcpp::Duration::from_seconds(0.1);
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  auto reference = controller_->input_ref_.get();
  const auto age_of_last_command = controller_->get_node()->now() - reference.header.stamp;

  // age_of_last_command > ref_timeout_
  ASSERT_FALSE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(reference.twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_TRUE(
    std::isnan(
      controller_->ordered_exported_reference_interfaces_[0]->get_optional<double>().value_or(
        std::numeric_limits<double>::quiet_NaN())));

  EXPECT_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  for (size_t i = 0; i < controller_->command_interfaces_.size(); ++i)
  {
    EXPECT_EQ(controller_->command_interfaces_[i].get_optional().value(), 0.0);
  }

  msg_2.header.stamp = controller_->get_node()->now() - rclcpp::Duration::from_seconds(0.01);
  msg_2.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg_2.twist.linear.y = TEST_LINEAR_VELOCITY_y;
  msg_2.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg_2.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg_2.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg_2.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg_2);

  reference = controller_->input_ref_.get();
  const auto age_of_last_command_2 = controller_->get_node()->now() - reference.header.stamp;

  // age_of_last_command_2 < ref_timeout_
  ASSERT_TRUE(age_of_last_command_2 <= controller_->ref_timeout_);
  ASSERT_EQ(reference.twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NE(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    command_lin_x);
  // BACK Left vel =
  // 1.0 / params_.kinematics.wheels_radius *
  // (velocity_in_center_frame_linear_x_ + velocity_in_center_frame_linear_y_ -
  // params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis *
  // velocity_in_center_frame_angular_z_);
  //  command_interfaces_[controller_->get_rear_left_wheel_index()] = 1.0 / 0.5 * (1.5 - 0.0 - 1 *
  //  0.0)
  EXPECT_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    3.0);
  ASSERT_EQ(reference.twist.linear.x, TEST_LINEAR_VELOCITY_X);
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  for (size_t i = 0; i < controller_->command_interfaces_.size(); ++i)
  {
    EXPECT_EQ(controller_->command_interfaces_[i].get_optional().value(), 3.0);
  }
}

// when in chained mode the reference_interfaces of chained controller and command_interfaces
// of preceding controller point to same memory location, hence reference_interfaces are not
// exclusively set by the update method of chained controller
TEST_F(
  MecanumDriveControllerTest,
  when_controller_in_chainable_mode_expect_receiving_commands_from_reference_interfaces_directly)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  // set command statically
  joint_command_values_[controller_->get_rear_left_wheel_index()] = command_lin_x;
  // imitating preceding controllers command_interfaces setting reference_interfaces of chained
  // controller.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(3.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));

  // reference_callback() is implicitly called when publish_commands() is called
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(controller_->get_node()->now());

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NE(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    command_lin_x);

  // REAR LEFT vel =
  // 1.0 / params_.kinematics.wheels_radius *
  // (velocity_in_center_frame_linear_x_ + velocity_in_center_frame_linear_y_ -
  // params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis *
  // velocity_in_center_frame_angular_z_);

  //  command_interfaces_[REAR_LEFT] = 1.0 / 0.5 * (3.0 - 0.0 - 1 * 0.0)
  EXPECT_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    6.0);
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  for (size_t i = 0; i < controller_->command_interfaces_.size(); ++i)
  {
    EXPECT_EQ(controller_->command_interfaces_[i].get_optional().value(), 6.0);
  }
}

// Regression test: in chained mode, after IK writes non-zero wheel commands,
// the next update tick sees NaN references (the previous tick resets them) and
// must zero every wheel. A short-circuiting chain of set_value() calls would
// leave stale non-zero commands on wheels past the first failed set.
TEST_F(MecanumDriveControllerTest, when_reference_is_nan_in_chained_mode_expect_all_wheels_zeroed)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Tick 1: preceding controller writes non-zero references; IK produces
  // non-zero wheel commands on every wheel.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.5));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.25));

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (size_t i = 0; i < controller_->command_interfaces_.size(); ++i)
  {
    EXPECT_NE(controller_->command_interfaces_[i].get_optional().value(), 0.0)
      << "wheel " << i << " should be non-zero after IK";
  }

  // update_and_write_commands() resets reference_interfaces_ to NaN at the
  // end of every tick.
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  // Tick 2: preceding controller does not write new references, so IK is
  // skipped and every wheel must be commanded to zero.
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_front_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_front_right_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_rear_right_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);
}

// Regression test: when the reference goes NaN (safety branch) after IK
// has produced non-zero commands, the rate-limiter history must be reset.
// Otherwise, the next tick with a zero reference sees a non-zero "previous"
// command in `previous_two_commands_` and slews down from it, producing a
// spurious wheel burst on re-enable (observed as a brief motion when the
// operator taps the deadman with the stick centered).
TEST_F(
  MecanumDriveControllerTest, when_reference_goes_nan_then_zero_expect_no_wheel_burst_on_reenable)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  const auto dt = rclcpp::Duration::from_seconds(0.01);
  const auto t0 = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // Phase 1: drive at a non-zero reference for enough ticks that the limited
  // linear.x command reaches a level (~0.5 m/s) that the deceleration bound
  // (4.0 m/s^2 * 0.01 s = 0.04 m/s per tick) cannot zero in a single tick.
  for (int i = 0; i < 30; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(controller_->update(t0, dt), controller_interface::return_type::OK);
  }
  const double built_up =
    controller_->command_interfaces_[controller_->get_front_left_wheel_index()]
      .get_optional()
      .value();
  ASSERT_GT(built_up, 0.1) << "test setup: need built-up velocity that a single "
                              "deceleration step cannot bring to zero";

  // Phase 2: preceding controller stops writing references (refs are NaN).
  // Safety branch must zero every wheel AND reset the limiter history.
  ASSERT_EQ(controller_->update(t0, dt), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_front_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);

  // Phase 3: reference resumes at exactly zero (operator re-taps the deadman
  // with the stick centered). Without the limiter-history reset in phase 2,
  // `limiter->limit()` would see last = <built_up> and slew toward 0 under
  // the deceleration bound, producing a non-zero wheel command this tick.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
  ASSERT_EQ(controller_->update(t0, dt), controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_front_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_front_right_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_rear_right_wheel_index()]
      .get_optional()
      .value(),
    0.0);
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    0.0);
}

// when ref_timeout = 0 expect reference_msg is accepted only once and command_interfaces
// are calculated to valid values and reference_interfaces are unset
TEST_F(
  MecanumDriveControllerTest,
  when_reference_timeout_is_zero_expect_reference_msg_being_used_only_once)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // set command statically
  joint_command_values_[controller_->get_rear_left_wheel_index()] = command_lin_x;

  controller_->ref_timeout_ = rclcpp::Duration::from_seconds(0.0);
  ControllerReferenceMsg msg;

  msg.header.stamp = controller_->get_node()->now() - rclcpp::Duration::from_seconds(0.0);
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);
  auto reference = controller_->input_ref_.get();

  const auto age_of_last_command = controller_->get_node()->now() - reference.header.stamp;

  ASSERT_FALSE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(reference.twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_FALSE(
    std::isnan(controller_->command_interfaces_[1].get_optional().value_or(
      std::numeric_limits<double>::quiet_NaN())));
  EXPECT_NE(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    command_lin_x);
  // REAR LEFT vel =
  // 1.0 / params_.kinematics.wheels_radius *
  // (velocity_in_center_frame_linear_x_ + velocity_in_center_frame_linear_y_ -
  // params_.kinematics.sum_of_robot_center_projection_on_X_Y_axis *
  // velocity_in_center_frame_angular_z_);
  //  command_interfaces_[REAR_LEFT] = 1.0 / 0.5 * (1.5 - 0.0 - 1 * 0.0)
  EXPECT_EQ(
    controller_->command_interfaces_[controller_->get_rear_left_wheel_index()]
      .get_optional()
      .value(),
    3.0);
  reference = controller_->input_ref_.get();
  ASSERT_TRUE(std::isnan(reference.twist.linear.x));
}

TEST_F(
  MecanumDriveControllerTest,
  when_ref_timeout_zero_for_reference_callback_expect_reference_msg_being_used_only_once)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto reference = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(reference.twist.linear.x));
  EXPECT_TRUE(std::isnan(reference.twist.linear.y));
  EXPECT_TRUE(std::isnan(reference.twist.angular.z));
  controller_->ref_timeout_ = rclcpp::Duration::from_seconds(0.0);

  // reference_callback() is called implicitly when publish_commands() is called.
  // reference_msg is published with provided time stamp when publish_commands( time_stamp)
  // is called
  publish_commands(controller_->get_node()->now());

  controller_->wait_for_commands(executor);
  reference = controller_->input_ref_.get();

  EXPECT_FALSE(std::isnan(reference.twist.linear.x));
  EXPECT_FALSE(std::isnan(reference.twist.linear.y));
  EXPECT_FALSE(std::isnan(reference.twist.angular.z));
  EXPECT_EQ(reference.twist.linear.x, 1.5);
  EXPECT_EQ(reference.twist.linear.y, 0.0);
  EXPECT_EQ(reference.twist.angular.z, 0.0);
}

TEST_F(MecanumDriveControllerTest, SideToSideAndRotationOdometryTest)
{
  // Initialize controller
  SetUpController("test_mecanum_drive_controller_with_rotation");

  // Configure
  ASSERT_TRUE(configure_succeeds(controller_));

  // Check on the base frame offset is set by the params
  EXPECT_EQ(controller_->odometry_.getBaseFrameOffset()[0], 1.0);
  EXPECT_EQ(controller_->odometry_.getBaseFrameOffset()[1], 2.0);
  EXPECT_EQ(controller_->odometry_.getBaseFrameOffset()[2], 3.0);

  // Activate in chained mode
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->is_in_chained_mode(), true);

  // Setup reference interfaces for side to side motion
  auto side_to_side_motion = [this](double linear_y)
  {
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));  // linear x
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[1]->set_value(linear_y));  // linear y
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));  // angular z
  };

  // Setup reference interfaces for rotation
  auto rotation_motion = [this](double rotation_velocity)
  {
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));  // linear x
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));  // linear y
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(
      rotation_velocity));  // angular z
  };

  const double update_rate = 50.0;  // 50 Hz
  const double dt = 1.0 / update_rate;
  const double test_duration = 1.0;  // 1 second test
  auto current_time = controller_->get_node()->now();

  auto count = 0;
  for (double t = 0; t < test_duration; t += dt)
  {
    switch (count % 4)
    {
      case 0:
        side_to_side_motion(2.0);
        break;
      case 1:
        rotation_motion(-0.5);
        break;
      case 2:
        side_to_side_motion(-2.0);
        break;
      case 3:
        rotation_motion(0.5);
    }

    // Call update method
    ASSERT_EQ(
      controller_->update(current_time, rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);

    current_time += rclcpp::Duration::from_seconds(dt);
    count++;

    // Update the state of the wheels for subsequent loop
    size_t fl_index = controller_->get_front_left_wheel_index();
    size_t fr_index = controller_->get_front_right_wheel_index();
    size_t rl_index = controller_->get_rear_left_wheel_index();
    size_t rr_index = controller_->get_rear_right_wheel_index();
    joint_state_values_[fl_index] =
      controller_->command_interfaces_[fl_index].get_optional().value();
    ASSERT_TRUE(state_itfs_[fl_index]->set_value(joint_state_values_[fl_index]));
    joint_state_values_[fr_index] =
      controller_->command_interfaces_[fr_index].get_optional().value();
    ASSERT_TRUE(state_itfs_[fr_index]->set_value(joint_state_values_[fr_index]));
    joint_state_values_[rl_index] =
      controller_->command_interfaces_[rl_index].get_optional().value();
    ASSERT_TRUE(state_itfs_[rl_index]->set_value(joint_state_values_[rl_index]));
    joint_state_values_[rr_index] =
      controller_->command_interfaces_[rr_index].get_optional().value();
    ASSERT_TRUE(state_itfs_[rr_index]->set_value(joint_state_values_[rr_index]));
  }

  RCLCPP_INFO(
    controller_->get_node()->get_logger(), "odometry: %f, %f, %f", controller_->odometry_.getX(),
    controller_->odometry_.getY(), controller_->odometry_.getRz());

  // Verify odometry remains bounded
  EXPECT_LT(std::abs(controller_->odometry_.getX()), 1.0);
  EXPECT_LT(std::abs(controller_->odometry_.getY()), 1.0);
  EXPECT_LT(std::abs(controller_->odometry_.getRz()), M_PI);
}

TEST_F(MecanumDriveControllerTest, odometry_set_service)
{
  // 0. Initialize and activate
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->get_node()->trigger_transition(
    rclcpp_lifecycle::Transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE));

  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  controller_->get_node()->trigger_transition(
    rclcpp_lifecycle::Transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE));
  ASSERT_EQ(
    controller_->get_node()->get_current_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  const double dt = 0.02;  // 50Hz
  rclcpp::Time test_time = controller_->get_node()->now();
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(dt);

  auto move_robot = [&](double vx, double vy, double wz)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(vx));  // linear x
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(vy));  // linear y
    ASSERT_TRUE(
      controller_->ordered_exported_reference_interfaces_[2]->set_value(wz));  // angular z

    ASSERT_EQ(controller_->update(test_time, period), controller_interface::return_type::OK);
    test_time += period;

    // Update wheel positions based on commands to simulate feedback
    size_t fl = controller_->get_front_left_wheel_index();
    size_t fr = controller_->get_front_right_wheel_index();
    size_t rl = controller_->get_rear_left_wheel_index();
    size_t rr = controller_->get_rear_right_wheel_index();

    joint_state_values_[fl] = controller_->command_interfaces_[fl].get_optional().value();
    ASSERT_TRUE(state_itfs_[fl]->set_value(joint_state_values_[fl]));
    joint_state_values_[fr] = controller_->command_interfaces_[fr].get_optional().value();
    ASSERT_TRUE(state_itfs_[fr]->set_value(joint_state_values_[fr]));
    joint_state_values_[rl] = controller_->command_interfaces_[rl].get_optional().value();
    ASSERT_TRUE(state_itfs_[rl]->set_value(joint_state_values_[rl]));
    joint_state_values_[rr] = controller_->command_interfaces_[rr].get_optional().value();
    ASSERT_TRUE(state_itfs_[rr]->set_value(joint_state_values_[rr]));
  };

  // 1. Move the robot forward
  for (int i = 0; i < 10; ++i) move_robot(1.0, 0.0, 0.0);
  ASSERT_GT(controller_->odometry_.getX(), 0.0);

  // 2. Call Set Odometry Service
  auto set_request = std::make_shared<control_msgs::srv::SetOdometry::Request>();
  auto set_response = std::make_shared<control_msgs::srv::SetOdometry::Response>();
  set_request->x = 5.0;
  set_request->y = -2.0;
  set_request->yaw = 1.57079632679;

  controller_->set_odometry(nullptr, set_request, set_response);
  EXPECT_TRUE(set_response->success);

  controller_->update(test_time, period);

  EXPECT_NEAR(controller_->odometry_.getX(), 5.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getY(), -2.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getRz(), 1.57079632679, 1e-5);

  // 3. Move forward again to verify
  double start_y = controller_->odometry_.getY();
  for (int i = 0; i < 10; ++i) move_robot(1.0, 0.0, 0.0);  // we are facing +Y now
  EXPECT_GT(controller_->odometry_.getY(), start_y);
}

// Test that when no velocity limits are configured (all NaN defaults),
// commands pass through immediately without rate limiting.
TEST_F(MecanumDriveControllerTest, test_no_speed_limiter_when_not_configured)
{
  // Use the default config which has no velocity limits set
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Fill the queue with zero velocity
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }

  // Send a large step command - without limits it should be applied immediately
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(10.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(5.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(3.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.001)),
    controller_interface::return_type::OK);

  // With base_frame_offset = {0,0,0}:
  // wheel_fl = 1/r * (vx - vy - k*wz) = 1/0.5 * (10.0 - 5.0 - 1.0*3.0) = 4.0
  // wheel_fr = 1/r * (vx + vy + k*wz) = 1/0.5 * (10.0 + 5.0 + 1.0*3.0) = 36.0
  // wheel_rr = 1/r * (vx - vy + k*wz) = 1/0.5 * (10.0 - 5.0 + 1.0*3.0) = 16.0
  // wheel_rl = 1/r * (vx + vy - k*wz) = 1/0.5 * (10.0 + 5.0 - 1.0*3.0) = 24.0
  const size_t fl = controller_->get_front_left_wheel_index();
  const size_t fr = controller_->get_front_right_wheel_index();
  const size_t rr = controller_->get_rear_right_wheel_index();
  const size_t rl = controller_->get_rear_left_wheel_index();

  EXPECT_NEAR(4.0, controller_->command_interfaces_[fl].get_optional().value(), 1e-3);
  EXPECT_NEAR(36.0, controller_->command_interfaces_[fr].get_optional().value(), 1e-3);
  EXPECT_NEAR(16.0, controller_->command_interfaces_[rr].get_optional().value(), 1e-3);
  EXPECT_NEAR(24.0, controller_->command_interfaces_[rl].get_optional().value(), 1e-3);
}

// Test that velocity limits are applied to linear x commands.
// With base_frame_offset = {0,0,0}, wheels_radius = 0.5, and
// sum_of_robot_center_projection_on_X_Y_axis = 1.0:
// For pure linear x velocity v, all 4 wheel velocities = v / wheels_radius = 2*v
TEST_F(MecanumDriveControllerTest, test_speed_limiter_linear_x)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Fill the speed limiter queue with zero velocity
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(0.0, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
  }

  const double dt = 0.001;
  const double wheels_radius = 0.5;

  // Phase 1: Forward acceleration (0 -> 1.0 m/s), max_acceleration = 2.0 m/s²
  {
    const double linear = 1.0;
    const double max_acceleration = 2.0;
    const double time_acc = linear / max_acceleration;  // 0.5s

    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_GT(linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value())
        << "at t: " << i * dt
        << "s, but this wheel velocity should only be achieved at t: " << time_acc;
    }

    // After acceleration time, should reach target
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);

    // Fill queue at steady state
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(
        linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    }
  }

  // Phase 2: Forward deceleration (1.0 -> 0.0 m/s), max_deceleration = -4.0 m/s²
  {
    const double linear = 0.0;
    const double max_deceleration = -4.0;
    const double time_acc = -1.0 / max_deceleration;  // 0.25s

    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_LT(linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value())
        << "at t: " << i * dt
        << "s, but this wheel velocity should only be achieved at t: " << time_acc;
    }

    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);

    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(
        linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    }
  }

  // Phase 3: Reverse acceleration (0 -> -1.0 m/s), max_acceleration_reverse = -8.0 m/s²
  {
    const double linear = -1.0;
    const double max_acceleration_reverse = -8.0;
    const double time_acc = -1.0 / max_acceleration_reverse;  // 0.125s

    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_LT(linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value())
        << "at t: " << i * dt
        << "s, but this wheel velocity should only be achieved at t: " << time_acc;
    }

    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);

    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(
        linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    }
  }

  // Phase 4: Reverse deceleration (-1.0 -> 0.0 m/s), max_deceleration_reverse = 10.0 m/s²
  {
    const double linear = 0.0;
    const double max_deceleration_reverse = 10.0;
    const double time_acc = 1.0 / max_deceleration_reverse;  // 0.1s

    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_GT(linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value())
        << "at t: " << i * dt
        << "s, but this wheel velocity should only be achieved at t: " << time_acc;
    }

    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);

    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(
        linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    }
  }
}

// Test that velocity limits are applied to linear y commands.
// For pure linear y velocity v with zero base_frame_offset:
// wheel_fl = -v/r, wheel_fr = v/r, wheel_rr = -v/r, wheel_rl = v/r
TEST_F(MecanumDriveControllerTest, test_speed_limiter_linear_y)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Fill the speed limiter queue with zero velocity
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }

  const double dt = 0.001;
  const double wheels_radius = 0.5;
  const double linear_y = 1.0;
  const double max_acceleration = 2.0;
  const double time_acc = linear_y / max_acceleration;  // 0.5s

  // Accelerate in linear y from 0 to 1.0 m/s
  // wheel_fr = linear_y / wheels_radius (positive)
  const size_t fr = controller_->get_front_right_wheel_index();
  for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(linear_y));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_GT(linear_y / wheels_radius, controller_->command_interfaces_[fr].get_optional().value())
      << "at t: " << i * dt
      << "s, but this wheel velocity should only be achieved at t: " << time_acc;
  }

  // After acceleration time, should reach target
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(linear_y));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);
  EXPECT_NEAR(
    linear_y / wheels_radius, controller_->command_interfaces_[fr].get_optional().value(), 1e-3);
}

// Test that velocity limits are applied to angular z commands.
// For pure angular z velocity w with zero base_frame_offset:
// wheel_fr = k*w/r (positive), wheel_fl = -k*w/r (negative)
// where k = sum_of_robot_center_projection_on_X_Y_axis = 1.0
TEST_F(MecanumDriveControllerTest, test_speed_limiter_angular_z)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Fill the speed limiter queue with zero velocity
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }

  const double dt = 0.001;
  const double wheels_radius = 0.5;
  const double k = 1.0;  // sum_of_robot_center_projection_on_X_Y_axis
  const double angular_z = 1.0;
  const double max_acceleration = 2.0;
  const double time_acc = angular_z / max_acceleration;  // 0.5s

  // Accelerate in angular z from 0 to 1.0 rad/s
  // wheel_fr = k * angular_z / wheels_radius (positive)
  const size_t fr = controller_->get_front_right_wheel_index();
  for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(angular_z));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_GT(
      k * angular_z / wheels_radius, controller_->command_interfaces_[fr].get_optional().value())
      << "at t: " << i * dt
      << "s, but this wheel velocity should only be achieved at t: " << time_acc;
  }

  // After acceleration time, should reach target
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(angular_z));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);
  EXPECT_NEAR(
    k * angular_z / wheels_radius, controller_->command_interfaces_[fr].get_optional().value(),
    1e-3);
}

// Test that reset_buffers() clears the jerk-limiter history, the reference interfaces,
// and the latest received reference back to NaN/zero.
TEST_F(MecanumDriveControllerTest, test_reset_buffers_clears_limiter_state)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));

  // Dirty all buffers that reset_buffers() is responsible for clearing.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(2.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(3.0));

  std::queue<std::array<double, 3>> dirty;
  dirty.push({{4.0, 5.0, 6.0}});
  dirty.push({{7.0, 8.0, 9.0}});
  std::swap(controller_->previous_two_commands_, dirty);

  ControllerReferenceMsg dirty_ref;
  dirty_ref.header.stamp = controller_->get_node()->now();
  dirty_ref.twist.linear.x = 1.0;
  dirty_ref.twist.linear.y = 2.0;
  dirty_ref.twist.angular.z = 3.0;
  controller_->input_ref_.set(dirty_ref);

  controller_->reset_buffers();

  for (const auto & itf : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(itf->get_optional<double>().value()));
  }
  ASSERT_EQ(controller_->previous_two_commands_.size(), 2u);
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));

  auto reset_ref = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(reset_ref.twist.linear.x));
  EXPECT_TRUE(std::isnan(reset_ref.twist.linear.y));
  EXPECT_TRUE(std::isnan(reset_ref.twist.angular.z));
}

// Test that lifecycle transitions reset the limiter history so that re-activating
// the controller re-limits commands from zero.
TEST_F(MecanumDriveControllerTest, test_lifecycle_transitions_reset_limiter_buffers)
{
  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.001;
  const double wheels_radius = 0.5;
  const double linear = 1.0;
  const double max_acceleration = 2.0;  // m/s^2 (from test_mecanum_drive_controller_params.yaml)
  const double time_acc = linear / max_acceleration;

  // Ramp up linear x to the steady-state target so the limiter buffer holds
  // non-zero history.
  for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) + 5; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
  }
  EXPECT_NEAR(
    linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
  EXPECT_NEAR(linear, controller_->previous_two_commands_.back()[0], 1e-3);

  // Deactivate then re-activate: limiter history must be reset to zero.
  ASSERT_TRUE(deactivate_succeeds(controller_));
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));

  ASSERT_TRUE(activate_succeeds(controller_));
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 3>{{0.0, 0.0, 0.0}}));

  // After reactivation, requesting the same target should once again be limited
  // by max_acceleration starting from zero, not pass through immediately.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);
  EXPECT_LT(controller_->command_interfaces_[0].get_optional().value(), linear / wheels_radius)
    << "Limiter history was not reset across lifecycle transitions; the wheel command "
       "should be ramping up from zero again.";
}

// This test verifies that parameters can be updated at runtime.
TEST_F(MecanumDriveControllerTest, test_speed_limiter_runtime_update)
{
  // If you set a linear velocity reference without acceleration limits,
  // then the wheel velocity command (rotations/s) will be:
  // ideal_wheel_velocity_command (rotations/s) = linear_velocity_command (m/s) / wheel_radius (m).
  // (The velocity command looks like a step function).
  // However, if there are acceleration limits, then the actual wheel velocity command
  // should always be less than the ideal velocity, and should only become
  // equal at time = linear_velocity_command (m/s) / acceleration_limit (m/s^2).
  const double max_acceleration_1 = 2.0;
  const double max_acceleration_2 = 5.0;
  const double max_deceleration = -4.0;

  SetUpController("test_mecanum_drive_controller_with_limits");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  const double dt = 0.001;
  const double wheels_radius = 0.5;

  auto wait_for_limiter = [&](double linear_ref, double expected_vel)
  {
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear_ref));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(expected_vel, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    }
  };

  // wait for the speed limiter to fill the queue
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
  wait_for_limiter(0.0, 0.0);

  // Phase 1: accelerate with max_acceleration = 2.0
  {
    const double linear = 1.0;
    const double time_acc = linear / max_acceleration_1;
    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(linear, linear / wheels_radius);
  }
  // Stop the robot
  {
    const double linear = 0.0;
    const double time_dec = 1.0 / std::abs(max_deceleration);
    for (int i = 0; i < static_cast<int>(std::floor(time_dec / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(linear, 0.0);
  }
  // Phase 2: update parameter at runtime to max_acceleration = 5.0
  {
    auto result = controller_->get_node()->set_parameter(
      rclcpp::Parameter("linear.x.max_acceleration", rclcpp::ParameterValue(max_acceleration_2)));
    ASSERT_TRUE(result.successful);
  }
  // Phase 3: accelerate with max_acceleration = 5.0
  {
    const double linear = 1.0;
    const double time_acc_1 = linear / max_acceleration_1;
    const double time_acc_2 = linear / max_acceleration_2;
    // With higher acceleration, should reach target faster
    ASSERT_LT(time_acc_2, time_acc_1);
    for (int i = 0; i < static_cast<int>(std::floor(time_acc_2 / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      linear / wheels_radius, controller_->command_interfaces_[0].get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(linear, linear / wheels_radius);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
