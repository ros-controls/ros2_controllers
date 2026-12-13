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

#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "test_steering_controllers_library.hpp"

class SteeringControllersLibraryTest
: public SteeringControllersLibraryFixture<TestableSteeringControllersLibrary>
{
};

// checking if all interfaces, command, state and reference are exported as expected
TEST_F(SteeringControllersLibraryTest, check_exported_interfaces)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_EQ(cmd_if_conf.names.size(), joint_command_values_.size());
  EXPECT_EQ(
    cmd_if_conf.names[CMD_TRACTION_RIGHT_WHEEL],
    traction_joints_names_[0] + "/" + traction_interface_name_);
  EXPECT_EQ(
    cmd_if_conf.names[CMD_TRACTION_LEFT_WHEEL],
    traction_joints_names_[1] + "/" + traction_interface_name_);
  EXPECT_EQ(
    cmd_if_conf.names[CMD_STEER_RIGHT_WHEEL],
    steering_joints_names_[0] + "/" + steering_interface_name_);
  EXPECT_EQ(
    cmd_if_conf.names[CMD_STEER_LEFT_WHEEL],
    steering_joints_names_[1] + "/" + steering_interface_name_);
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_EQ(state_if_conf.names.size(), joint_state_values_.size());
  EXPECT_EQ(
    state_if_conf.names[STATE_TRACTION_RIGHT_WHEEL],
    controller_->traction_joints_state_names_[0] + "/" + traction_interface_name_);
  EXPECT_EQ(
    state_if_conf.names[STATE_TRACTION_LEFT_WHEEL],
    controller_->traction_joints_state_names_[1] + "/" + traction_interface_name_);
  EXPECT_EQ(
    state_if_conf.names[STATE_STEER_RIGHT_WHEEL],
    controller_->steering_joints_state_names_[0] + "/" + steering_interface_name_);
  EXPECT_EQ(
    state_if_conf.names[STATE_STEER_LEFT_WHEEL],
    controller_->steering_joints_state_names_[1] + "/" + steering_interface_name_);
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  // check ref itfs
  auto reference_interfaces = controller_->export_reference_interfaces();
  ASSERT_EQ(reference_interfaces.size(), reference_interface_names_.size());
  for (size_t i = 0; i < reference_interface_names_.size(); ++i)
  {
    const std::string ref_itf_prefix_name =
      std::string(controller_->get_node()->get_name()) + "/" + reference_interface_names_[i];
    EXPECT_EQ(reference_interfaces[i]->get_prefix_name(), ref_itf_prefix_name);
    EXPECT_EQ(
      reference_interfaces[i]->get_name(),
      ref_itf_prefix_name + "/" + hardware_interface::HW_IF_VELOCITY);
    EXPECT_EQ(reference_interfaces[i]->get_interface_name(), hardware_interface::HW_IF_VELOCITY);
  }
}
// Tests controller update_reference_from_subscribers and
// for position_feedback behavior
// when too old msg is sent i.e age_of_last_command > ref_timeout case
TEST_F(SteeringControllersLibraryTest, test_position_feedback_ref_timeout)
{
  SetUpController();
  controller_->params_.position_feedback = true;

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }

  // set command statically
  const double TEST_LINEAR_VELOCITY_X = 1.5;
  const double TEST_LINEAR_VELOCITY_Y = 0.0;
  const double TEST_ANGULAR_VELOCITY_Z = 0.3;

  ControllerReferenceMsg msg;

  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_Y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  // age_of_last_command < ref_timeout_
  auto age_of_last_command =
    controller_->get_node()->now() - controller_->input_ref_.get().header.stamp;
  ASSERT_TRUE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(controller_->input_ref_.get().twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  ASSERT_FALSE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  ASSERT_FALSE(std::isnan(controller_->input_ref_.get().twist.angular.z));

  // are the command_itfs updated?
  EXPECT_NEAR(controller_->command_interfaces_[0].get_optional().value(), 3.333333, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[1].get_optional().value(), 3.333333, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[2].get_optional().value(), 0.575875, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[3].get_optional().value(), 0.575875, 1e-6);

  // adjusting to achieve age_of_last_command > ref_timeout
  msg.header.stamp = controller_->get_node()->now() - controller_->ref_timeout_ -
                     rclcpp::Duration::from_seconds(0.1);
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_Y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  age_of_last_command = controller_->get_node()->now() - controller_->input_ref_.get().header.stamp;

  // adjusting to achieve age_of_last_command > ref_timeout
  msg.header.stamp = controller_->get_node()->now() - controller_->ref_timeout_ -
                     rclcpp::Duration::from_seconds(0.1);
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_Y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  EXPECT_GT(controller_->command_interfaces_[0].get_optional().value(), 0.0);
  EXPECT_GT(controller_->command_interfaces_[1].get_optional().value(), 0.0);

  // age_of_last_command > ref_timeout_
  ASSERT_FALSE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(controller_->input_ref_.get().twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  ASSERT_TRUE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  ASSERT_TRUE(std::isnan(controller_->input_ref_.get().twist.angular.z));

  // Wheel velocities should reset to 0
  EXPECT_EQ(controller_->command_interfaces_[0].get_optional().value(), 0);
  EXPECT_EQ(controller_->command_interfaces_[1].get_optional().value(), 0);

  // Steer angles should not reset
  EXPECT_NEAR(controller_->command_interfaces_[2].get_optional().value(), 0.575875, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[3].get_optional().value(), 0.575875, 1e-6);
}

// Tests controller update_reference_from_subscribers and
// for position_feedback=false behavior
// when too old msg is sent i.e age_of_last_command > ref_timeout case
TEST_F(SteeringControllersLibraryTest, test_velocity_feedback_ref_timeout)
{
  SetUpController();
  controller_->params_.position_feedback = false;

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }

  // set command statically
  const double TEST_LINEAR_VELOCITY_X = 1.5;
  const double TEST_LINEAR_VELOCITY_Y = 0.0;
  const double TEST_ANGULAR_VELOCITY_Z = 0.3;

  ControllerReferenceMsg msg;

  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_Y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  auto age_of_last_command =
    controller_->get_node()->now() - controller_->input_ref_.get().header.stamp;

  // age_of_last_command < ref_timeout_
  ASSERT_TRUE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(controller_->input_ref_.get().twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  ASSERT_FALSE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  ASSERT_FALSE(std::isnan(controller_->input_ref_.get().twist.angular.z));

  // are the command_itfs updated?
  EXPECT_NEAR(controller_->command_interfaces_[0].get_optional().value(), 3.333333, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[1].get_optional().value(), 3.333333, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[2].get_optional().value(), 0.575875, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[3].get_optional().value(), 0.575875, 1e-6);

  // adjusting to achieve age_of_last_command > ref_timeout
  msg.header.stamp = controller_->get_node()->now() - controller_->ref_timeout_ -
                     rclcpp::Duration::from_seconds(0.1);
  msg.twist.linear.x = TEST_LINEAR_VELOCITY_X;
  msg.twist.linear.y = TEST_LINEAR_VELOCITY_Y;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = TEST_ANGULAR_VELOCITY_Z;
  controller_->input_ref_.set(msg);

  age_of_last_command = controller_->get_node()->now() - controller_->input_ref_.get().header.stamp;

  EXPECT_GT(controller_->command_interfaces_[0].get_optional().value(), 0.0);
  EXPECT_GT(controller_->command_interfaces_[1].get_optional().value(), 0.0);

  // age_of_last_command > ref_timeout_
  ASSERT_FALSE(age_of_last_command <= controller_->ref_timeout_);
  ASSERT_EQ(controller_->input_ref_.get().twist.linear.x, TEST_LINEAR_VELOCITY_X);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  ASSERT_TRUE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  ASSERT_TRUE(std::isnan(controller_->input_ref_.get().twist.angular.z));

  // Wheel velocities should reset to 0
  EXPECT_EQ(controller_->command_interfaces_[0].get_optional().value(), 0);
  EXPECT_EQ(controller_->command_interfaces_[1].get_optional().value(), 0);

  // Steer angles should not reset
  EXPECT_NEAR(controller_->command_interfaces_[2].get_optional().value(), 0.575875, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[3].get_optional().value(), 0.575875, 1e-6);
}

TEST_F(SteeringControllersLibraryTest, deactivate_halts_traction_and_keeps_steering_commands)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // Hold the lock longer than the default number of set_value() tries takes,
  // halting must not give up and leave the wheel moving.
  std::unique_lock<std::shared_mutex> lock(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_mutex());
  std::thread deactivate_thread([this]() { EXPECT_TRUE(deactivate_succeeds(controller_)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  lock.unlock();
  deactivate_thread.join();

  // traction joints are halted
  EXPECT_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);
  // steering joints keep their last command, 0.0 would turn the wheels and NaN is unsafe
  EXPECT_EQ(
    command_itfs_[CMD_STEER_RIGHT_WHEEL]->get_optional().value(),
    joint_command_values_[CMD_STEER_RIGHT_WHEEL]);
  EXPECT_EQ(
    command_itfs_[CMD_STEER_LEFT_WHEEL]->get_optional().value(),
    joint_command_values_[CMD_STEER_LEFT_WHEEL]);
}

TEST_F(SteeringControllersLibraryTest, no_reference_halt_in_update_does_not_block)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // Without a valid reference, update() halts the traction joints. It runs in the realtime loop and
  // retries in the next cycle anyway, so a locked interface must not block it.
  std::unique_lock<std::shared_mutex> lock(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_mutex());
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

  EXPECT_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);

  // the next cycle halts the joint whose interface was locked
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
}

TEST_F(
  SteeringControllersLibraryTest, normal_update_set_value_failure_still_updates_other_interfaces)
{
  SetUpController();
  controller_->params_.position_feedback = false;

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.5));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.3));

  {
    std::unique_lock<std::shared_mutex> failing_interface_lock(command_itfs_[2]->get_mutex());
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

  // Traction commands are still updated.
  EXPECT_NEAR(controller_->command_interfaces_[0].get_optional().value(), 3.333333, 1e-6);
  EXPECT_NEAR(controller_->command_interfaces_[1].get_optional().value(), 3.333333, 1e-6);

  // One steering interface remains unchanged due to injected write failure,
  // while the other steering interface is still updated in the same cycle.
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[2].get_optional().value(), 2.2);
  EXPECT_NEAR(controller_->command_interfaces_[3].get_optional().value(), 0.575875, 1e-6);
}

TEST_F(SteeringControllersLibraryTest, test_open_loop_update_ignore_nan_vals)
{
  // Setup Options
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("open_loop", true);
  node_options.append_parameter_override(
    "traction_joints_names", std::vector<std::string>{"wheel_left", "wheel_right"});
  node_options.append_parameter_override(
    "steering_joints_names", std::vector<std::string>{"steer_left", "steer_right"});
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));

  auto command_msg = ControllerReferenceMsg();
  command_msg.header.stamp = controller_->get_node()->now();
  command_msg.twist.linear.x = 1.5;
  command_msg.twist.angular.z = 0.0;

  controller_->input_ref_.set(command_msg);

  controller_->update_reference_from_subscribers(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));
  controller_->update_and_write_commands(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));

  ASSERT_GT(controller_->command_interfaces_[0].get_optional().value(), 0.1);

  auto nan_msg = ControllerReferenceMsg();
  nan_msg.header.stamp = controller_->get_node()->now();
  nan_msg.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  nan_msg.twist.angular.z = std::numeric_limits<double>::quiet_NaN();

  controller_->input_ref_.set(nan_msg);

  controller_->update_reference_from_subscribers(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));
  controller_->update_and_write_commands(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));

  // The wheel speed should have been reset to 0.0
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, test_open_loop_update_timeout)
{
  // 1. SETUP WITH OPTIONS
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("open_loop", true);
  node_options.append_parameter_override("reference_timeout", 1.0);

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);  // We are testing standalone mode
  ASSERT_TRUE(activate_succeeds(controller_));

  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = 5.0;
  msg.twist.angular.z = 0.0;
  controller_->input_ref_.set(msg);

  // 1st update: consume new ref and update internal state
  auto now = controller_->get_node()->now();
  controller_->update(now, rclcpp::Duration::from_seconds(0.1));

  // exact internal state check
  EXPECT_DOUBLE_EQ(controller_->last_linear_velocity_, 5.0);

  // 2nd update: lets published odom/twist catch up if there is one-cycle lag
  now = now + rclcpp::Duration::from_seconds(0.1);
  controller_->update(now, rclcpp::Duration::from_seconds(0.1));

  // nonzero-before-timeout check
  EXPECT_GT(controller_->odom_state_msg_.twist.twist.linear.x, 0.0);

  // jump beyond timeout
  rclcpp::Time future_time = now + rclcpp::Duration::from_seconds(2.0);
  controller_->update(future_time, rclcpp::Duration::from_seconds(0.1));

  // stale ref should zero out open-loop internal velocity
  EXPECT_DOUBLE_EQ(controller_->last_linear_velocity_, 0.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
