// Copyright 2025 Aarav Gupta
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

#include "test_omni_wheel_drive_controller.hpp"
#include <gtest/gtest.h>

#include <future>
#include <mutex>
#include <shared_mutex>
#include <thread>

#include "controller_interface/controller_interface_base.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using lifecycle_msgs::msg::State;

class OmniWheelDriveControllerTest
: public OmniWheelDriveControllerFixture<TestableOmniWheelDriveController>
{
};

TEST_F(OmniWheelDriveControllerTest, init_fails_without_parameters)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = controller_name_;
  params.robot_description = urdf_;
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();

  const auto ret = controller_->init(params);
  ASSERT_EQ(ret, controller_interface::return_type::ERROR);
}

TEST_F(OmniWheelDriveControllerTest, configure_fails_with_less_than_three_wheels)
{
  ASSERT_EQ(
    InitController({"first_wheel_joint", "second_wheel_joint"}),
    controller_interface::return_type::OK);

  EXPECT_FALSE(configure_succeeds(controller_));
}

TEST_F(OmniWheelDriveControllerTest, when_controller_configured_expect_properly_exported_interfaces)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));

  // Check command interfaces configuration
  auto command_interfaces = controller_->command_interface_configuration();
  ASSERT_EQ(command_interfaces.names.size(), wheel_names_.size());
  for (size_t i = 0; i < command_interfaces.names.size(); ++i)
  {
    EXPECT_EQ(command_interfaces.names[i], wheel_names_[i] + "/" + HW_IF_VELOCITY);
  }
  EXPECT_EQ(
    command_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  // Check state interfaces configuration
  auto state_interfaces = controller_->state_interface_configuration();
  ASSERT_EQ(state_interfaces.names.size(), wheel_names_.size());
  for (size_t i = 0; i < state_interfaces.names.size(); ++i)
  {
    EXPECT_EQ(state_interfaces.names[i], wheel_names_[i] + "/" + HW_IF_POSITION);
  }
  EXPECT_EQ(state_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  // Check reference interfaces configuration
  auto reference_interfaces = controller_->export_reference_interfaces();
  ASSERT_EQ(reference_interfaces.size(), 3);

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

TEST_F(OmniWheelDriveControllerTest, configure_cleanup_configure_same_interfaces)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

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

TEST_F(OmniWheelDriveControllerTest, configure_succeeds_tf_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))}),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));

  nav_msgs::msg::Odometry odometry_message = controller_->odometry_message_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(OmniWheelDriveControllerTest, configure_succeeds_tf_blank_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "";

  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))}),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));

  nav_msgs::msg::Odometry odometry_message = controller_->odometry_message_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is blank so nothing added to the frame id's
  ASSERT_EQ(test_odom_frame_id, odom_id);
  ASSERT_EQ(test_base_frame_id, base_link_id);
}

TEST_F(OmniWheelDriveControllerTest, configure_succeeds_tf_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";

  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))},
      test_namespace),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));

  nav_msgs::msg::Odometry odometry_message = controller_->odometry_message_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's instead of the namespace
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(OmniWheelDriveControllerTest, configure_succeeds_tf_tilde_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "~";

  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))},
      test_namespace),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));

  nav_msgs::msg::Odometry odometry_message = controller_->odometry_message_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;
  std::string ns_prefix = test_namespace.erase(0, 1) + "/";

  // frame_prefix has tilde (~) character so node namespace should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, ns_prefix + odom_id);
  ASSERT_EQ(test_base_frame_id, ns_prefix + base_link_id);
}

TEST_F(OmniWheelDriveControllerTest, activate_fails_without_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));
  try
  {
    activate_succeeds(controller_);
    FAIL() << "Expected std::runtime_error to be thrown";
  }
  catch (const std::runtime_error & e)
  {
    EXPECT_STREQ(
      e.what(),
      "Unexpected controller state in activate_succeeds: 1");  // State goes to ErrorProcessing then
                                                               // Unconfigured(1)
  }
  catch (...)
  {
    FAIL() << "Expected std::runtime_error, but a different exception was thrown";
  }
}

TEST_F(OmniWheelDriveControllerTest, activate_succeeds_with_pos_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  // We implicitly test that by default position feedback is required
  EXPECT_TRUE(configure_succeeds(controller_));
  assignResourcesPosFeedback();
  EXPECT_TRUE(activate_succeeds(controller_));
}

TEST_F(OmniWheelDriveControllerTest, activate_succeeds_with_vel_resources_assigned)
{
  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0, {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(false))}),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));
  assignResourcesVelFeedback();
  EXPECT_TRUE(activate_succeeds(controller_));
}

TEST_F(OmniWheelDriveControllerTest, activate_fails_with_wrong_resources_assigned_1)
{
  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0, {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(false))}),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));
  assignResourcesPosFeedback();
  try
  {
    activate_succeeds(controller_);
    FAIL() << "Expected std::runtime_error to be thrown";
  }
  catch (const std::runtime_error & e)
  {
    EXPECT_STREQ(
      e.what(),
      "Unexpected controller state in activate_succeeds: 1");  // State goes to ErrorProcessing then
                                                               // Unconfigured(1)
  }
  catch (...)
  {
    FAIL() << "Expected std::runtime_error, but a different exception was thrown";
  }
}

TEST_F(OmniWheelDriveControllerTest, activate_fails_with_wrong_resources_assigned_2)
{
  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0, {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  EXPECT_TRUE(configure_succeeds(controller_));
  assignResourcesVelFeedback();
  try
  {
    activate_succeeds(controller_);
    FAIL() << "Expected std::runtime_error to be thrown";
  }
  catch (const std::runtime_error & e)
  {
    EXPECT_STREQ(
      e.what(),
      "Unexpected controller state in activate_succeeds: 1");  // State goes to ErrorProcessing then
                                                               // Unconfigured(1)
  }
  catch (...)
  {
    FAIL() << "Expected std::runtime_error, but a different exception was thrown";
  }
}

// When not in chained mode, we want to test that
// 1. The controller is configurable and all lifecycle functions work properly
// 2. command_interfaces are set to 0.0 when cmd_vel_timeout_ is exceeded and on deactivation
// 3. command_interfaces are set to correct command values the command messages are not timed-out.
// In particular, make sure that the command_interface is not set to NaN right when it starts up.
TEST_F(OmniWheelDriveControllerTest, chainable_controller_unchained_mode)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->is_chainable());
  ASSERT_TRUE(controller_->set_chained_mode(false));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Check that a late command message causes the command interfaces to be set to 0.0
  publish_twist();

  // delay enough time to trigger the timeout (cmd_vel_timeout_ = 0.5s)
  controller_->wait_for_twist(executor);
  std::this_thread::sleep_for(std::chrono::milliseconds(501));

  ASSERT_EQ(
    controller_->update(
      cmd_vel_publisher_node_->get_clock()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // Now check that a timely published command message sets the command interfaces to the correct
  // values
  publish_twist();
  // wait for msg to be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i]);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

// When in chained mode, we want to test that
// 1. The controller is configurable and all lifecycle functions work properly
// 2. command_interfaces are set to 0.0 on deactivation
// 3. command_interfaces are set to correct command values (not set to NaN right when it starts up)
TEST_F(OmniWheelDriveControllerTest, chainable_controller_chained_mode)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->is_chainable());
  ASSERT_TRUE(controller_->set_chained_mode(true));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Imitate preceding controllers by setting ordered_exported_reference_interfaces_
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(1.0));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i]);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, normal_update_set_value_failure_still_updates_other_wheels)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_TRUE(controller_->set_chained_mode(true));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));

  controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0);
  controller_->ordered_exported_reference_interfaces_[1]->set_value(1.0);
  controller_->ordered_exported_reference_interfaces_[2]->set_value(1.0);

  {
    std::unique_lock<std::shared_mutex> failing_interface_lock(command_itfs_[1]->get_mutex());
    // update() runs on another thread: try-locking a mutex the calling thread owns is undefined
    auto update_result = std::async(
      std::launch::async,
      [this]()
      {
        return controller_->update(
          rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01));
      });
    ASSERT_EQ(update_result.get(), controller_interface::return_type::OK);
  }

  // Wheel 1 stays unchanged because its write attempt failed.
  EXPECT_DOUBLE_EQ(command_itfs_[1]->get_optional().value(), 0.2);

  // Other wheels are still updated in the same cycle.
  EXPECT_DOUBLE_EQ(command_itfs_[0]->get_optional().value(), -15.0);
  EXPECT_DOUBLE_EQ(command_itfs_[2]->get_optional().value(), 5.0);
  EXPECT_DOUBLE_EQ(command_itfs_[3]->get_optional().value(), -15.0);
}

TEST_F(OmniWheelDriveControllerTest, deactivate_halt_retries_until_command_interface_is_free)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));
  for (const auto & itf : command_itfs_)
  {
    ASSERT_TRUE(itf->set_value(1.0));
  }

  // Hold the lock of a middle wheel longer than the default number of set_value() tries takes,
  // halting must neither give up on it nor skip the remaining wheels.
  std::unique_lock<std::shared_mutex> lock(command_itfs_[1]->get_mutex());
  std::thread deactivate_thread([this]() { EXPECT_TRUE(deactivate_succeeds(controller_)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  lock.unlock();
  deactivate_thread.join();

  for (const auto & itf : command_itfs_)
  {
    EXPECT_EQ(0.0, itf->get_optional().value());
  }
}

// Make sure that the controller is properly reset when deactivated
// and accepts new commands as expected when it is activated again.
TEST_F(OmniWheelDriveControllerTest, deactivate_then_activate)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Now check that a timely published command message sets the command interfaces to the correct
  // values
  publish_twist();
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i]);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  // (despite calls to update())
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // Activate again
  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())))
      << "Reference interfaces should initially be NaN on activation";
  }
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // A new command should work as expected
  publish_twist();
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i]);
  }

  // Deactivate again and cleanup
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  EXPECT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, command_with_zero_timestamp_is_accepted_with_warning)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // published command message with zero timestamp sets the command interfaces to the correct values
  publish_twist_timestamped(rclcpp::Time(0, 0, RCL_ROS_TIME));
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i]);
  }

  // Deactivate and cleanup
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  EXPECT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

// Regression test for https://github.com/ros-controls/ros2_controllers/issues/2779
// A cmd_vel_timeout of 0.0 disables the timeout: an arbitrarily old command must be
// preserved instead of being overridden with zero.
TEST_F(OmniWheelDriveControllerTest, zero_cmd_vel_timeout_disables_timeout)
{
  ASSERT_EQ(
    InitController(
      wheel_names_, 0.0, {rclcpp::Parameter("cmd_vel_timeout", rclcpp::ParameterValue(0.0))}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  ASSERT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // before any command arrives the stored command is NaN: this update exercises the
  // NaN-warning path with its finite throttle period while the timeout is disabled
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // publish a command with an explicit old nonzero timestamp, so its age at update time is
  // deterministic and would be far expired for any positive cmd_vel_timeout
  const rclcpp::Time command_stamp(1, 0, RCL_ROS_TIME);
  publish_twist_timestamped(command_stamp);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(
      command_stamp + rclcpp::Duration::from_seconds(10.0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i])
      << "Wheels should not halt when cmd_vel_timeout is disabled";
  }

  // Deactivate and cleanup
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

// Regression test for https://github.com/ros-controls/ros2_controllers/issues/2810
// The timeout must count from the arrival of a command that is stamped in the future.
TEST_F(OmniWheelDriveControllerTest, command_with_future_timestamp_times_out_after_arrival)
{
  const double cmd_vel_timeout = 0.5;
  ASSERT_EQ(
    InitController(wheel_names_, 0.0, {rclcpp::Parameter("cmd_vel_timeout", cmd_vel_timeout)}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  ASSERT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  const rclcpp::Duration future_offset = rclcpp::Duration::from_seconds(5.0);
  const rclcpp::Time before_arrival = cmd_vel_publisher_node_->get_clock()->now();
  publish_twist_timestamped(before_arrival + future_offset);
  controller_->wait_for_twist(executor);
  const rclcpp::Time after_arrival = cmd_vel_publisher_node_->get_clock()->now();

  ASSERT_EQ(
    controller_->update(before_arrival, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  const std::vector<double> expected_wheels_vel_cmds = {-15.0, 5.0, 5.0, -15.0};
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_DOUBLE_EQ(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i])
      << "A command stamped in the future should still be accepted";
  }

  ASSERT_EQ(
    controller_->update(
      after_arrival + rclcpp::Duration::from_seconds(cmd_vel_timeout + 0.01),
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (size_t i = 0; i < command_itfs_.size(); i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0)
      << "Wheels should halt once cmd_vel_timeout has elapsed since the command arrived";
  }

  // Deactivate and cleanup
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, 3_wheel_test)
{
  ASSERT_EQ(
    InitController({"wheel_1", "wheel_2", "wheel_3"}, 0.0), controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  wheels_pos_states_ = {1, 1, 1};
  wheels_vel_states_ = {1, 1, 1};
  wheels_vel_cmds_ = {0.1, 0.2, 0.3};
  assignResourcesPosFeedback({"wheel_1", "wheel_2", "wheel_3"});

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < 3; i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Check that a published command msg sets the command interfaces to the correct values
  publish_twist();
  // wait for msg to be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 8.66025, -8.66025};
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i], 0.0001);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, 3_wheel_rot_test)
{
  ASSERT_EQ(
    InitController({"wheel_1", "wheel_2", "wheel_3"}, 1.0471975512),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  wheels_pos_states_ = {1, 1, 1};
  wheels_vel_states_ = {1, 1, 1};
  wheels_vel_cmds_ = {0.1, 0.2, 0.3};
  assignResourcesPosFeedback({"wheel_1", "wheel_2", "wheel_3"});

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < 3; i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Check that a published command msg sets the command interfaces to the correct values
  publish_twist();
  // wait for msg to be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-1.33975, 5.0, -18.6603};
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i], 0.0001);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < 3; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, 4_wheel_rot_test)
{
  ASSERT_EQ(
    InitController({"wheel_1", "wheel_2", "wheel_3", "wheel_4"}, 0.7853981634),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  wheels_pos_states_ = {1, 1, 1, 1};
  wheels_vel_states_ = {1, 1, 1, 1};
  wheels_vel_cmds_ = {0.1, 0.2, 0.3, 0.4};
  assignResourcesPosFeedback({"wheel_1", "wheel_2", "wheel_3", "wheel_4"});

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < 4; i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Check that a published command msg sets the command interfaces to the correct values
  publish_twist();
  // wait for msg to be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-5.0, 9.14214, -5.0, -19.1421};
  for (size_t i = 0; i < 4; i++)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i], 0.0001);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < 4; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < 4; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, 5_wheel_test)
{
  ASSERT_EQ(
    InitController({"wheel_1", "wheel_2", "wheel_3", "wheel_4", "wheel_5"}, 0.0),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  wheels_pos_states_ = {1, 1, 1, 1, 1};
  wheels_vel_states_ = {1, 1, 1, 1, 1};
  wheels_vel_cmds_ = {0.1, 0.2, 0.3, 0.4, 0.5};
  assignResourcesPosFeedback({"wheel_1", "wheel_2", "wheel_3", "wheel_4", "wheel_5"});

  EXPECT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
  // But NaNs should not propagate to command interfaces
  for (size_t i = 0; i < 5; i++)
  {
    ASSERT_FALSE(std::isnan(command_itfs_[i]->get_optional().value()));
  }

  // Check that a published command msg sets the command interfaces to the correct values
  publish_twist();
  // wait for msg to be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  std::vector<double> expected_wheels_vel_cmds = {-15.0, 1.42040, 8.96802, -2.78768, -17.6007};
  for (size_t i = 0; i < 5; i++)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), expected_wheels_vel_cmds[i], 0.0001);
  }

  // Now check that the command interfaces are set to 0.0 on deactivation
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(deactivate_succeeds(controller_));
  for (size_t i = 0; i < 5; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  // cleanup
  EXPECT_TRUE(cleanup_succeeds(controller_));
  for (size_t i = 0; i < 5; i++)
  {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  EXPECT_TRUE(configure_succeeds(controller_));
  executor.cancel();
}

TEST_F(OmniWheelDriveControllerTest, odometry_set_service)
{
  // 0. Initialize and activate
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  // chained mode needed to write directly to reference interfaces
  controller_->set_chained_mode(true);

  EXPECT_TRUE(configure_succeeds(controller_));
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  assignResourcesPosFeedback();

  EXPECT_TRUE(activate_succeeds(controller_));

  const double dt = 0.01;  // 100 Hz
  rclcpp::Time test_time(0, 0, RCL_ROS_TIME);
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(dt);

  // simulate movement
  auto move_robot = [&](double vx, double vy, double wz)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(vx));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(vy));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(wz));

    ASSERT_EQ(controller_->update(test_time, period), controller_interface::return_type::OK);

    for (size_t i = 0; i < wheels_pos_states_.size(); ++i)
    {
      double velocity_command = command_itfs_[i]->get_optional().value();
      wheels_pos_states_[i] += velocity_command * dt;
      std::ignore = state_itfs_[i]->set_value(wheels_pos_states_[i]);
    }
    test_time += period;
  };

  // 1. Move the robot forward in X
  for (int i = 0; i < 5; ++i) move_robot(1.0, 0.0, 0.0);
  ASSERT_GT(controller_->odometry_.getX(), 0.0);

  // 2. Call Set Odometry Service
  auto set_request = std::make_shared<control_msgs::srv::SetOdometry::Request>();
  auto set_response = std::make_shared<control_msgs::srv::SetOdometry::Response>();
  set_request->x = 5.0;
  set_request->y = -2.0;
  set_request->yaw = 1.57079632679;  // 90 degrees
  controller_->set_odometry(nullptr, set_request, set_response);
  EXPECT_TRUE(set_response->success);

  controller_->update(test_time, period);
  EXPECT_NEAR(controller_->odometry_.getX(), 5.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getY(), -2.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getHeading(), 1.57079632679, 1e-5);

  // 3. Move again to ensure it still works
  double start_y = controller_->odometry_.getY();
  for (int i = 0; i < 5; ++i) move_robot(1.0, 0.0, 0.0);  // we are facing +Y now
  EXPECT_GT(controller_->odometry_.getY(), start_y);

  // 4. Cleanup
  EXPECT_TRUE(deactivate_succeeds(controller_));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
