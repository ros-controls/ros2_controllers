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

#include <algorithm>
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
: public SteeringControllersLibraryFixture<TestableAckermannSteeringController>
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

TEST_F(SteeringControllersLibraryTest, configure_cleanup_configure_same_interfaces)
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

// TF prefix tests
TEST_F(SteeringControllersLibraryTest, configure_succeeds_tf_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}
TEST_F(SteeringControllersLibraryTest, configure_succeeds_tf_blank_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is blank so nothing added to the frame id's
  ASSERT_EQ(test_odom_frame_id, odom_id);
  ASSERT_EQ(test_base_frame_id, base_link_id);
}
TEST_F(SteeringControllersLibraryTest, configure_succeeds_tf_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";

  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));
  node_options.append_parameter_override(
    "traction_joints_names", std::vector<std::string>{"joint1", "joint2"});
  node_options.append_parameter_override(
    "steering_joints_names", std::vector<std::string>{"joint3", "joint4"});

  SetUpController("test_steering_controllers_library", node_options, test_namespace);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;

  // frame_prefix is not blank so should be prepended to the frame id's instead of the namespace
  ASSERT_EQ(test_odom_frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(test_base_frame_id, frame_prefix + "/" + base_link_id);
}
TEST_F(SteeringControllersLibraryTest, configure_succeeds_tf_tilde_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "~";

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix));
  node_options.append_parameter_override("odom_frame_id", rclcpp::ParameterValue(odom_id));
  node_options.append_parameter_override("base_frame_id", rclcpp::ParameterValue(base_link_id));
  node_options.append_parameter_override(
    "traction_joints_names", std::vector<std::string>{"joint1", "joint2"});
  node_options.append_parameter_override(
    "steering_joints_names", std::vector<std::string>{"joint3", "joint4"});

  SetUpController("test_steering_controllers_library", node_options, test_namespace);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto odometry_message = controller_->odom_state_msg_;
  std::string test_odom_frame_id = odometry_message.header.frame_id;
  std::string test_base_frame_id = odometry_message.child_frame_id;
  std::string ns_prefix = test_namespace.erase(0, 1) + "/";

  // frame_prefix has tilde (~) character so node namespace should be prepended to the frame id's
  ASSERT_EQ(test_odom_frame_id, ns_prefix + odom_id);
  ASSERT_EQ(test_base_frame_id, ns_prefix + base_link_id);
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
  controller_->set_received_reference(msg);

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
  controller_->set_received_reference(msg);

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
  controller_->set_received_reference(msg);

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
  controller_->set_received_reference(msg);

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
  controller_->set_received_reference(msg);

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

TEST_F(SteeringControllersLibraryTest, activate_does_not_block_on_locked_reference_box)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  // Simulate reference_callback() holding the box while it stores a reference received during the
  // activation. Lifecycle transitions run in the realtime loop, so they must not wait for it.
  std::promise<void> locked;
  std::promise<void> release;
  auto holder = std::async(
    std::launch::async,
    [&]()
    {
      return controller_->input_ref_.try_set(
        [&](ControllerReferenceMsg & msg)
        {
          msg.header.stamp = controller_->get_node()->now();
          msg.twist.linear.x = 1.0;
          msg.twist.angular.z = 0.0;
          locked.set_value();
          release.get_future().wait();
        });
    });
  locked.get_future().wait();

  auto activate_result =
    std::async(std::launch::async, [this]() { return activate_succeeds(controller_); });
  const bool returned =
    activate_result.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
  release.set_value();
  ASSERT_TRUE(holder.get());
  EXPECT_TRUE(returned) << "on_activate() blocked on the locked reference box";
  ASSERT_TRUE(activate_result.get());

  // The reference received during the activation is fresh and must not be discarded.
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_GT(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_GT(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, buffered_reference_uses_runtime_increased_timeout)
{
  SetUpController("test_steering_controllers_library");
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_NEAR(controller_->ref_timeout_.seconds(), 0.1, 1e-9);

  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now() - rclcpp::Duration::from_seconds(0.15);
  msg.twist.linear.x = 1.0;
  msg.twist.angular.z = 0.0;
  controller_->set_received_reference(msg);

  // The new timeout must apply before the buffered reference is checked in this update.
  ASSERT_TRUE(
    controller_->get_node()->set_parameter(rclcpp::Parameter("reference_timeout", 0.5)).successful);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_GT(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0)
    << "A 0.15 s old reference expired although reference_timeout was raised to 0.5 s";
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

TEST_F(SteeringControllersLibraryTest, applies_velocity_limits_to_references)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_velocity", rclcpp::ParameterValue(0.1));
  node_options.append_parameter_override("angular.z.max_velocity", rclcpp::ParameterValue(0.1));
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = 1.5;
  msg.twist.linear.y = 0.0;
  msg.twist.linear.z = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.x = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.y = std::numeric_limits<double>::quiet_NaN();
  msg.twist.angular.z = 0.3;
  controller_->set_received_reference(msg);

  const auto expected_commands = controller_->odometry_.get_commands(
    0.1, 0.1, controller_->params_.open_loop,
    controller_->params_.reduce_wheel_speed_until_steering_reached);

  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(),
    std::get<0>(expected_commands)[CMD_TRACTION_RIGHT_WHEEL], 1e-6);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_LEFT_WHEEL].get_optional().value(),
    std::get<0>(expected_commands)[CMD_TRACTION_LEFT_WHEEL], 1e-6);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_STEER_RIGHT_WHEEL].get_optional().value(),
    std::get<1>(expected_commands)[0], 1e-6);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_STEER_LEFT_WHEEL].get_optional().value(),
    std::get<1>(expected_commands)[1], 1e-6);
}

TEST_F(SteeringControllersLibraryTest, open_loop_odometry_uses_limited_references)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("open_loop", rclcpp::ParameterValue(true));
  node_options.append_parameter_override("linear.x.max_velocity", rclcpp::ParameterValue(0.1));
  node_options.append_parameter_override("angular.z.max_velocity", rclcpp::ParameterValue(0.1));
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = 1.5;
  msg.twist.angular.z = 0.0;
  controller_->set_received_reference(msg);

  const double dt = 0.1;
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  const double limited_linear = 0.1;
  const double limited_angular = 0.0;

  EXPECT_NEAR(controller_->last_linear_velocity_, limited_linear, 1e-9);
  EXPECT_NEAR(controller_->last_angular_velocity_, limited_angular, 1e-9);

  // In open-loop mode odometry twist must reflect limited commands, not raw refs.
  EXPECT_NEAR(controller_->odom_state_msg_.twist.twist.linear.x, limited_linear, 1e-6);
  EXPECT_NEAR(controller_->odom_state_msg_.twist.twist.angular.z, limited_angular, 1e-6);

  // Position integration should use limited open-loop velocity.
  EXPECT_NEAR(controller_->odometry_.get_x(), limited_linear * dt, 1e-6);
  EXPECT_NEAR(controller_->odometry_.get_y(), 0.0, 1e-6);

  EXPECT_GT(msg.twist.linear.x, controller_->odom_state_msg_.twist.twist.linear.x);
  EXPECT_DOUBLE_EQ(msg.twist.angular.z, controller_->odom_state_msg_.twist.twist.angular.z);

  msg.header.stamp = controller_->get_node()->now();
  controller_->set_received_reference(msg);
  const auto now = controller_->get_node()->now();
  ASSERT_EQ(
    controller_->update(now, rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);
  EXPECT_NEAR(controller_->odometry_.get_x(), 2.0 * limited_linear * dt, 1e-6);
}

TEST_F(SteeringControllersLibraryTest, test_reset_buffers_clears_limiter_state)
{
  SetUpController("test_steering_controllers_library");

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  // Dirty all buffers that reset_buffers() is responsible for clearing.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(2.0));

  controller_->previous_two_commands_ = {{{{4.0, 5.0}}, {{6.0, 7.0}}}};

  ControllerReferenceMsg dirty_ref;
  dirty_ref.header.stamp = controller_->get_node()->now();
  dirty_ref.twist.linear.x = 1.0;
  dirty_ref.twist.angular.z = 2.0;
  controller_->set_received_reference(dirty_ref);

  controller_->reset_buffers();

  for (const auto & itf : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(itf->get_optional().value()));
  }
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 2>{{0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 2>{{0.0, 0.0}}));

  auto reset_ref = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(reset_ref.twist.linear.x));
  EXPECT_TRUE(std::isnan(reset_ref.twist.angular.z));
}

TEST_F(SteeringControllersLibraryTest, test_lifecycle_transitions_reset_limiter_buffers)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_acceleration", rclcpp::ParameterValue(2.0));

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.001;
  const double linear = 1.0;
  const double max_acceleration = 2.0;
  const double time_acc = linear / max_acceleration;

  // Ramp up linear speed to steady-state so limiter history has non-zero values.
  for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) + 5; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
  }
  EXPECT_NEAR(
    linear / WHEELS_RADIUS_,
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);
  EXPECT_NEAR(linear, controller_->previous_two_commands_.back()[0], 1e-3);

  // Deactivate then re-activate: limiter history must be reset to zero.
  ASSERT_TRUE(deactivate_succeeds(controller_));
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 2>{{0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 2>{{0.0, 0.0}}));

  ASSERT_TRUE(activate_succeeds(controller_));
  EXPECT_EQ(controller_->previous_two_commands_.front(), (std::array<double, 2>{{0.0, 0.0}}));
  EXPECT_EQ(controller_->previous_two_commands_.back(), (std::array<double, 2>{{0.0, 0.0}}));

  // After reactivation, requesting the same target should be limited again
  // starting from zero, not pass through immediately.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);
  EXPECT_LT(
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(),
    linear / WHEELS_RADIUS_)
    << "Limiter history was not reset across lifecycle transitions; the wheel command "
       "should be ramping up from zero again.";
}

TEST_F(SteeringControllersLibraryTest, test_limiter_ramps_up_again_after_reference_gap)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_acceleration", rclcpp::ParameterValue(2.0));

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.001;
  const double linear = 1.0;
  const double max_acceleration = 2.0;
  auto update_with = [&](double linear_ref, double angular_ref)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear_ref));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(angular_ref));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
  };

  // Ramp up to steady-state.
  for (int i = 0; i < static_cast<int>(std::floor(linear / max_acceleration / dt)) + 5; ++i)
  {
    update_with(linear, 0.0);
  }
  ASSERT_NEAR(
    linear / WHEELS_RADIUS_,
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);

  // A missing chained reference stops the traction wheels immediately.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  update_with(nan, nan);
  ASSERT_DOUBLE_EQ(
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 0.0);

  // The next reference must ramp up from the stop, not jump back to the old speed.
  update_with(linear, 0.0);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(),
    max_acceleration * dt / WHEELS_RADIUS_, 1e-6);
}

TEST_F(SteeringControllersLibraryTest, test_limiter_applies_jerk_and_angular_limits)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_jerk", rclcpp::ParameterValue(10.0));
  node_options.append_parameter_override("linear.x.min_jerk", rclcpp::ParameterValue(-10.0));
  node_options.append_parameter_override("angular.z.max_acceleration", rclcpp::ParameterValue(1.0));
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.01;
  auto update_with = [&](double linear_ref, double angular_ref)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear_ref));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(angular_ref));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
  };

  // From rest, the jerk limit allows v = j*dt^2, then v = 3*j*dt^2 (acceleration grows by j*dt).
  // The second step only holds if the history passes last and second-to-last in the right order.
  update_with(1.0, 1.0);
  EXPECT_NEAR(controller_->last_linear_velocity_, 10.0 * dt * dt, 1e-9);
  EXPECT_NEAR(controller_->last_angular_velocity_, 1.0 * dt, 1e-9);

  update_with(1.0, 1.0);
  EXPECT_NEAR(controller_->last_linear_velocity_, 3 * 10.0 * dt * dt, 1e-9);
  EXPECT_NEAR(controller_->last_angular_velocity_, 2 * 1.0 * dt, 1e-9);
}

TEST_F(SteeringControllersLibraryTest, test_jerk_limiter_restarts_from_rest_after_reference_gap)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_jerk", rclcpp::ParameterValue(10.0));
  node_options.append_parameter_override("linear.x.min_jerk", rclcpp::ParameterValue(-10.0));
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.01;
  auto update_with = [&](double linear_ref, double angular_ref)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear_ref));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(angular_ref));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
  };

  for (int i = 0; i < 10; ++i)
  {
    update_with(1.0, 0.0);
  }
  ASSERT_GT(controller_->last_linear_velocity_, 0.0);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  update_with(nan, nan);
  ASSERT_DOUBLE_EQ(controller_->last_linear_velocity_, 0.0);

  // The robot stopped, so the jerk limiter must start from rest (v = j*dt^2) instead of
  // extrapolating the deceleration of the gap into a reverse command.
  update_with(1.0, 0.0);
  EXPECT_NEAR(controller_->last_linear_velocity_, 10.0 * dt * dt, 1e-9);
}

TEST_F(SteeringControllersLibraryTest, test_limits_enabled_at_runtime_from_nan)
{
  // Defaults are NaN, i.e. no limits are set at configure time.
  SetUpController("test_steering_controllers_library", controller_->define_custom_node_options());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_TRUE(controller_->get_node()
                ->set_parameter(rclcpp::Parameter("linear.x.max_acceleration", 2.0))
                .successful);
  ASSERT_TRUE(controller_->get_node()
                ->set_parameter(rclcpp::Parameter("angular.z.max_acceleration", 1.0))
                .successful);

  const double dt = 0.01;
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(1.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  EXPECT_NEAR(controller_->last_linear_velocity_, 2.0 * dt, 1e-9);
  EXPECT_NEAR(controller_->last_angular_velocity_, 1.0 * dt, 1e-9);
}

TEST_F(SteeringControllersLibraryTest, test_infinite_chained_reference_is_ignored)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("open_loop", true);
  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  // Chained references bypass the finite check of the topic callback.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(
    std::numeric_limits<double>::infinity()));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(controller_->last_linear_velocity_, 0.0);
  EXPECT_DOUBLE_EQ(controller_->last_angular_velocity_, 0.0);
  EXPECT_TRUE(std::isfinite(controller_->odometry_.get_x()));
  EXPECT_DOUBLE_EQ(
    controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, reference_callback_uses_runtime_updated_timeout)
{
  SetUpController("test_steering_controllers_library");
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_NEAR(controller_->ref_timeout_.seconds(), 0.1, 1e-9);

  // The new timeout is applied in the update loop and must reach the subscriber callback.
  ASSERT_TRUE(
    controller_->get_node()->set_parameter(rclcpp::Parameter("reference_timeout", 1.0)).successful);
  ASSERT_EQ(
    controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (int i = 0; i < 50 && command_publisher_node_->count_subscribers(
                              command_publisher_->get_topic_name()) == 0;
       ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now() - rclcpp::Duration::from_seconds(0.5);
  msg.twist.linear.x = 0.7;
  msg.twist.angular.z = 0.0;
  command_publisher_->publish(msg);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  for (int i = 0; i < 100 && controller_->input_ref_.get().twist.linear.x != 0.7; ++i)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_DOUBLE_EQ(controller_->input_ref_.get().twist.linear.x, 0.7)
    << "A 0.5 s old reference was rejected although reference_timeout is now 1.0 s";
}

TEST_F(SteeringControllersLibraryTest, limited_velocity_published_when_subscribed)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_velocity", rclcpp::ParameterValue(0.1));
  SetUpController("test_steering_controllers_library", node_options);
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  // No parameter is needed: the limited twist is always published.
  EXPECT_FALSE(controller_->get_node()->has_parameter("publish_limited_velocity"));

  ControllerReferenceMsg::ConstSharedPtr received_msg;
  rclcpp::Node test_subscription_node("test_subscription_node");
  auto subscription = test_subscription_node.create_subscription<ControllerReferenceMsg>(
    "/test_steering_controllers_library/cmd_vel_out", 10,
    [&](const ControllerReferenceMsg::ConstSharedPtr cb_msg) { received_msg = cb_msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(test_subscription_node.get_node_base_interface());

  for (int i = 0; i < 100 && !received_msg; ++i)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.5));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(received_msg) << "No limited velocity was published to a subscriber";
  EXPECT_DOUBLE_EQ(received_msg->twist.linear.x, 0.1);
  EXPECT_DOUBLE_EQ(received_msg->twist.angular.z, 0.0);
}

TEST_F(SteeringControllersLibraryTest, limited_velocity_published_without_subscriber)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override("linear.x.max_velocity", rclcpp::ParameterValue(0.1));
  SetUpController("test_steering_controllers_library", node_options);
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->limited_velocity_publisher_->get_subscription_count(), 0u);

  // The update loop must not query the middleware for subscribers, so it always fills the message.
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(1.5));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(controller_->limited_velocity_message_.twist.linear.x, 0.1);
}

TEST_F(SteeringControllersLibraryTest, configure_time_parameters_are_read_only)
{
  SetUpController("test_steering_controllers_library");
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // These are only applied on configure (claimed interfaces, odometry window, message headers),
  // so a runtime change would silently diverge from the running controller. open_loop: wheel
  // position history is not refreshed in open-loop, so resuming feedback would jump the pose.
  const std::vector<rclcpp::Parameter> configure_time_params = {
    rclcpp::Parameter("position_feedback", !controller_->params_.position_feedback),
    rclcpp::Parameter("open_loop", !controller_->params_.open_loop),
    rclcpp::Parameter("velocity_rolling_window_size", 3),
    rclcpp::Parameter("base_frame_id", "other_base"),
    rclcpp::Parameter("odom_frame_id", "other_odom"),
    rclcpp::Parameter("pose_covariance_diagonal", std::vector<double>(6, 1.0)),
    rclcpp::Parameter("twist_covariance_diagonal", std::vector<double>(6, 1.0)),
  };
  for (const auto & param : configure_time_params)
  {
    EXPECT_FALSE(controller_->get_node()->set_parameter(param).successful) << param.get_name();
  }
}

TEST_F(SteeringControllersLibraryTest, test_speed_limiter_runtime_update)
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

  auto node_options = controller_->define_custom_node_options();
  node_options.append_parameter_override(
    "linear.x.max_acceleration", rclcpp::ParameterValue(max_acceleration_1));
  node_options.append_parameter_override(
    "linear.x.max_deceleration", rclcpp::ParameterValue(max_deceleration));

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  const double dt = 0.001;
  const double ideal_wheel_velocity = 1.0 / WHEELS_RADIUS_;

  auto wait_for_limiter = [&](double linear_ref, double expected_vel)
  {
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear_ref));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(
        expected_vel,
        controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);
    }
  };

  // Wait for the speed limiter to fill the queue.
  wait_for_limiter(0.0, 0.0);

  // Phase 1: accelerate with max_acceleration = 2.0.
  {
    const double linear = 1.0;
    const double time_acc = linear / max_acceleration_1;
    for (int i = 0; i < static_cast<int>(std::floor(time_acc / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      ideal_wheel_velocity,
      controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);

    // Wait for the speed limiter to fill the queue.
    wait_for_limiter(linear, ideal_wheel_velocity);
  }

  // Stop the robot.
  {
    const double linear = 0.0;
    const double time_dec = 1.0 / std::abs(max_deceleration);
    for (int i = 0; i < static_cast<int>(std::floor(time_dec / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      0.0, controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);

    // Wait for the speed limiter to fill the queue.
    wait_for_limiter(linear, 0.0);
  }

  // Phase 2: update parameter at runtime to max_acceleration = 5.0.
  {
    auto result = controller_->get_node()->set_parameter(
      rclcpp::Parameter("linear.x.max_acceleration", rclcpp::ParameterValue(max_acceleration_2)));
    ASSERT_TRUE(result.successful);
  }

  // Phase 3: accelerate with max_acceleration = 5.0.
  {
    const double linear = 1.0;
    const double time_acc_1 = linear / max_acceleration_1;
    const double time_acc_2 = linear / max_acceleration_2;
    ASSERT_LT(time_acc_2, time_acc_1);
    for (int i = 0; i < static_cast<int>(std::floor(time_acc_2 / dt)) - 1; ++i)
    {
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
      ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(
      ideal_wheel_velocity,
      controller_->command_interfaces_[CMD_TRACTION_RIGHT_WHEEL].get_optional().value(), 1e-3);

    // Wait for the speed limiter to fill the queue.
    wait_for_limiter(linear, ideal_wheel_velocity);
  }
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

  controller_->set_received_reference(command_msg);

  controller_->update_reference_from_subscribers(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));
  controller_->update_and_write_commands(
    controller_->get_node()->now(), rclcpp::Duration::from_seconds(0.01));

  ASSERT_GT(controller_->command_interfaces_[0].get_optional().value(), 0.1);

  auto nan_msg = ControllerReferenceMsg();
  nan_msg.header.stamp = controller_->get_node()->now();
  nan_msg.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  nan_msg.twist.angular.z = std::numeric_limits<double>::quiet_NaN();

  controller_->set_received_reference(nan_msg);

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

  // A deceleration bound is ignored when max_acceleration is unset.
  node_options.append_parameter_override("linear.x.max_deceleration", -1.0);

  SetUpController("test_steering_controllers_library", node_options);

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);  // We are testing standalone mode
  ASSERT_TRUE(activate_succeeds(controller_));

  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = 5.0;
  msg.twist.angular.z = 0.0;
  controller_->set_received_reference(msg);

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

TEST_F(SteeringControllersLibraryTest, expired_reference_ramps_traction_with_fixed_steering)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("open_loop", true);
  options.append_parameter_override("reference_timeout", 0.2);
  options.append_parameter_override("linear.x.max_acceleration", 10.0);
  options.append_parameter_override("linear.x.max_deceleration", -1.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto period = rclcpp::Duration::from_seconds(0.1);
  const auto clock = controller_->get_node()->get_clock();
  auto time = clock->now();
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = 1.0;
  reference.twist.angular.z = 0.25;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);

  const auto command = [&](size_t index)
  { return controller_->command_interfaces_[index].get_optional().value(); };
  const double right_speed = command(CMD_TRACTION_RIGHT_WHEEL);
  const double left_speed = command(CMD_TRACTION_LEFT_WHEEL);
  const double right_steering = command(CMD_STEER_RIGHT_WHEEL);
  const double left_steering = command(CMD_STEER_LEFT_WHEEL);
  ASSERT_GT(std::abs(right_speed - left_speed), 0.1);
  ASSERT_GT(std::abs(right_steering), 0.1);

  time += period * 2.0;
  for (int step = 1; step <= 11; ++step)
  {
    time += period;
    ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
    const double expected_scale = std::max(0.0, 1.0 - step * period.seconds());
    EXPECT_NEAR(command(CMD_TRACTION_RIGHT_WHEEL), right_speed * expected_scale, 1e-9);
    EXPECT_NEAR(command(CMD_TRACTION_LEFT_WHEEL), left_speed * expected_scale, 1e-9);
    EXPECT_DOUBLE_EQ(command(CMD_STEER_RIGHT_WHEEL), right_steering);
    EXPECT_DOUBLE_EQ(command(CMD_STEER_LEFT_WHEEL), left_steering);
  }

  time += period;
  reference.header.stamp = time;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  time += period * 3.0;
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  ASSERT_GT(command(CMD_TRACTION_RIGHT_WHEEL), 0.0);

  time += period;
  reference.header.stamp = time;
  reference.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command(CMD_TRACTION_RIGHT_WHEEL), 0.0);
  EXPECT_DOUBLE_EQ(command(CMD_TRACTION_LEFT_WHEEL), 0.0);
  EXPECT_DOUBLE_EQ(command(CMD_STEER_RIGHT_WHEEL), right_steering);
  EXPECT_DOUBLE_EQ(command(CMD_STEER_LEFT_WHEEL), left_steering);
}

TEST_F(SteeringControllersLibraryTest, expired_reference_uses_reverse_deceleration)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("open_loop", true);
  options.append_parameter_override("linear.x.max_acceleration", 10.0);
  options.append_parameter_override("linear.x.max_deceleration", -0.5);
  options.append_parameter_override("linear.x.max_deceleration_reverse", 2.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = -1.0;
  reference.twist.angular.z = 0.0;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  const auto speed = [&](size_t index)
  { return command_itfs_[index]->get_optional().value() * WHEELS_RADIUS_; };
  ASSERT_NEAR(speed(CMD_TRACTION_RIGHT_WHEEL), -1.0, 1e-9);

  ASSERT_EQ(controller_->update(time + period * 2, period), controller_interface::return_type::OK);
  EXPECT_NEAR(speed(CMD_TRACTION_RIGHT_WHEEL), -0.8, 1e-9);
  EXPECT_NEAR(speed(CMD_TRACTION_LEFT_WHEEL), -0.8, 1e-9);
}

TEST_F(SteeringControllersLibraryTest, expired_reference_stops_when_deceleration_is_zero)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("linear.x.max_acceleration", 10.0);
  options.append_parameter_override("linear.x.max_deceleration", 0.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = 1.0;
  reference.twist.angular.z = 0.25;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->update(time + period, period), controller_interface::return_type::OK);
  ASSERT_GT(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);

  ASSERT_EQ(controller_->update(time + period * 2, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);

  // An unset reverse deceleration falls back to max_acceleration. Enable a zero fallback after
  // the reverse command has been applied so that the stop path is tested from a moving state.
  time += period * 3;
  reference.header.stamp = time;
  reference.twist.linear.x = -1.0;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->update(time + period, period), controller_interface::return_type::OK);
  ASSERT_LT(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  ASSERT_TRUE(controller_->get_node()
                ->set_parameter(rclcpp::Parameter("linear.x.max_acceleration", 0.0))
                .successful);
  ASSERT_EQ(controller_->update(time + period * 2, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, expired_reference_stops_after_partial_traction_write)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("linear.x.max_acceleration", 10.0);
  options.append_parameter_override("linear.x.max_deceleration", -1.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = 0.3;
  reference.twist.angular.z = 0.0;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  const double right_speed = command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value();
  ASSERT_GT(right_speed, 0.0);

  reference.twist.linear.x = 1.0;
  controller_->set_received_reference(reference);
  std::unique_lock<std::shared_mutex> lock(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_mutex());
  auto write_result =
    std::async(std::launch::async, [&]() { return controller_->update(time, period); });
  const bool returned = write_result.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
  lock.unlock();
  ASSERT_EQ(write_result.get(), controller_interface::return_type::OK);
  ASSERT_TRUE(returned);
  ASSERT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), right_speed);
  ASSERT_GT(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), right_speed);

  ASSERT_EQ(controller_->update(time + period * 2, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, accepts_republished_reference_after_timeout_becomes_zero)
{
  SetUpController("test_steering_controllers_library");
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  const auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = 0.7;
  reference.twist.angular.z = 0.0;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  const double right_speed = command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value();
  ASSERT_GT(right_speed, 0.0);

  const auto expired_time = time + period * 2;
  ASSERT_EQ(controller_->update(expired_time, period), controller_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  ASSERT_TRUE(
    controller_->get_node()->set_parameter(rclcpp::Parameter("reference_timeout", 0.0)).successful);
  ASSERT_EQ(controller_->update(expired_time, period), controller_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  // The unused field lets the test observe receipt without changing the stamp or control twist.
  reference.twist.linear.y = 1.0;
  for (int i = 0; i < 100 && controller_->input_ref_.get().twist.linear.y != 1.0; ++i)
  {
    command_publisher_->publish(reference);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_DOUBLE_EQ(controller_->input_ref_.get().twist.linear.y, 1.0);
  executor.cancel();

  ASSERT_EQ(controller_->update(expired_time, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), right_speed);
  ASSERT_EQ(
    controller_->update(expired_time + period, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
}

TEST_F(SteeringControllersLibraryTest, expired_reference_stops_after_partial_steering_write)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("open_loop", true);
  options.append_parameter_override("linear.x.max_acceleration", 10.0);
  options.append_parameter_override("linear.x.max_deceleration", -1.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.header.stamp = time;
  reference.twist.linear.x = 1.0;
  reference.twist.angular.z = 0.0;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  const double right_angle = command_itfs_[CMD_STEER_RIGHT_WHEEL]->get_optional().value();

  reference.twist.angular.z = 0.25;
  controller_->set_received_reference(reference);
  std::unique_lock<std::shared_mutex> lock(command_itfs_[CMD_STEER_RIGHT_WHEEL]->get_mutex());
  auto write_result =
    std::async(std::launch::async, [&]() { return controller_->update(time, period); });
  const bool returned = write_result.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
  lock.unlock();
  ASSERT_EQ(write_result.get(), controller_interface::return_type::OK);
  ASSERT_TRUE(returned);
  ASSERT_DOUBLE_EQ(command_itfs_[CMD_STEER_RIGHT_WHEEL]->get_optional().value(), right_angle);
  ASSERT_GT(
    std::abs(
      command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value() -
      command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value()),
    0.1);

  ASSERT_EQ(controller_->update(time + period * 2, period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_TRACTION_LEFT_WHEEL]->get_optional().value(), 0.0);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_STEER_RIGHT_WHEEL]->get_optional().value(), right_angle);
}

TEST_F(SteeringControllersLibraryTest, timeout_respects_jerk_and_resumes_from_ramped_speed)
{
  auto options = controller_->define_custom_node_options();
  options.append_parameter_override("open_loop", true);
  options.append_parameter_override("linear.x.max_acceleration", 0.5);
  options.append_parameter_override("linear.x.max_deceleration", -1.0);
  options.append_parameter_override("linear.x.max_jerk", 5.0);
  SetUpController("test_steering_controllers_library", options);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto time = controller_->get_node()->now();
  const auto period = rclcpp::Duration::from_seconds(0.1);
  ControllerReferenceMsg reference;
  reference.twist.linear.x = 0.4;
  reference.twist.angular.z = 0.0;
  const auto speed = [&]()
  { return command_itfs_[CMD_TRACTION_RIGHT_WHEEL]->get_optional().value() * WHEELS_RADIUS_; };
  for (int i = 0; i < 12; ++i)
  {
    time += period;
    reference.header.stamp = time;
    controller_->set_received_reference(reference);
    ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  }
  ASSERT_NEAR(speed(), 0.4, 1e-9);

  time += period * 2;
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  // Jerk initially permits a 0.05 m/s reduction, less than the deceleration cap of 0.1 m/s.
  ASSERT_NEAR(speed(), 0.35, 1e-9);
  time += period;
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  ASSERT_NEAR(speed(), 0.25, 1e-9);

  // With jerk disabled, the resumed reference can rise by exactly one acceleration step.
  ASSERT_TRUE(controller_->get_node()
                ->set_parameter(
                  rclcpp::Parameter("linear.x.max_jerk", std::numeric_limits<double>::quiet_NaN()))
                .successful);
  time += period;
  reference.header.stamp = time;
  controller_->set_received_reference(reference);
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  EXPECT_NEAR(speed(), 0.30, 1e-9);

  for (int i = 0; i < 4; ++i)
  {
    time += period;
    reference.header.stamp = time;
    controller_->set_received_reference(reference);
    ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  }
  ASSERT_NEAR(speed(), 0.4, 1e-9);
  ASSERT_TRUE(
    controller_->get_node()->set_parameter(rclcpp::Parameter("linear.x.max_jerk", 0.0)).successful);

  time += period * 2;
  ASSERT_EQ(controller_->update(time, period), controller_interface::return_type::OK);
  EXPECT_NEAR(speed(), 0.0, 1e-9);
}

TEST_F(SteeringControllersLibraryTest, odometry_set_service)
{
  // 0. Initialize and Activate
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  // Call export_reference_interfaces() to populate ordered_exported_reference_interfaces_
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));

  const double dt = 0.02;  // 50Hz update
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(dt);
  rclcpp::Time test_time = controller_->get_node()->now();

  auto move_robot = [&](double vx, double wz)
  {
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(vx));
    ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(wz));

    ASSERT_EQ(controller_->update(test_time, period), controller_interface::return_type::OK);

    // Update wheel positions based on commands to simulate feedback
    for (size_t i = 0; i < NR_CMD_ITFS; ++i)
    {
      joint_state_values_[i] = controller_->command_interfaces_[i].get_optional().value();
    }
    test_time += period;
  };

  // 1. Test robot movement initially
  for (int i = 0; i < 10; ++i) move_robot(1.0, 0.0);
  ASSERT_GT(controller_->odometry_.get_x(), 0.0);

  move_robot(0.0, 0.0);

  // 2. Call the odometry set service
  auto set_request = std::make_shared<control_msgs::srv::SetOdometry::Request>();
  auto set_response = std::make_shared<control_msgs::srv::SetOdometry::Response>();
  set_request->x = 5.0;
  set_request->y = -2.0;
  set_request->yaw = 1.57079632679;

  controller_->set_odometry(nullptr, set_request, set_response);
  EXPECT_TRUE(set_response->success);
  ASSERT_EQ(controller_->update(test_time, period), controller_interface::return_type::OK);

  // Validate the expected robot pose after service call
  EXPECT_NEAR(controller_->odometry_.get_x(), 5.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.get_y(), -2.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.get_heading(), 1.57079632679, 1e-5);

  // 3. Move forward again to verify
  double start_y = controller_->odometry_.get_y();
  for (int i = 0; i < 10; ++i) move_robot(1.0, 0.0);  // we are facing +Y now
  EXPECT_GT(controller_->odometry_.get_y(), start_y);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
