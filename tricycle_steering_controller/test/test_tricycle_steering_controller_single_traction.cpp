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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "test_tricycle_steering_controller_single_traction.hpp"

class TricycleSteeringControllerSingleTractionTest
: public TricycleSteeringControllerSingleTractionFixture<
    TestableTricycleSteeringControllerSingleTraction>
{
protected:
  void update(double linear, double angular, double steering_feedback)
  {
    const auto period = rclcpp::Duration::from_seconds(0.01);
    time_ = time_ + period;
    ASSERT_TRUE(state_itfs_[STATE_SINGLE_TRACTION_STEER_AXIS]->set_value(steering_feedback));
    ControllerReferenceMsg msg;
    msg.header.stamp = time_;
    msg.twist.linear.x = linear;
    msg.twist.angular.z = angular;
    controller_->input_ref_.set(msg);
    ASSERT_EQ(controller_->update(time_, period), controller_interface::return_type::OK);
  }

  rclcpp::Time time_{0, 0, RCL_ROS_TIME};
};

TEST_F(TricycleSteeringControllerSingleTractionTest, all_parameters_set_configure_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  ASSERT_THAT(
    controller_->params_.traction_joints_names, testing::ElementsAreArray(traction_joints_names_));
  ASSERT_THAT(
    controller_->params_.steering_joints_names, testing::ElementsAreArray(steering_joints_names_));
  ASSERT_EQ(controller_->params_.open_loop, open_loop_);
  ASSERT_EQ(controller_->params_.velocity_rolling_window_size, velocity_rolling_window_size_);
  ASSERT_EQ(controller_->params_.position_feedback, position_feedback_);
  ASSERT_EQ(controller_->tricycle_params_.wheelbase, wheelbase_);
  ASSERT_EQ(controller_->tricycle_params_.traction_wheels_radius, traction_wheels_radius_);
  ASSERT_EQ(
    controller_->tricycle_params_.traction_track_width, 0.0);  // single traction has no track width
}

TEST_F(TricycleSteeringControllerSingleTractionTest, check_exported_interfaces)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_EQ(cmd_if_conf.names.size(), joint_command_values_.size());
  EXPECT_EQ(
    cmd_if_conf.names[CMD_TRACTION_SINGLE_WHEEL],
    traction_joints_names_[0] + "/" + traction_interface_name_);
  EXPECT_EQ(
    cmd_if_conf.names[CMD_SINGLE_TRACTION_STEER_WHEEL],
    steering_joints_names_[0] + "/" + steering_interface_name_);
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_EQ(state_if_conf.names.size(), joint_state_values_.size());
  EXPECT_EQ(
    state_if_conf.names[STATE_TRACTION_SINGLE_WHEEL],
    controller_->traction_joints_state_names_[0] + "/" + traction_interface_name_);
  EXPECT_EQ(
    state_if_conf.names[STATE_SINGLE_TRACTION_STEER_AXIS],
    controller_->steering_joints_state_names_[0] + "/" + steering_interface_name_);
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

TEST_F(TricycleSteeringControllerSingleTractionTest, activate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // check that the message is reset
  auto msg = controller_->input_ref_.get();
  EXPECT_TRUE(std::isnan(msg.twist.linear.x));
  EXPECT_TRUE(std::isnan(msg.twist.linear.y));
  EXPECT_TRUE(std::isnan(msg.twist.linear.z));
  EXPECT_TRUE(std::isnan(msg.twist.angular.x));
  EXPECT_TRUE(std::isnan(msg.twist.angular.y));
  EXPECT_TRUE(std::isnan(msg.twist.angular.z));
}

TEST_F(TricycleSteeringControllerSingleTractionTest, update_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(TricycleSteeringControllerSingleTractionTest, deactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(TricycleSteeringControllerSingleTractionTest, reactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), 0.0);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), 0.0);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(TricycleSteeringControllerSingleTractionTest, test_update_logic)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  // set command statically
  ControllerReferenceMsg msg;
  msg.header.stamp = controller_->get_node()->now();
  msg.twist.linear.x = 0.1;
  msg.twist.angular.z = 0.2;
  controller_->input_ref_.set(msg);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_SINGLE_WHEEL].get_optional().value(),
    0.22222222222222224, COMMON_THRESHOLD);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_SINGLE_TRACTION_STEER_WHEEL].get_optional().value(),
    1.4179821977774734, COMMON_THRESHOLD);

  EXPECT_FALSE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_.size(), reference_interface_names_.size());
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
}

TEST_F(TricycleSteeringControllerSingleTractionTest, spin_waits_for_steering)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto & traction = command_itfs_[CMD_TRACTION_SINGLE_WHEEL];
  const auto & steering = command_itfs_[CMD_SINGLE_TRACTION_STEER_WHEEL];
  for (const double yaw : {-1., 1.})
  {
    const double target = std::atan2(yaw, 0.);
    for (const double linear : {-2e-6, 2e-6})
    {
      update(linear, yaw, 0.);
      EXPECT_DOUBLE_EQ(traction->get_optional().value(), linear / traction_wheels_radius_);
      // Enter the existing near-zero range from either side, then request zero translation.
      update(linear / 4., yaw, 0.);
      EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
      EXPECT_DOUBLE_EQ(steering->get_optional().value(), target);
      update(0., yaw, 0.);
      EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
      EXPECT_DOUBLE_EQ(steering->get_optional().value(), target);
    }

    update(0., yaw, -target);
    EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
    update(0., 0., -target);
    EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
    update(0., yaw, target);
    EXPECT_DOUBLE_EQ(traction->get_optional().value(), wheelbase_ / traction_wheels_radius_);
    update(0., 0., target);
    EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
  }

  update(0.5, 0.2, 0.3);
  EXPECT_NEAR(
    traction->get_optional().value(), 0.5 / (traction_wheels_radius_ * std::cos(0.3)),
    COMMON_THRESHOLD);
}

TEST_F(TricycleSteeringControllerSingleTractionTest, spin_requires_current_feedback)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto & traction = command_itfs_[CMD_TRACTION_SINGLE_WHEEL];
  const double target = std::atan2(1., 0.);
  update(0., 1., target);
  EXPECT_DOUBLE_EQ(traction->get_optional().value(), wheelbase_ / traction_wheels_radius_);
  update(0., 1., std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
  EXPECT_DOUBLE_EQ(command_itfs_[CMD_SINGLE_TRACTION_STEER_WHEEL]->get_optional().value(), target);
  update(0., 1., target);
  EXPECT_DOUBLE_EQ(traction->get_optional().value(), wheelbase_ / traction_wheels_radius_);

  // A pose reset skips the odometry update that normally reads steering feedback.
  auto response = std::make_shared<control_msgs::srv::SetOdometry::Response>();
  controller_->set_odometry(
    nullptr, std::make_shared<control_msgs::srv::SetOdometry::Request>(), response);
  ASSERT_TRUE(response->success);
  update(0., 1., 0.);
  EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
}

TEST_F(TricycleSteeringControllerSingleTractionTest, spin_steering_tolerance)
{
  const double tolerance = 0.05;
  SetUpController(
    "test_tricycle_steering_controller_single_traction",
    {rclcpp::Parameter("spin_steering_tolerance", tolerance),
     rclcpp::Parameter("reduce_wheel_speed_until_steering_reached", true)});
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto & traction = command_itfs_[CMD_TRACTION_SINGLE_WHEEL];
  for (const double yaw : {-1., 1.})
  {
    const double target = std::atan2(yaw, 0.);
    for (const double side : {-1., 1.})
    {
      const double boundary = target + side * tolerance;
      update(0., yaw, std::nextafter(boundary, target + side));
      EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
      update(0., yaw, boundary);
      EXPECT_DOUBLE_EQ(traction->get_optional().value(), wheelbase_ / traction_wheels_radius_);
    }
  }
}

TEST_F(TricycleSteeringControllerSingleTractionTest, open_loop_spin)
{
  SetUpController(
    "test_tricycle_steering_controller_single_traction", {rclcpp::Parameter("open_loop", true)});
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  for (const double yaw : {-1., 1.})
  {
    update(0., yaw, 0.);
    EXPECT_DOUBLE_EQ(
      command_itfs_[CMD_TRACTION_SINGLE_WHEEL]->get_optional().value(),
      wheelbase_ / traction_wheels_radius_);
  }
}

TEST_F(TricycleSteeringControllerSingleTractionTest, drive_after_spin)
{
  SetUpController();
  ASSERT_TRUE(
    controller_->get_node()
      ->set_parameter(rclcpp::Parameter("reduce_wheel_speed_until_steering_reached", true))
      .successful);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  const auto & traction = command_itfs_[CMD_TRACTION_SINGLE_WHEEL];
  for (const double yaw : {-1., 1.})
  {
    update(0., yaw, 0.);
    const double spin_angle =
      command_itfs_[CMD_SINGLE_TRACTION_STEER_WHEEL]->get_optional().value();
    ASSERT_NEAR(spin_angle, std::atan2(yaw, 0.), COMMON_THRESHOLD);
    for (const double offset : {-0.001, 0., 0.001})
    {
      for (const double linear : {-0.5, 0.5})
      {
        update(linear, 0., spin_angle + offset);
        const double wheel_speed = traction->get_optional().value();
        EXPECT_GT(linear * wheel_speed, 0.);
        EXPECT_LT(std::abs(wheel_speed), std::abs(linear) / traction_wheels_radius_);
      }
    }
    update(0., 0., spin_angle);
    EXPECT_DOUBLE_EQ(traction->get_optional().value(), 0.);
  }

  const double steering = std::atan2(0.2 * wheelbase_, 0.5);
  update(0.5, 0.2, steering);
  EXPECT_NEAR(
    traction->get_optional().value(), std::hypot(0.5, 0.2 * wheelbase_) / traction_wheels_radius_,
    COMMON_THRESHOLD);
}

TEST_F(TricycleSteeringControllerSingleTractionTest, test_update_logic_chained)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  EXPECT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(0.1));
  EXPECT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.2));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // we test with open_loop=false, but steering angle was not updated (is zero) -> same commands
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_SINGLE_WHEEL].get_optional().value(),
    0.22222222222222224, COMMON_THRESHOLD);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_SINGLE_TRACTION_STEER_WHEEL].get_optional().value(),
    1.4179821977774734, COMMON_THRESHOLD);

  EXPECT_TRUE(std::isnan(controller_->input_ref_.get().twist.linear.x));
  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_.size(), reference_interface_names_.size());
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isnan(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }
}

TEST_F(TricycleSteeringControllerSingleTractionTest, receive_message_and_publish_updated_status)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);

  // never received a valid command, linear velocity should have been reset
  EXPECT_EQ(msg.traction_command[0], 0.0);
  EXPECT_EQ(msg.steering_angle_command[0], 2.2);

  publish_commands();
  controller_->wait_for_commands(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // we test with open_loop=false, but steering angle was not updated (is zero) -> same commands
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_TRACTION_SINGLE_WHEEL].get_optional().value(),
    0.22222222222222224, COMMON_THRESHOLD);
  EXPECT_NEAR(
    controller_->command_interfaces_[CMD_SINGLE_TRACTION_STEER_WHEEL].get_optional().value(),
    1.4179821977774734, COMMON_THRESHOLD);

  subscribe_and_get_messages(msg);

  // we test with open_loop=false, but steering angle was not updated (is zero) -> same commands
  EXPECT_NEAR(msg.traction_command[0], 0.22222222222222224, COMMON_THRESHOLD);
  EXPECT_NEAR(msg.steering_angle_command[0], 1.4179821977774734, COMMON_THRESHOLD);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
