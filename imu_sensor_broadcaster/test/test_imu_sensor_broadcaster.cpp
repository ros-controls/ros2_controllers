// Copyright 2021 PAL Robotics SL.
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

/*
 * Authors: Subhas Das, Denis Stogl, Victor Lopez, Christoph Froehlich
 */

#define _USE_MATH_DEFINES

#include "test_imu_sensor_broadcaster.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/utilities.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/convert.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "imu_sensor_broadcaster/imu_transform.hpp"

using hardware_interface::LoanedStateInterface;
using testing::IsEmpty;
using testing::SizeIs;

void IMUSensorBroadcasterTest::SetUpTestCase() {}

void IMUSensorBroadcasterTest::TearDownTestCase() {}

void IMUSensorBroadcasterTest::SetUp()
{
  // initialize controller
  imu_broadcaster_ = std::make_unique<FriendIMUSensorBroadcaster>();

  imu_orientation_x_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "orientation.x");
  std::ignore = imu_orientation_x_->set_value(sensor_values_[0]);
  imu_orientation_y_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "orientation.y");
  std::ignore = imu_orientation_y_->set_value(sensor_values_[1]);
  imu_orientation_z_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "orientation.z");
  std::ignore = imu_orientation_z_->set_value(sensor_values_[2]);
  imu_orientation_w_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "orientation.w");
  std::ignore = imu_orientation_w_->set_value(sensor_values_[3]);
  imu_angular_velocity_x_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "angular_velocity.x");
  std::ignore = imu_angular_velocity_x_->set_value(sensor_values_[4]);
  imu_angular_velocity_y_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "angular_velocity.y");
  std::ignore = imu_angular_velocity_y_->set_value(sensor_values_[5]);
  imu_angular_velocity_z_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "angular_velocity.z");
  std::ignore = imu_angular_velocity_z_->set_value(sensor_values_[6]);
  imu_linear_acceleration_x_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "linear_acceleration.x");
  std::ignore = imu_linear_acceleration_x_->set_value(sensor_values_[7]);
  imu_linear_acceleration_y_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "linear_acceleration.y");
  std::ignore = imu_linear_acceleration_y_->set_value(sensor_values_[8]);
  imu_linear_acceleration_z_ =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, "linear_acceleration.z");
  std::ignore = imu_linear_acceleration_z_->set_value(sensor_values_[9]);
}

void IMUSensorBroadcasterTest::TearDown() { imu_broadcaster_.reset(nullptr); }

void IMUSensorBroadcasterTest::SetUpIMUBroadcaster(
  const std::vector<rclcpp::Parameter> & parameters)
{
  auto node_options = imu_broadcaster_->define_custom_node_options();
  node_options.parameter_overrides(parameters);
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_imu_sensor_broadcaster";
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = node_options;
  const auto result = imu_broadcaster_->init(params);
  ASSERT_EQ(result, controller_interface::return_type::OK);

  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(imu_orientation_x_, nullptr);
  state_ifs.emplace_back(imu_orientation_y_, nullptr);
  state_ifs.emplace_back(imu_orientation_z_, nullptr);
  state_ifs.emplace_back(imu_orientation_w_, nullptr);
  state_ifs.emplace_back(imu_angular_velocity_x_, nullptr);
  state_ifs.emplace_back(imu_angular_velocity_y_, nullptr);
  state_ifs.emplace_back(imu_angular_velocity_z_, nullptr);
  state_ifs.emplace_back(imu_linear_acceleration_x_, nullptr);
  state_ifs.emplace_back(imu_linear_acceleration_y_, nullptr);
  state_ifs.emplace_back(imu_linear_acceleration_z_, nullptr);

  imu_broadcaster_->assign_interfaces({}, std::move(state_ifs));
}

void IMUSensorBroadcasterTest::subscribe_and_get_message(sensor_msgs::msg::Imu & imu_msg)
{
  // create a new subscriber
  sensor_msgs::msg::Imu::ConstSharedPtr received_msg;
  rclcpp::Node test_subscription_node("test_subscription_node");
  auto subs_callback = [&](const sensor_msgs::msg::Imu::ConstSharedPtr msg) { received_msg = msg; };
  auto subscription = test_subscription_node.create_subscription<sensor_msgs::msg::Imu>(
    "/test_imu_sensor_broadcaster/imu", 10, subs_callback);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(test_subscription_node.get_node_base_interface());

  // call update to publish the test value
  // since update doesn't guarantee a published message, republish until received
  int max_sub_check_loop_count = 5;  // max number of tries for pub/sub loop
  while (max_sub_check_loop_count--)
  {
    imu_broadcaster_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
    const auto timeout = std::chrono::milliseconds{5};
    const auto until = test_subscription_node.get_clock()->now() + timeout;
    while (!received_msg && test_subscription_node.get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
    // check if message has been received
    if (received_msg.get())
    {
      break;
    }
  }
  ASSERT_GE(max_sub_check_loop_count, 0) << "Test was unable to publish a message through "
                                            "controller/broadcaster update loop";
  ASSERT_TRUE(received_msg);

  // take message from subscription
  imu_msg = *received_msg;
}

TEST_F(IMUSensorBroadcasterTest, SensorName_Configure_Success)
{
  SetUpIMUBroadcaster();

  // set the 'sensor_name'
  imu_broadcaster_->get_node()->set_parameter({"sensor_name", sensor_name_});

  // set the 'frame_id'
  imu_broadcaster_->get_node()->set_parameter({"frame_id", frame_id_});

  // configure passed
  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));

  // check interface configuration
  auto cmd_if_conf = imu_broadcaster_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, IsEmpty());
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::NONE);
  auto state_if_conf = imu_broadcaster_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(10lu));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(IMUSensorBroadcasterTest, ConfigureCleanupConfigureSameInterfaces)
{
  SetUpIMUBroadcaster(
    {rclcpp::Parameter("sensor_name", sensor_name_), rclcpp::Parameter("frame_id", frame_id_)});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  const auto cmd_if_names = imu_broadcaster_->command_interface_configuration().names;
  const auto state_if_names = imu_broadcaster_->state_interface_configuration().names;
  ASSERT_THAT(state_if_names, SizeIs(10lu));
  ASSERT_THAT(imu_broadcaster_->export_state_interfaces(), SizeIs(10lu));

  ASSERT_TRUE(cleanup_succeeds(imu_broadcaster_));
  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  EXPECT_EQ(imu_broadcaster_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(imu_broadcaster_->state_interface_configuration().names, state_if_names);
  EXPECT_THAT(imu_broadcaster_->export_state_interfaces(), SizeIs(10lu));
}

TEST_F(IMUSensorBroadcasterTest, SensorName_Activate_Success)
{
  SetUpIMUBroadcaster();

  // set the params 'sensor_name' and 'frame_id'
  imu_broadcaster_->get_node()->set_parameter({"sensor_name", sensor_name_});
  imu_broadcaster_->get_node()->set_parameter({"frame_id", frame_id_});

  // configure and activate success
  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  // check interface configuration
  auto cmd_if_conf = imu_broadcaster_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, IsEmpty());
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::NONE);
  auto state_if_conf = imu_broadcaster_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(10lu));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  // deactivate passed
  ASSERT_TRUE(deactivate_succeeds(imu_broadcaster_));

  // check interface configuration
  cmd_if_conf = imu_broadcaster_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, IsEmpty());
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::NONE);
  state_if_conf = imu_broadcaster_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(10lu));  // did not change
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(IMUSensorBroadcasterTest, SensorName_Update_Success)
{
  SetUpIMUBroadcaster();

  // set the params 'sensor_name' and 'frame_id'
  imu_broadcaster_->get_node()->set_parameter({"sensor_name", sensor_name_});
  imu_broadcaster_->get_node()->set_parameter({"frame_id", frame_id_});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  ASSERT_EQ(
    imu_broadcaster_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(IMUSensorBroadcasterTest, SensorName_Publish_Success)
{
  SetUpIMUBroadcaster();

  // set the params 'sensor_name' and 'frame_id'
  imu_broadcaster_->get_node()->set_parameter({"sensor_name", sensor_name_});
  imu_broadcaster_->get_node()->set_parameter({"frame_id", frame_id_});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  sensor_msgs::msg::Imu imu_msg;
  subscribe_and_get_message(imu_msg);

  EXPECT_EQ(imu_msg.header.frame_id, frame_id_);
  EXPECT_EQ(imu_msg.orientation.x, sensor_values_[0]);
  EXPECT_EQ(imu_msg.orientation.y, sensor_values_[1]);
  EXPECT_EQ(imu_msg.orientation.z, sensor_values_[2]);
  EXPECT_EQ(imu_msg.orientation.w, sensor_values_[3]);
  EXPECT_EQ(imu_msg.angular_velocity.x, sensor_values_[4]);
  EXPECT_EQ(imu_msg.angular_velocity.y, sensor_values_[5]);
  EXPECT_EQ(imu_msg.angular_velocity.z, sensor_values_[6]);
  EXPECT_EQ(imu_msg.linear_acceleration.x, sensor_values_[7]);
  EXPECT_EQ(imu_msg.linear_acceleration.y, sensor_values_[8]);
  EXPECT_EQ(imu_msg.linear_acceleration.z, sensor_values_[9]);

  for (size_t i = 0; i < 9; ++i)
  {
    EXPECT_EQ(imu_msg.orientation_covariance[i], 0.0);
    EXPECT_EQ(imu_msg.angular_velocity_covariance[i], 0.0);
    EXPECT_EQ(imu_msg.linear_acceleration_covariance[i], 0.0);
  }
}

TEST_F(IMUSensorBroadcasterTest, SensorStatePublishTest_with_rotation_offset)
{
  SetUpIMUBroadcaster(
    {// set the params 'sensor_name' and 'frame_id'
     rclcpp::Parameter("sensor_name", sensor_name_), rclcpp::Parameter("frame_id", frame_id_),
     // use Q = ENU->NED transform, same as in test_imu_transform.cpp
     rclcpp::Parameter("rotation_offset.roll", M_PI),
     rclcpp::Parameter("rotation_offset.pitch", 0.),
     rclcpp::Parameter("rotation_offset.yaw", M_PI_2)});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  const auto exported_state_interfaces = imu_broadcaster_->export_state_interfaces();
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  sensor_msgs::msg::Imu imu_msg;
  subscribe_and_get_message(imu_msg);

  EXPECT_EQ(imu_msg.header.frame_id, frame_id_);

  // Transforming orientation means expressing the attitude of the new frame in the same world frame
  // (i.e. you have data in imu frame and want to ask what is the world-referenced orientation of
  // the base_link frame that is attached to this IMU). This is why the orientation change goes the
  // other way than the transform.
  tf2::Quaternion init(sensor_values_[0], sensor_values_[1], sensor_values_[2], sensor_values_[3]);
  tf2::Quaternion tf_quat;
  tf_quat.setRPY(M_PI, 0., M_PI_2);
  tf2::Quaternion rot;
  tf2::convert(imu_msg.orientation, rot);
  EXPECT_NEAR(0, rot.angleShortestPath(init * tf_quat.inverse()), 1e-6);
  EXPECT_NEAR(imu_msg.angular_velocity.x, sensor_values_[5], 1e-5);
  EXPECT_NEAR(imu_msg.angular_velocity.y, sensor_values_[4], 1e-5);
  EXPECT_NEAR(imu_msg.angular_velocity.z, -sensor_values_[6], 1e-5);
  EXPECT_NEAR(imu_msg.linear_acceleration.x, sensor_values_[8], 1e-5);
  EXPECT_NEAR(imu_msg.linear_acceleration.y, sensor_values_[7], 1e-5);
  EXPECT_NEAR(imu_msg.linear_acceleration.z, -sensor_values_[9], 1e-5);

  for (size_t i = 0; i < 9; ++i)
  {
    EXPECT_EQ(imu_msg.orientation_covariance[i], 0.0);
    EXPECT_EQ(imu_msg.angular_velocity_covariance[i], 0.0);
    EXPECT_EQ(imu_msg.linear_acceleration_covariance[i], 0.0);
  }

  // Check the exported state interfaces
  ASSERT_EQ(exported_state_interfaces.size(), 10u);
  const std::string controller_name = imu_broadcaster_->get_node()->get_name();
  ASSERT_EQ(
    exported_state_interfaces[0]->get_name(),
    controller_name + "/" + sensor_name_ + "/orientation.x");
  ASSERT_EQ(
    exported_state_interfaces[1]->get_name(),
    controller_name + "/" + sensor_name_ + "/orientation.y");
  ASSERT_EQ(
    exported_state_interfaces[2]->get_name(),
    controller_name + "/" + sensor_name_ + "/orientation.z");
  ASSERT_EQ(
    exported_state_interfaces[3]->get_name(),
    controller_name + "/" + sensor_name_ + "/orientation.w");
  ASSERT_EQ(
    exported_state_interfaces[4]->get_name(),
    controller_name + "/" + sensor_name_ + "/angular_velocity.x");
  ASSERT_EQ(
    exported_state_interfaces[5]->get_name(),
    controller_name + "/" + sensor_name_ + "/angular_velocity.y");
  ASSERT_EQ(
    exported_state_interfaces[6]->get_name(),
    controller_name + "/" + sensor_name_ + "/angular_velocity.z");
  ASSERT_EQ(
    exported_state_interfaces[7]->get_name(),
    controller_name + "/" + sensor_name_ + "/linear_acceleration.x");
  ASSERT_EQ(
    exported_state_interfaces[8]->get_name(),
    controller_name + "/" + sensor_name_ + "/linear_acceleration.y");
  ASSERT_EQ(
    exported_state_interfaces[9]->get_name(),
    controller_name + "/" + sensor_name_ + "/linear_acceleration.z");
  ASSERT_EQ(exported_state_interfaces[0]->get_interface_name(), "orientation.x");
  ASSERT_EQ(exported_state_interfaces[1]->get_interface_name(), "orientation.y");
  ASSERT_EQ(exported_state_interfaces[2]->get_interface_name(), "orientation.z");
  ASSERT_EQ(exported_state_interfaces[3]->get_interface_name(), "orientation.w");
  ASSERT_EQ(exported_state_interfaces[4]->get_interface_name(), "angular_velocity.x");
  ASSERT_EQ(exported_state_interfaces[5]->get_interface_name(), "angular_velocity.y");
  ASSERT_EQ(exported_state_interfaces[6]->get_interface_name(), "angular_velocity.z");
  ASSERT_EQ(exported_state_interfaces[7]->get_interface_name(), "linear_acceleration.x");
  ASSERT_EQ(exported_state_interfaces[8]->get_interface_name(), "linear_acceleration.y");
  ASSERT_EQ(exported_state_interfaces[9]->get_interface_name(), "linear_acceleration.z");

  EXPECT_NEAR(imu_msg.orientation.x, exported_state_interfaces[0]->get_optional().value(), 1e-5);
  EXPECT_NEAR(imu_msg.orientation.y, exported_state_interfaces[1]->get_optional().value(), 1e-5);
  EXPECT_NEAR(imu_msg.orientation.z, exported_state_interfaces[2]->get_optional().value(), 1e-5);
  EXPECT_NEAR(imu_msg.orientation.w, exported_state_interfaces[3]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.angular_velocity.x, exported_state_interfaces[4]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.angular_velocity.y, exported_state_interfaces[5]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.angular_velocity.z, exported_state_interfaces[6]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.linear_acceleration.x, exported_state_interfaces[7]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.linear_acceleration.y, exported_state_interfaces[8]->get_optional().value(), 1e-5);
  EXPECT_NEAR(
    imu_msg.linear_acceleration.z, exported_state_interfaces[9]->get_optional().value(), 1e-5);
}

TEST_F(IMUSensorBroadcasterTest, StaticCovariancesStayConstantWithRotationOffset)
{
  // different variances of x, y and z in the frame of the sensor
  const std::vector<double> static_covariance = {0.01, 0., 0., 0., 0.04, 0., 0., 0., 0.09};
  SetUpIMUBroadcaster(
    {rclcpp::Parameter("sensor_name", sensor_name_), rclcpp::Parameter("frame_id", frame_id_),
     rclcpp::Parameter("rotation_offset.yaw", M_PI_2),
     rclcpp::Parameter("static_covariance_orientation", static_covariance),
     rclcpp::Parameter("static_covariance_angular_velocity", static_covariance),
     rclcpp::Parameter("static_covariance_linear_acceleration", static_covariance)});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  // a yaw of 90 degrees swaps the variances of x and y
  const std::array<double, 9> rotated_covariance = {{0.04, 0., 0., 0., 0.01, 0., 0., 0., 0.09}};
  for (int cycle = 1; cycle <= 3; ++cycle)
  {
    SCOPED_TRACE("update cycle " + std::to_string(cycle));
    ASSERT_EQ(
      imu_broadcaster_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);

    const auto & message = imu_broadcaster_->state_message_;
    EXPECT_EQ(message.header.frame_id, frame_id_);
    for (size_t i = 0; i < 9; ++i)
    {
      // the orientation covariance refers to the fixed world frame and is not rotated
      EXPECT_EQ(message.orientation_covariance[i], static_covariance[i]);
      EXPECT_NEAR(message.angular_velocity_covariance[i], rotated_covariance[i], 1e-9);
      EXPECT_NEAR(message.linear_acceleration_covariance[i], rotated_covariance[i], 1e-9);
    }
  }
}

TEST_F(IMUSensorBroadcasterTest, ExportedStateInterfacesTrackUpdates)
{
  SetUpIMUBroadcaster();
  imu_broadcaster_->get_node()->set_parameter({"sensor_name", sensor_name_});
  imu_broadcaster_->get_node()->set_parameter({"frame_id", frame_id_});

  ASSERT_TRUE(configure_succeeds(imu_broadcaster_));
  const auto exported_state_interfaces = imu_broadcaster_->export_state_interfaces();
  ASSERT_THAT(exported_state_interfaces, SizeIs(10u));
  ASSERT_TRUE(activate_succeeds(imu_broadcaster_));

  const std::array<hardware_interface::StateInterface::SharedPtr, 10> input_interfaces = {
    {imu_orientation_x_, imu_orientation_y_, imu_orientation_z_, imu_orientation_w_,
     imu_angular_velocity_x_, imu_angular_velocity_y_, imu_angular_velocity_z_,
     imu_linear_acceleration_x_, imu_linear_acceleration_y_, imu_linear_acceleration_z_}};

  const auto expect_values =
    [&](const sensor_msgs::msg::Imu & msg, const std::array<double, 10> & expected)
  {
    const std::array<double, 10> published = {
      {msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w,
       msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
       msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z}};
    for (size_t i = 0; i < expected.size(); ++i)
    {
      EXPECT_DOUBLE_EQ(published[i], expected[i]);
      const auto exported = exported_state_interfaces[i]->get_optional();
      ASSERT_TRUE(exported.has_value());
      EXPECT_DOUBLE_EQ(exported.value(), expected[i]);
    }
  };

  sensor_msgs::msg::Imu first_msg;
  subscribe_and_get_message(first_msg);
  expect_values(first_msg, sensor_values_);

  const std::array<double, 10> second_values = {
    {-0.11, -0.22, -0.33, 0.88, 11.1, 12.2, 13.3, 14.4, 15.5, 16.6}};
  for (size_t i = 0; i < second_values.size(); ++i)
  {
    std::ignore = input_interfaces[i]->set_value(second_values[i]);
  }

  sensor_msgs::msg::Imu second_msg;
  subscribe_and_get_message(second_msg);
  expect_values(second_msg, second_values);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
