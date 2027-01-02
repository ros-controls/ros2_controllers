// Copyright 2025 ros2_control development team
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
 * Authors: Wiktor Bajor, Jakub Delicat
 */

#include <chrono>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include <rclcpp/node.hpp>
#include <rclcpp/wait_result_kind.hpp>
#include <rclcpp/wait_set.hpp>
#include "controller_interface/test_utils.hpp"
#include "gmock/gmock.h"
#include "gps_sensor_broadcaster/gps_sensor_broadcaster.hpp"
#include "gps_sensor_broadcaster/gps_sensor_broadcaster_parameters.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/version.h"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "ros2_control_test_assets/descriptions.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

using controller_interface::activate_succeeds;
using controller_interface::cleanup_succeeds;
using controller_interface::configure_succeeds;
using hardware_interface::LoanedStateInterface;
using lifecycle_msgs::msg::State;

namespace
{
constexpr uint16_t GPS_SERVICE = 1;
constexpr uint16_t COVARIANCE_TYPE_KNOWN = 3;
constexpr uint16_t COVARIANCE_TYPE_DIAGONAL_KNOWN = 2;

rclcpp::NodeOptions create_node_options_with_overriden_parameters(
  std::vector<rclcpp::Parameter> parameters)
{
  auto node_options = rclcpp::NodeOptions();
  node_options.parameter_overrides(parameters);
  return node_options;
}
}  // namespace

class GPSSensorBroadcasterTest : public ::testing::Test
{
public:
  GPSSensorBroadcasterTest() { rclcpp::init(0, nullptr); }

  ~GPSSensorBroadcasterTest()
  {
    gps_broadcaster_.reset(nullptr);
    rclcpp::shutdown();
  }

  void SetUp()
  {
    gps_broadcaster_ = std::make_unique<gps_sensor_broadcaster::GPSSensorBroadcaster>();

    gps_status_ = std::make_shared<hardware_interface::StateInterface>(sensor_name_, "status");
    std::ignore = gps_status_->set_value(sensor_values_[0]);
    gps_service_ = std::make_shared<hardware_interface::StateInterface>(sensor_name_, "service");
    std::ignore = gps_service_->set_value(sensor_values_[1]);
    gps_latitude_ = std::make_shared<hardware_interface::StateInterface>(sensor_name_, "latitude");
    std::ignore = gps_latitude_->set_value(sensor_values_[2]);
    gps_longitude_ =
      std::make_shared<hardware_interface::StateInterface>(sensor_name_, "longitude");
    std::ignore = gps_longitude_->set_value(sensor_values_[3]);
    gps_altitude_ = std::make_shared<hardware_interface::StateInterface>(sensor_name_, "altitude");
    std::ignore = gps_altitude_->set_value(sensor_values_[4]);
    latitude_covariance_ =
      std::make_shared<hardware_interface::StateInterface>(sensor_name_, "latitude_covariance");
    std::ignore = latitude_covariance_->set_value(sensor_values_[5]);
    longitude_covariance_ =
      std::make_shared<hardware_interface::StateInterface>(sensor_name_, "longitude_covariance");
    std::ignore = longitude_covariance_->set_value(sensor_values_[6]);
    altitude_covariance_ =
      std::make_shared<hardware_interface::StateInterface>(sensor_name_, "altitude_covariance");
    std::ignore = altitude_covariance_->set_value(sensor_values_[7]);
  }

  void TearDown() { gps_broadcaster_.reset(nullptr); }

  template <
    semantic_components::GPSSensorOption sensor_option =
      semantic_components::GPSSensorOption::WithoutCovariance>
  void setup_gps_broadcaster()
  {
    std::vector<LoanedStateInterface> state_ifs;
    state_ifs.emplace_back(gps_status_, nullptr);
    state_ifs.emplace_back(gps_service_, nullptr);
    state_ifs.emplace_back(gps_latitude_, nullptr);
    state_ifs.emplace_back(gps_longitude_, nullptr);
    state_ifs.emplace_back(gps_altitude_, nullptr);
    if constexpr (sensor_option == semantic_components::GPSSensorOption::WithCovariance)
    {
      state_ifs.emplace_back(latitude_covariance_, nullptr);
      state_ifs.emplace_back(longitude_covariance_, nullptr);
      state_ifs.emplace_back(altitude_covariance_, nullptr);
    }

    gps_broadcaster_->assign_interfaces({}, std::move(state_ifs));
  }

  sensor_msgs::msg::NavSatFix subscribe_and_get_message(
    const std::string & stage = "while active", const rclcpp::Time & update_time = rclcpp::Time{})
  {
    rclcpp::Node test_subscription_node("test_subscription_node");
    auto subscription = test_subscription_node.create_subscription<sensor_msgs::msg::NavSatFix>(
      "/test_gps_sensor_broadcaster/gps/fix", 10,
      [](const sensor_msgs::msg::NavSatFix::ConstSharedPtr) {});
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(subscription);
    rclcpp::MessageInfo msg_info;
    sensor_msgs::msg::NavSatFix gps_msg;
    for (size_t attempt = 0; attempt < 50; ++attempt)
    {
      gps_broadcaster_->update(update_time, rclcpp::Duration::from_seconds(0));
      if (
        wait_set.wait(std::chrono::milliseconds{20}).kind() == rclcpp::WaitResultKind::Ready &&
        subscription->take(gps_msg, msg_info))
      {
        return gps_msg;
      }
    }
    throw std::runtime_error(
      std::string("Timed out waiting for ") + subscription->get_topic_name() + " " + stage);
  }

  controller_interface::ControllerInterfaceParams create_ctrl_params(
    const rclcpp::NodeOptions & node_options, const std::string & robot_description = "")
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_gps_sensor_broadcaster";
    params.robot_description = robot_description;
    params.update_rate = 0;
    params.node_namespace = "";
    params.node_options = node_options;
    return params;
  }

protected:
  const rclcpp::Parameter sensor_name_param_ = rclcpp::Parameter("sensor_name", "gps_sensor");
  const std::string sensor_name_ = sensor_name_param_.get_value<std::string>();
  const rclcpp::Parameter frame_id_ = rclcpp::Parameter("frame_id", "gps_sensor_frame");
  const std::array<double, 8> sensor_values_ = {{1.0, 1.0, 1.1, 2.2, 3.3, 0.5, 0.7, 0.9}};
  hardware_interface::StateInterface::SharedPtr gps_status_;
  hardware_interface::StateInterface::SharedPtr gps_service_;
  hardware_interface::StateInterface::SharedPtr gps_latitude_;
  hardware_interface::StateInterface::SharedPtr gps_longitude_;
  hardware_interface::StateInterface::SharedPtr gps_altitude_;
  hardware_interface::StateInterface::SharedPtr latitude_covariance_;
  hardware_interface::StateInterface::SharedPtr longitude_covariance_;
  hardware_interface::StateInterface::SharedPtr altitude_covariance_;

  std::unique_ptr<gps_sensor_broadcaster::GPSSensorBroadcaster> gps_broadcaster_;
};

TEST_F(GPSSensorBroadcasterTest, whenNoParamsAreSetThenInitShouldFail)
{
  const auto result = gps_broadcaster_->init(create_ctrl_params(
    gps_broadcaster_->define_custom_node_options(), ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::ERROR);
}

TEST_F(GPSSensorBroadcasterTest, whenOnlySensorNameIsSetThenInitShouldFail)
{
  const auto node_options = create_node_options_with_overriden_parameters({sensor_name_param_});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::ERROR);
}

TEST_F(
  GPSSensorBroadcasterTest,
  whenAllRequiredArgumentsAreSetThenInitConfigureAndActivationShouldSucceed)
{
  const auto node_options =
    create_node_options_with_overriden_parameters({sensor_name_param_, frame_id_});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));

  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));
}

TEST_F(GPSSensorBroadcasterTest, frame_id_parameter_is_read_only)
{
#if RCLCPP_VERSION_MAJOR < 18
  GTEST_SKIP() << "This test targets rclcpp 18 or newer.";
#endif

  const auto node_options =
    create_node_options_with_overriden_parameters({sensor_name_param_, frame_id_});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);
  const auto node = gps_broadcaster_->get_node();
  EXPECT_TRUE(node->describe_parameter("frame_id").read_only);

  const auto expect_read_only = [&](const char * stage)
  {
    SCOPED_TRACE(stage);
    const auto set_result = node->set_parameter({"frame_id", stage});
    EXPECT_FALSE(set_result.successful);
    EXPECT_EQ(node->get_parameter("frame_id").as_string(), frame_id_.as_string());
  };

  expect_read_only("before_configure");
  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));
  expect_read_only("after_configure");
  setup_gps_broadcaster();
  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));
  const auto & frame = frame_id_.as_string();
  EXPECT_EQ(subscribe_and_get_message("before active write").header.frame_id, frame);
  expect_read_only("while_active");
  EXPECT_EQ(subscribe_and_get_message("after active write").header.frame_id, frame);

  ASSERT_TRUE(controller_interface::deactivate_succeeds(gps_broadcaster_));
  expect_read_only("after_deactivate");
  ASSERT_TRUE(controller_interface::cleanup_succeeds(gps_broadcaster_));
  expect_read_only("after_cleanup");
  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));
  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));
  expect_read_only("after_reactivation");
  EXPECT_EQ(subscribe_and_get_message("after reactivation").header.frame_id, frame);
}

TEST_F(GPSSensorBroadcasterTest, ConfigureCleanupConfigureSameInterfaces)
{
  const auto node_options = create_node_options_with_overriden_parameters(
    {sensor_name_param_, frame_id_, {"read_covariance_from_interface", true}});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));
  const auto cmd_if_names = gps_broadcaster_->command_interface_configuration().names;
  const auto state_if_names = gps_broadcaster_->state_interface_configuration().names;
  ASSERT_THAT(state_if_names, ::testing::SizeIs(8lu));

  ASSERT_TRUE(cleanup_succeeds(gps_broadcaster_));
  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));
  EXPECT_EQ(gps_broadcaster_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(gps_broadcaster_->state_interface_configuration().names, state_if_names);
}

TEST_F(
  GPSSensorBroadcasterTest, whenBroadcasterIsActiveShouldPublishNavSatMsgWithCovarianceSetToZero)
{
  const auto node_options =
    create_node_options_with_overriden_parameters({sensor_name_param_, frame_id_});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));

  setup_gps_broadcaster();

  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));

  const auto gps_msg = subscribe_and_get_message();
  EXPECT_EQ(gps_msg.header.frame_id, frame_id_.get_value<std::string>());
  EXPECT_EQ(gps_msg.status.status, sensor_values_[0]);
  EXPECT_EQ(gps_msg.status.service, sensor_values_[1]);
  EXPECT_EQ(gps_msg.latitude, sensor_values_[2]);
  EXPECT_EQ(gps_msg.longitude, sensor_values_[3]);
  EXPECT_EQ(gps_msg.altitude, sensor_values_[4]);

  const std::array<double, 9> expected_covariance = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  ASSERT_THAT(gps_msg.position_covariance, ::testing::ElementsAreArray(expected_covariance));
}

TEST_F(
  GPSSensorBroadcasterTest,
  whenBroadcasterIsActiveAndStaticCovarianceShouldPublishNavSatMsgWithStaticCovariance)
{
  const std::array<double, 9> static_covariance = {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
  const auto node_options = create_node_options_with_overriden_parameters(
    {sensor_name_param_,
     frame_id_,
     {"static_position_covariance",
      std::vector<double>{static_covariance.begin(), static_covariance.end()}}});
  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));

  setup_gps_broadcaster();

  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));

  const auto gps_msg = subscribe_and_get_message();
  EXPECT_EQ(gps_msg.header.frame_id, frame_id_.get_value<std::string>());
  EXPECT_EQ(gps_msg.status.status, sensor_values_[0]);
  EXPECT_EQ(gps_msg.status.service, sensor_values_[1]);
  EXPECT_EQ(gps_msg.latitude, sensor_values_[2]);
  EXPECT_EQ(gps_msg.longitude, sensor_values_[3]);
  EXPECT_EQ(gps_msg.altitude, sensor_values_[4]);

  ASSERT_THAT(gps_msg.position_covariance, ::testing::ElementsAreArray(static_covariance));
  ASSERT_THAT(gps_msg.position_covariance_type, COVARIANCE_TYPE_KNOWN);
}

TEST_F(
  GPSSensorBroadcasterTest,
  whenBroadcasterReadsCovarianceFormInterfaceThenValusesShouldBroadcastedInMsg)
{
  const auto node_options = create_node_options_with_overriden_parameters(
    {sensor_name_param_, frame_id_, {"read_covariance_from_interface", true}});

  const auto result = gps_broadcaster_->init(
    create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf));
  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));

  setup_gps_broadcaster<semantic_components::GPSSensorOption::WithCovariance>();

  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));

  const auto gps_msg = subscribe_and_get_message();
  EXPECT_EQ(gps_msg.header.frame_id, frame_id_.get_value<std::string>());
  EXPECT_EQ(gps_msg.status.status, sensor_values_[0]);
  EXPECT_EQ(gps_msg.status.service, sensor_values_[1]);
  EXPECT_EQ(gps_msg.latitude, sensor_values_[2]);
  EXPECT_EQ(gps_msg.longitude, sensor_values_[3]);
  EXPECT_EQ(gps_msg.altitude, sensor_values_[4]);

  const std::array<double, 9> expected_covariance = {
    {sensor_values_[5], 0.0, 0.0, 0.0, sensor_values_[6], 0.0, 0.0, 0.0, sensor_values_[7]}};
  ASSERT_THAT(gps_msg.position_covariance, ::testing::ElementsAreArray(expected_covariance));
  ASSERT_THAT(gps_msg.position_covariance_type, COVARIANCE_TYPE_DIAGONAL_KNOWN);
}

TEST_F(GPSSensorBroadcasterTest, update_time_should_stamp_published_message)
{
  const auto node_options =
    create_node_options_with_overriden_parameters({sensor_name_param_, frame_id_});
  ASSERT_EQ(
    gps_broadcaster_->init(
      create_ctrl_params(node_options, ros2_control_test_assets::minimal_robot_urdf)),
    controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(gps_broadcaster_));
  setup_gps_broadcaster();
  ASSERT_TRUE(activate_succeeds(gps_broadcaster_));

  const rclcpp::Time update_time(123, 456, RCL_ROS_TIME);
  const auto message = subscribe_and_get_message("while active", update_time);
  EXPECT_EQ(message.header.stamp.sec, 123);
  EXPECT_EQ(message.header.stamp.nanosec, 456u);
}
