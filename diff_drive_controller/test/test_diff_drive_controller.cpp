// Copyright 2020 PAL Robotics SL.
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

#include <gmock/gmock.h>

#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "controller_interface/test_utils.hpp"
#include "diff_drive_controller/diff_drive_controller.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors.hpp"

using controller_interface::activate_succeeds;
using controller_interface::cleanup_succeeds;
using controller_interface::configure_succeeds;
using controller_interface::deactivate_succeeds;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::LoanedCommandInterface;
using hardware_interface::LoanedStateInterface;
using lifecycle_msgs::msg::State;
using testing::SizeIs;

namespace
{
const std::vector<std::string> left_wheel_names = {"left_wheel_joint"};
const std::vector<std::string> right_wheel_names = {"right_wheel_joint"};
}  // namespace

class TestableDiffDriveController : public diff_drive_controller::DiffDriveController
{
public:
  using DiffDriveController::DiffDriveController;
  using DiffDriveController::left_wheel_max_velocity_;
  using DiffDriveController::odometry_;
  using DiffDriveController::ordered_exported_reference_interfaces_;
  using DiffDriveController::previous_two_commands_;
  using DiffDriveController::right_wheel_max_velocity_;

  /**
   * @brief wait_for_twist block until a new twist is received.
   * Requires that the executor is not spinned elsewhere between the
   *  message publication and the call to this function
   */
  void wait_for_twist(
    rclcpp::Executor & executor,
    const std::chrono::milliseconds & timeout = std::chrono::milliseconds(500))
  {
    auto until = get_node()->get_clock()->now() + timeout;
    while (get_node()->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
  }

  /**
   * @brief Used to get the real_time_odometry_publisher to verify its contents
   *
   * @return Copy of realtime_odometry_publisher_ object
   */
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
  get_rt_odom_publisher()
  {
    return realtime_odometry_publisher_;
  }
  // Declare these tests as friends so we can access odometry_message_
  FRIEND_TEST(TestDiffDriveController, configure_succeeds_tf_prefix_no_namespace);
  FRIEND_TEST(TestDiffDriveController, configure_succeeds_tf_blank_prefix_no_namespace);
  FRIEND_TEST(TestDiffDriveController, configure_succeeds_tf_prefix_set_namespace);
  FRIEND_TEST(TestDiffDriveController, configure_succeeds_tf_tilde_prefix_set_namespace);
  FRIEND_TEST(TestDiffDriveController, chainable_controller_unchained_mode);
  FRIEND_TEST(TestDiffDriveController, chainable_controller_chained_mode);
  FRIEND_TEST(TestDiffDriveController, deactivate_then_activate);
};

class TestDiffDriveController : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // use the name of the test as the controller name (i.e, the node name) to be able to set
    // parameters from yaml for each test
    controller_name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    controller_ = std::make_unique<TestableDiffDriveController>();

    pub_node = std::make_shared<rclcpp::Node>("velocity_publisher");
    velocity_publisher = pub_node->create_publisher<geometry_msgs::msg::TwistStamped>(
      controller_name + "/cmd_vel", rclcpp::SystemDefaultsQoS());

    left_wheel_pos_state_ =
      std::make_shared<hardware_interface::StateInterface>(left_wheel_names[0], HW_IF_POSITION);
    std::ignore = left_wheel_pos_state_->set_value(position_values_[0]);
    right_wheel_pos_state_ =
      std::make_shared<hardware_interface::StateInterface>(right_wheel_names[0], HW_IF_POSITION);
    std::ignore = right_wheel_pos_state_->set_value(position_values_[1]);
    left_wheel_vel_state_ =
      std::make_shared<hardware_interface::StateInterface>(left_wheel_names[0], HW_IF_VELOCITY);
    std::ignore = left_wheel_vel_state_->set_value(velocity_values_[0]);
    right_wheel_vel_state_ =
      std::make_shared<hardware_interface::StateInterface>(right_wheel_names[0], HW_IF_VELOCITY);
    std::ignore = right_wheel_vel_state_->set_value(velocity_values_[1]);
    left_wheel_vel_cmd_ =
      std::make_shared<hardware_interface::CommandInterface>(left_wheel_names[0], HW_IF_VELOCITY);
    std::ignore = left_wheel_vel_cmd_->set_value(velocity_values_[0]);
    right_wheel_vel_cmd_ =
      std::make_shared<hardware_interface::CommandInterface>(right_wheel_names[0], HW_IF_VELOCITY);
    std::ignore = right_wheel_vel_cmd_->set_value(velocity_values_[1]);
  }

  void TearDown() override
  {
    // Reset the controller before the fixture is destroyed to ensure the controller's
    // shutdown transition (which clears loaned interfaces) runs while the underlying
    // StateInterface/CommandInterface objects are still alive. LoanedStateInterface stores
    // a const reference (not a shared_ptr), so destruction order matters.
    controller_.reset();
  }

  static void TearDownTestCase() { rclcpp::shutdown(); }

  /// Publish velocity msgs
  /**
   *  linear - magnitude of the linear command in the geometry_msgs::twist message
   *  angular - the magnitude of the angular command in geometry_msgs::twist message
   */
  void publish(double linear, double angular)
  {
    publish_timestamped(linear, angular, pub_node->get_clock()->now());
  }

  void publish_timestamped(double linear, double angular, rclcpp::Time timestamp)
  {
    int wait_count = 0;
    auto topic = velocity_publisher->get_topic_name();
    while (pub_node->count_subscribers(topic) == 0)
    {
      if (wait_count >= 5)
      {
        auto error_msg = std::string("publishing to ") + topic + " but no node subscribes to it";
        throw std::runtime_error(error_msg);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      ++wait_count;
    }

    geometry_msgs::msg::TwistStamped velocity_message;
    velocity_message.header.stamp = timestamp;
    velocity_message.twist.linear.x = linear;
    velocity_message.twist.angular.z = angular;
    velocity_publisher->publish(velocity_message);
  }

  /// \brief wait for the subscriber and publisher to completely setup
  void waitForSetup(rclcpp::Executor & executor)
  {
    constexpr std::chrono::seconds TIMEOUT{2};
    auto clock = pub_node->get_clock();
    auto start = clock->now();
    while (velocity_publisher->get_subscription_count() <= 0)
    {
      if ((clock->now() - start) > TIMEOUT)
      {
        FAIL();
      }
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
  }

  void assignResourcesPosFeedback()
  {
    std::vector<LoanedStateInterface> state_ifs;
    state_ifs.emplace_back(left_wheel_pos_state_, nullptr);
    state_ifs.emplace_back(right_wheel_pos_state_, nullptr);

    std::vector<LoanedCommandInterface> command_ifs;
    command_ifs.emplace_back(left_wheel_vel_cmd_, nullptr);
    command_ifs.emplace_back(right_wheel_vel_cmd_, nullptr);

    controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
    controller_->export_reference_interfaces();
  }

  void assignResourcesVelFeedback()
  {
    std::vector<LoanedStateInterface> state_ifs;
    state_ifs.emplace_back(left_wheel_vel_state_, nullptr);
    state_ifs.emplace_back(right_wheel_vel_state_, nullptr);

    std::vector<LoanedCommandInterface> command_ifs;
    command_ifs.emplace_back(left_wheel_vel_cmd_, nullptr);
    command_ifs.emplace_back(right_wheel_vel_cmd_, nullptr);

    controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
    controller_->export_reference_interfaces();
  }

  void assignResourcesNoFeedback()
  {
    std::vector<LoanedCommandInterface> command_ifs;
    command_ifs.emplace_back(left_wheel_vel_cmd_, nullptr);
    command_ifs.emplace_back(right_wheel_vel_cmd_, nullptr);

    controller_->assign_interfaces(std::move(command_ifs), {});
    controller_->export_reference_interfaces();
  }

  controller_interface::return_type InitController(
    const std::vector<std::string> left_wheel_joints_init = left_wheel_names,
    const std::vector<std::string> right_wheel_joints_init = right_wheel_names,
    const std::vector<rclcpp::Parameter> & parameters = {}, const std::string ns = "",
    const std::unordered_map<std::string, joint_limits::JointLimits> & limits = {})
  {
    auto node_options = rclcpp::NodeOptions();
    std::vector<rclcpp::Parameter> parameter_overrides;

    parameter_overrides.push_back(
      rclcpp::Parameter("left_wheel_names", rclcpp::ParameterValue(left_wheel_joints_init)));
    parameter_overrides.push_back(
      rclcpp::Parameter("right_wheel_names", rclcpp::ParameterValue(right_wheel_joints_init)));
    // default parameters
    parameter_overrides.push_back(
      rclcpp::Parameter("wheel_separation", rclcpp::ParameterValue(1.0)));
    parameter_overrides.push_back(rclcpp::Parameter("wheel_radius", rclcpp::ParameterValue(0.1)));

    parameter_overrides.insert(parameter_overrides.end(), parameters.begin(), parameters.end());
    node_options.parameter_overrides(parameter_overrides);
    controller_interface::ControllerInterfaceParams params;
    params.hard_joint_limits = limits;
    params.controller_name = controller_name;
    params.robot_description = urdf_;
    params.update_rate = 0;
    params.node_namespace = ns;
    params.node_options = node_options;
    return controller_->init(params);
  }

  static joint_limits::JointLimits velocity_limit(double value)
  {
    joint_limits::JointLimits limit;
    limit.has_velocity_limits = true;
    limit.max_velocity = value;
    return limit;
  }

  void start_wheel_test(
    const std::unordered_map<std::string, joint_limits::JointLimits> & limits,
    std::vector<rclcpp::Parameter> params = {}, bool enable = true)
  {
    params.emplace_back("open_loop", true);
    params.emplace_back("wheel_separation", 0.5);
    if (enable)
    {
      params.emplace_back("enable_wheel_velocity_scaling", true);
    }
    ASSERT_EQ(
      InitController(left_wheel_names, right_wheel_names, params, "", limits),
      controller_interface::return_type::OK);
    ASSERT_TRUE(controller_->set_chained_mode(true));
    ASSERT_TRUE(configure_succeeds(controller_));
    assignResourcesNoFeedback();
    ASSERT_TRUE(activate_succeeds(controller_));
  }

  void check_wheels(double linear, double angular, double left, double right, double dt = 0.1)
  {
    const auto & refs = controller_->ordered_exported_reference_interfaces_;
    ASSERT_EQ(refs.size(), 2u);
    ASSERT_TRUE(refs[0]->set_value(linear));
    ASSERT_TRUE(refs[1]->set_value(angular));
    ASSERT_EQ(
      controller_->update(controller_->get_node()->now(), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(left_wheel_vel_cmd_->get_optional().value(), left, 1e-9);
    EXPECT_NEAR(right_wheel_vel_cmd_->get_optional().value(), right, 1e-9);
  }

  std::string controller_name;
  std::unique_ptr<TestableDiffDriveController> controller_;

  std::vector<double> position_values_ = {0.1, 0.2};
  const std::vector<double> velocity_values_ = {0.01, 0.02};

  hardware_interface::StateInterface::SharedPtr left_wheel_pos_state_;
  hardware_interface::StateInterface::SharedPtr right_wheel_pos_state_;
  hardware_interface::StateInterface::SharedPtr left_wheel_vel_state_;
  hardware_interface::StateInterface::SharedPtr right_wheel_vel_state_;
  hardware_interface::CommandInterface::SharedPtr left_wheel_vel_cmd_;
  hardware_interface::CommandInterface::SharedPtr right_wheel_vel_cmd_;

  rclcpp::Node::SharedPtr pub_node;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher;

  const std::string urdf_ = "";
};

TEST_F(TestDiffDriveController, init_fails_without_parameters)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = controller_name;
  params.robot_description = urdf_;
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();
  const auto ret = controller_->init(params);
  ASSERT_EQ(ret, controller_interface::return_type::ERROR);
}

TEST_F(TestDiffDriveController, init_fails_with_only_left_or_only_right_side_defined)
{
  ASSERT_EQ(InitController(left_wheel_names, {}), controller_interface::return_type::ERROR);

  ASSERT_EQ(InitController({}, right_wheel_names), controller_interface::return_type::ERROR);
}

TEST_F(TestDiffDriveController, configure_fails_with_mismatching_wheel_side_size)
{
  ASSERT_EQ(
    InitController(left_wheel_names, {right_wheel_names[0], "extra_wheel"}),
    controller_interface::return_type::OK);

  ASSERT_FALSE(configure_succeeds(controller_));
}

TEST_F(
  TestDiffDriveController,
  command_and_state_interface_configuration_succeeds_when_wheels_are_specified)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(left_wheel_names.size() + right_wheel_names.size()));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(left_wheel_names.size() + right_wheel_names.size()));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(
  TestDiffDriveController,
  command_and_state_interface_configuration_succeeds_when_wheels_and_open_loop_are_specified)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(0));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::NONE);
  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(left_wheel_names.size() + right_wheel_names.size()));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(TestDiffDriveController, configure_cleanup_configure_same_interfaces)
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

TEST_F(TestDiffDriveController, configure_succeeds_tf_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  // frame_prefix is not blank so should be prepended to the frame id's
  ASSERT_EQ(controller_->odometry_message_.header.frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(controller_->odometry_message_.child_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(TestDiffDriveController, configure_succeeds_tf_blank_prefix_no_namespace)
{
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "";

  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  // frame_prefix is blank so nothing added to the frame id's
  ASSERT_EQ(controller_->odometry_message_.header.frame_id, odom_id);
  ASSERT_EQ(controller_->odometry_message_.child_frame_id, base_link_id);
}

TEST_F(TestDiffDriveController, configure_succeeds_tf_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";

  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "test_prefix";

  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))},
      test_namespace),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  // frame_prefix is not blank so should be prepended to the frame id's instead of the namespace
  ASSERT_EQ(controller_->odometry_message_.header.frame_id, frame_prefix + "/" + odom_id);
  ASSERT_EQ(controller_->odometry_message_.child_frame_id, frame_prefix + "/" + base_link_id);
}

TEST_F(TestDiffDriveController, configure_succeeds_tf_tilde_prefix_set_namespace)
{
  std::string test_namespace = "/test_namespace";
  std::string odom_id = "odom";
  std::string base_link_id = "base_link";
  std::string frame_prefix = "~";

  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("tf_frame_prefix_enable", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(frame_prefix)),
       rclcpp::Parameter("odom_frame_id", rclcpp::ParameterValue(odom_id)),
       rclcpp::Parameter("base_frame_id", rclcpp::ParameterValue(base_link_id))},
      test_namespace),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  // frame_prefix has tilde (~) character so node namespace should be prepended to the frame id's
  std::string ns_prefix = test_namespace.erase(0, 1) + "/";
  ASSERT_EQ(controller_->odometry_message_.header.frame_id, ns_prefix + odom_id);
  ASSERT_EQ(controller_->odometry_message_.child_frame_id, ns_prefix + base_link_id);
}

TEST_F(TestDiffDriveController, activate_fails_without_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  ASSERT_THROW(activate_succeeds(controller_), std::runtime_error);
}

TEST_F(TestDiffDriveController, activate_succeeds_with_pos_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  // We implicitly test that by default position feedback is required
  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(TestDiffDriveController, activate_succeeds_with_vel_resources_assigned)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(false))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesVelFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(TestDiffDriveController, activate_succeeds_with_open_loop_assigned)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));
  assignResourcesNoFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(TestDiffDriveController, test_speed_limiter)
{
  // If you send a linear velocity command without acceleration limits,
  // then the wheel velocity command (rotations/s) will be:
  // ideal_wheel_velocity_command (rotations/s) = linear_velocity_command (m/s) / wheel_radius (m).
  // (The velocity command looks like a step function).
  // However, if there are acceleration limits, then the actual wheel velocity command
  // should always be less than the ideal velocity, and should only become
  // equal at time = linear_velocity_command (m/s) / acceleration_limit (m/s^2)

  const double max_acceleration = 2.0;
  const double max_deceleration = -4.0;
  const double max_acceleration_reverse = -8.0;
  const double max_deceleration_reverse = 10.0;
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {
        rclcpp::Parameter("linear.x.max_acceleration", rclcpp::ParameterValue(max_acceleration)),
        rclcpp::Parameter("linear.x.max_deceleration", rclcpp::ParameterValue(max_deceleration)),
        rclcpp::Parameter(
          "linear.x.max_acceleration_reverse", rclcpp::ParameterValue(max_acceleration_reverse)),
        rclcpp::Parameter(
          "linear.x.max_deceleration_reverse", rclcpp::ParameterValue(max_deceleration_reverse)),
      }),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // send msg
  publish(0.0, 0.0);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  // wait for the speed limiter to fill the queue
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(0.0, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(0.0, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
  }

  const double dt = 0.001;
  const double wheel_radius = 0.1;

  // we send four steps of acceleration, deceleration, reverse acceleration and reverse deceleration
  {
    const double linear = 1.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);

    const double time_acc = linear / max_acceleration;
    for (int i = 0; i < floor(time_acc / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_GT(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
      EXPECT_GT(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);

    // wait for the speed limiter to fill the queue
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_EQ(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value());
      EXPECT_EQ(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value());
    }
  }

  {
    const double linear = 0.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);

    const double time_acc = -1.0 / max_deceleration;
    for (int i = 0; i < floor(time_acc / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_LT(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
      EXPECT_LT(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);

    // wait for the speed limiter to fill the queue
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
      EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    }
  }

  {
    const double linear = -1.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);

    const double time_acc = -1.0 / max_acceleration_reverse;
    for (int i = 0; i < floor(time_acc / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_LT(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
      EXPECT_LT(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);

    // wait for the speed limiter to fill the queue
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
      EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    }
  }

  {
    const double linear = 0.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);

    const double time_acc = 1.0 / max_deceleration_reverse;
    for (int i = 0; i < floor(time_acc / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      EXPECT_GT(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
      EXPECT_GT(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value())
        << "at t: " << i * dt
        << "s, but this angular velocity should only be achieved at t: " << time_acc;
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);

    // wait for the speed limiter to fill the queue
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
      EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    }
  }
}

TEST_F(TestDiffDriveController, test_speed_limiter_runtime_update)
{
  // If you send a linear velocity command without acceleration limits,
  // then the wheel velocity command (rotations/s) will be:
  // ideal_wheel_velocity_command (rotations/s) = linear_velocity_command (m/s) / wheel_radius (m).
  // (The velocity command looks like a step function).
  // However, if there are acceleration limits, then the actual wheel velocity command
  // should always be less than the ideal velocity, and should only become
  // equal at time = linear_velocity_command (m/s) / acceleration_limit (m/s^2).
  // This test verifies that parameters can be updated at runtime.
  const double max_acceleration_1 = 2.0;
  const double max_acceleration_2 = 5.0;
  const double max_deceleration = -4.0;
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {
        rclcpp::Parameter("linear.x.max_acceleration", rclcpp::ParameterValue(max_acceleration_1)),
        rclcpp::Parameter("linear.x.max_deceleration", rclcpp::ParameterValue(max_deceleration)),
      }),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  auto wait_for_limiter = [&](double expected_vel)
  {
    for (int i = 0; i < 3; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
        controller_interface::return_type::OK);
      EXPECT_NEAR(expected_vel, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
      EXPECT_NEAR(expected_vel, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    }
  };

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // send msg
  publish(0.0, 0.0);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);
  // wait for the speed limiter to fill the queue
  wait_for_limiter(0.0);

  const double dt = 0.001;
  const double wheel_radius = 0.1;
  // Phase 1: accelerate with max_acceleration = 2.0
  {
    const double linear = 1.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);
    const double time_acc = linear / max_acceleration_1;
    for (int i = 0; i < floor(time_acc / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(linear / wheel_radius);
  }
  // Stop the robot
  {
    const double linear = 0.0;
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);
    const double time_dec = 1.0 / std::abs(max_deceleration);
    for (int i = 0; i < floor(time_dec / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(0.0);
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
    // send msg
    publish(linear, 0.0);
    // wait for msg is be published to the system
    controller_->wait_for_twist(executor);
    const double time_acc_1 = linear / max_acceleration_1;
    const double time_acc_2 = linear / max_acceleration_2;
    // With higher acceleration, should reach target faster
    ASSERT_LT(time_acc_2, time_acc_1);
    for (int i = 0; i < floor(time_acc_2 / dt) - 1; ++i)
    {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
      controller_interface::return_type::OK);
    EXPECT_NEAR(linear / wheel_radius, left_wheel_vel_cmd_->get_optional().value(), 1e-3);
    EXPECT_NEAR(linear / wheel_radius, right_wheel_vel_cmd_->get_optional().value(), 1e-3);
    // wait for the speed limiter to fill the queue
    wait_for_limiter(linear / wheel_radius);
  }
}

TEST_F(TestDiffDriveController, activate_fails_with_wrong_resources_assigned_1)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(false))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_THROW(activate_succeeds(controller_), std::runtime_error);
}

TEST_F(TestDiffDriveController, activate_fails_with_wrong_resources_assigned_2)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesVelFeedback();

  ASSERT_THROW(activate_succeeds(controller_), std::runtime_error);
}

TEST_F(TestDiffDriveController, activate_silently_ignores_with_unnecessary_resources_assigned_1)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(false))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));
  assignResourcesPosFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(TestDiffDriveController, activate_silently_ignores_with_unnecessary_resources_assigned_2)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("position_feedback", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));
  assignResourcesVelFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(TestDiffDriveController, deactivate_halt_retries_until_command_interface_is_free)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 0.1)}),
    controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));
  assignResourcesPosFeedback();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(left_wheel_vel_cmd_->set_value(1.0));

  // Hold the lock longer than the default number of set_value() tries takes,
  // halting must not give up and leave the wheel moving.
  std::unique_lock<std::shared_mutex> lock(left_wheel_vel_cmd_->get_mutex());
  std::thread deactivate_thread([this]() { EXPECT_TRUE(deactivate_succeeds(controller_)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  lock.unlock();
  deactivate_thread.join();

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value());
}

TEST_F(TestDiffDriveController, cleanup)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 0.1)}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // send msg
  const double linear = 1.0;
  const double angular = 1.0;
  publish(linear, angular);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // should be moving
  EXPECT_LT(0.0, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_LT(0.0, right_wheel_vel_cmd_->get_optional().value());

  ASSERT_TRUE(deactivate_succeeds(controller_));

  // should be stopped
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";

  ASSERT_TRUE(cleanup_succeeds(controller_));

  // should be stopped
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value());

  executor.cancel();
}

TEST_F(TestDiffDriveController, correct_initialization_using_parameters)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  EXPECT_EQ(0.01, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(0.02, right_wheel_vel_cmd_->get_optional().value());

  ASSERT_TRUE(activate_succeeds(controller_));

  // send msg
  const double linear = 1.0;
  const double angular = 0.0;
  publish(linear, angular);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(1.0, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(1.0, right_wheel_vel_cmd_->get_optional().value());

  // deactivated
  // wait so controller process the second point when deactivated
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels are halted on deactivate()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels are halted on deactivate()";

  // cleanup
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value());

  ASSERT_TRUE(configure_succeeds(controller_));

  executor.cancel();
}

// When not in chained mode, we want to test that
// 1. The controller is configurable and all lifecycle functions work properly
// 2. command_interfaces are set to 0.0 when cmd_vel_timeout_ is exceeded and on deactivation
// 3. command_interfaces are set to correct command values the command messages are not timed-out.
// In particular, make sure that the command_interface is not set to NaN right when it starts up.
TEST_F(TestDiffDriveController, chainable_controller_unchained_mode)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->is_chainable());
  ASSERT_TRUE(controller_->set_chained_mode(false));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  // (Note: ordered_exported_reference_interfaces_ is protected, but this is
  // a FRIEND_TEST so we can use it)
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  // But NaNs should not propagate to command interfaces
  // (these are set to 0.1 and 0.2 in InitController)
  ASSERT_FALSE(std::isnan(left_wheel_vel_cmd_->get_optional().value()));
  ASSERT_FALSE(std::isnan(right_wheel_vel_cmd_->get_optional().value()));

  // Check that a late command message causes the command interfaces to be set to 0.0
  const double linear = 1.0;
  publish(linear, 0.0);

  // delay enough time to trigger the timeout (cmd_vel_timeout_ = 0.5s)
  controller_->wait_for_twist(executor);
  std::this_thread::sleep_for(std::chrono::milliseconds(501));

  ASSERT_EQ(
    controller_->update(pub_node->get_clock()->now(), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should halt if command message is older than cmd_vel_timeout";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should halt if command message is older than cmd_vel_timeout";

  // Now check that a timely published command message sets the command interfaces to the correct
  // values
  publish(linear, 0.0);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value());

  // Now check that the command interfaces are set to 0.0 on deactivation
  // (despite calls to update())
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";

  // cleanup
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on cleanup()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on cleanup()";

  ASSERT_TRUE(configure_succeeds(controller_));

  executor.cancel();
}

// When in chained mode, we want to test that
// 1. The controller is configurable and all lifecycle functions work properly
// 2. command_interfaces are set to 0.0 on deactivation
// 3. command_interfaces are set to correct command values (not set to NaN right when it starts up)
TEST_F(TestDiffDriveController, chainable_controller_chained_mode)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->is_chainable());
  ASSERT_TRUE(controller_->set_chained_mode(true));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  // But NaNs should not propagate to command interfaces
  // (these are set to 0.1 and 0.2 in InitController)
  ASSERT_FALSE(std::isnan(left_wheel_vel_cmd_->get_optional().value()));
  ASSERT_FALSE(std::isnan(right_wheel_vel_cmd_->get_optional().value()));

  // Imitate preceding controllers by setting ordered_exported_reference_interfaces_
  // (Note: ordered_exported_reference_interfaces_ is protected, but this is
  // a FRIEND_TEST so we can use it)
  const double linear = 3.0;
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(linear));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(0.0));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value());

  // Now check that the command interfaces are set to 0.0 on deactivation
  // (despite calls to update())
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";

  // cleanup
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on cleanup()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on cleanup()";

  ASSERT_TRUE(configure_succeeds(controller_));

  executor.cancel();
}

TEST_F(TestDiffDriveController, reference_interfaces_are_properly_exported)
{
  ASSERT_EQ(
    InitController(left_wheel_names, right_wheel_names), controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  auto reference_interfaces = controller_->export_reference_interfaces();
  ASSERT_EQ(reference_interfaces.size(), 2)
    << "Expected exactly 2 reference interfaces: linear and angular";

  const std::string expected_linear_prefix_name =
    std::string(controller_->get_node()->get_name()) + std::string("/linear");
  const std::string expected_angular_prefix_name =
    std::string(controller_->get_node()->get_name()) + std::string("/angular");
  const std::string expected_linear_name =
    expected_linear_prefix_name + std::string("/") + hardware_interface::HW_IF_VELOCITY;
  const std::string expected_angular_name =
    expected_angular_prefix_name + std::string("/") + hardware_interface::HW_IF_VELOCITY;

  ASSERT_EQ(reference_interfaces[0]->get_name(), expected_linear_name);
  ASSERT_EQ(reference_interfaces[1]->get_name(), expected_angular_name);

  EXPECT_EQ(reference_interfaces[0]->get_prefix_name(), expected_linear_prefix_name);
  EXPECT_EQ(reference_interfaces[0]->get_interface_name(), hardware_interface::HW_IF_VELOCITY);
  EXPECT_EQ(reference_interfaces[1]->get_prefix_name(), expected_angular_prefix_name);
  EXPECT_EQ(reference_interfaces[1]->get_interface_name(), hardware_interface::HW_IF_VELOCITY);
}

// Make sure that the controller is properly reset when deactivated
// and accepts new commands as expected when it is activated again.
TEST_F(TestDiffDriveController, deactivate_then_activate)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // Reference interfaces should be NaN on initialization
  // (Note: ordered_exported_reference_interfaces_ is protected, but this is
  // a FRIEND_TEST so we can use it)
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()));
  }
  // But NaNs should not propagate to command interfaces
  // (these are set to 0.1 and 0.2 in InitController)
  ASSERT_FALSE(std::isnan(left_wheel_vel_cmd_->get_optional().value()));
  ASSERT_FALSE(std::isnan(right_wheel_vel_cmd_->get_optional().value()));

  // published command message sets the command interfaces to the correct values
  const double linear = 1.0;
  publish(linear, 0.0);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value());

  // Now check that the command interfaces are set to 0.0 on deactivation
  // (despite calls to update())
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should be halted on deactivate()";

  // Activate again
  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // (Note: ordered_exported_reference_interfaces_ is protected, but this is
  // a FRIEND_TEST so we can use it)
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(std::isnan(interface->get_optional().value()))
      << "Reference interfaces should initially be NaN on activation";
  }

  EXPECT_EQ(0.0, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should still have the same command as when they were last set (on deactivation)";
  EXPECT_EQ(0.0, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should still have the same command as when they were last set (on deactivation)";

  // A new command should work as expected
  publish(linear, 0.0);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value());

  // Deactivate again and cleanup
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(TestDiffDriveController, command_with_zero_timestamp_is_accepted_with_warning)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesPosFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  // published command message with zero timestamp sets the command interfaces to the correct values
  const double linear = 1.0;
  publish_timestamped(linear, 0.0, rclcpp::Time(0, 0, RCL_ROS_TIME));
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value());

  // Deactivate and cleanup
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

// Regression test for https://github.com/ros-controls/ros2_controllers/issues/440
// A cmd_vel_timeout of 0.0 disables the timeout: an arbitrarily old command must be
// preserved instead of being overridden with zero.
TEST_F(TestDiffDriveController, zero_cmd_vel_timeout_disables_timeout)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0),
       rclcpp::Parameter("cmd_vel_timeout", rclcpp::ParameterValue(0.0))}),
    controller_interface::return_type::OK);
  // choose radius = 1 so that the command values (rev/s) are the same as the linear velocity (m/s)

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(controller_->set_chained_mode(false));

  ASSERT_TRUE(configure_succeeds(controller_));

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
  const double linear = 1.0;
  const rclcpp::Time command_stamp(1, 0, RCL_ROS_TIME);
  publish_timestamped(linear, 0.0, command_stamp);
  // wait for msg is be published to the system
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(
      command_stamp + rclcpp::Duration::from_seconds(10.0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_EQ(linear, left_wheel_vel_cmd_->get_optional().value())
    << "Wheels should not halt when cmd_vel_timeout is disabled";
  EXPECT_EQ(linear, right_wheel_vel_cmd_->get_optional().value())
    << "Wheels should not halt when cmd_vel_timeout is disabled";

  // Deactivate and cleanup
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(TestDiffDriveController, odometry_set_service)
{
  // 0. Initialize and activate the controller
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("wheel_separation", 0.4), rclcpp::Parameter("wheel_radius", 1.0)}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  assignResourcesPosFeedback();

  EXPECT_EQ(0.01, left_wheel_vel_cmd_->get_optional().value());
  EXPECT_EQ(0.02, right_wheel_vel_cmd_->get_optional().value());

  ASSERT_TRUE(activate_succeeds(controller_));

  rclcpp::Time test_time(0, 0, RCL_ROS_TIME);
  rclcpp::Duration period = rclcpp::Duration::from_seconds(0.1);

  // 1. Move the robot first
  publish(1.0, 0.0);
  controller_->wait_for_twist(executor);
  controller_->update(test_time, period);
  test_time += period;

  // verify initial movement
  ASSERT_GT(controller_->odometry_.getX(), 0.0);

  // 2. Stop and call odom set service
  publish(0.0, 0.0);
  controller_->wait_for_twist(executor);
  auto set_request = std::make_shared<control_msgs::srv::SetOdometry::Request>();
  auto set_response = std::make_shared<control_msgs::srv::SetOdometry::Response>();
  set_request->x = 5.0;
  set_request->y = -2.0;
  set_request->yaw = 1.57079632679;  // 90 degrees
  controller_->set_odometry(nullptr, set_request, set_response);
  EXPECT_TRUE(set_response->success);

  // run update to process and verify odom values
  controller_->update(test_time, period);
  test_time += period;
  EXPECT_NEAR(controller_->odometry_.getX(), 5.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getY(), -2.0, 1e-6);
  EXPECT_NEAR(controller_->odometry_.getHeading(), 1.57079632679, 1e-5);  // 90 deg

  // 3. Move again to ensure it still works
  publish(1.0, 0.0);  // we move in Y now
  controller_->wait_for_twist(executor);

  // simulate the movement by updating the position feedback
  position_values_[0] += 0.1;  // left wheel moved
  position_values_[1] += 0.1;  // right wheel moved
  std::ignore = left_wheel_pos_state_->set_value(position_values_[0]);
  std::ignore = right_wheel_pos_state_->set_value(position_values_[1]);
  controller_->update(test_time, period);
  test_time += period;
  EXPECT_GT(controller_->odometry_.getY(), -2.0);

  // 4. Deactivate and cleanup
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));

  executor.cancel();
}

TEST_F(TestDiffDriveController, test_open_loop_odometry_with_clamped_input)
{
  const double max_linear_vel = 0.5;
  const double max_angular_vel = 0.5;

  // Initialize the controller with open_loop enabled and strict velocity limits
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true)),
       rclcpp::Parameter("linear.x.max_velocity", rclcpp::ParameterValue(max_linear_vel)),
       rclcpp::Parameter("angular.z.max_velocity", rclcpp::ParameterValue(max_angular_vel))}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesNoFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  const double dt = 0.1;

  // Test Linear Clamping
  const double commanded_linear = 5.0;
  publish(commanded_linear, 0.0);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  // Odometry should reflect the clamped linear velocity
  EXPECT_NEAR(controller_->odometry_.getLinear(), max_linear_vel, 1e-3);

  // Verify that the position integration uses the clamped value (0.5 * 0.1s = 0.05m)
  EXPECT_NEAR(controller_->odometry_.getX(), max_linear_vel * dt, 1e-3);

  // Test Angular Clamping
  const double commanded_angular = 5.0;
  publish(0.0, commanded_angular);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  // Verify the angular velocity and heading integration are properly clamped
  EXPECT_NEAR(controller_->odometry_.getAngular(), max_angular_vel, 1e-3);
  EXPECT_NEAR(controller_->odometry_.getHeading(), max_angular_vel * dt, 1e-3);

  // Safely spin down the lifecycle
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(TestDiffDriveController, test_open_loop_odometry_with_unclamped_input)
{
  // Initialize the controller with open_loop enabled without velocity limits
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("open_loop", rclcpp::ParameterValue(true))}),
    controller_interface::return_type::OK);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));

  assignResourcesNoFeedback();

  ASSERT_TRUE(activate_succeeds(controller_));

  waitForSetup(executor);

  const double dt = 0.1;

  // Test Linear
  const double commanded_linear = 5.0;
  publish(commanded_linear, 0.0);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  // Odometry should exactly reflect the commanded linear velocity
  EXPECT_NEAR(controller_->odometry_.getLinear(), commanded_linear, 1e-3);

  // Verify that the position integration uses the commanded value (5.0 * 0.1s = 0.5m)
  EXPECT_NEAR(controller_->odometry_.getX(), commanded_linear * dt, 1e-3);

  // Test Angular
  const double commanded_angular = 5.0;
  publish(0.0, commanded_angular);
  controller_->wait_for_twist(executor);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(dt)),
    controller_interface::return_type::OK);

  // Verify the angular velocity and heading integration use the commanded value
  EXPECT_NEAR(controller_->odometry_.getAngular(), commanded_angular, 1e-3);
  EXPECT_NEAR(controller_->odometry_.getHeading(), commanded_angular * dt, 1e-3);

  // Safely spin down the lifecycle
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  executor.cancel();
}

TEST_F(TestDiffDriveController, wheel_scaling_disabled_by_default)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(10)}, {right_wheel_names[0], velocity_limit(10)}}, {},
    false));
  check_wheels(0.9, 1.2, 6, 12);
}

TEST_F(TestDiffDriveController, wheel_scaling_preserves_motion)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(10)}, {right_wheel_names[0], velocity_limit(10)}}));
  check_wheels(0.9, 1.2, 5, 10);
  check_wheels(0.9, -1.2, 10, 5);
  check_wheels(-0.9, -1.2, -5, -10);
  check_wheels(1.6, 1.6, 6, 10);
  check_wheels(1.6, -1.6, 10, 6);
  check_wheels(0, -8, 10, -10);
  check_wheels(1, 4, 0, 10);
  check_wheels(0.5, 0.4, 4, 6);
  check_wheels(0, 0, 0, 0);
}

TEST_F(TestDiffDriveController, wheel_scaling_asymmetric_radii_and_limits)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(4)}, {right_wheel_names[0], velocity_limit(6)}},
    {rclcpp::Parameter("left_wheel_radius_multiplier", 2.0)}));
  check_wheels(0.9, 1.2, 1.5, 6);
  check_wheels(0.9, -1.2, 4, 4);
}

TEST_F(TestDiffDriveController, wheel_scaling_missing_and_invalid_limits)
{
  joint_limits::JointLimits disabled;
  disabled.max_velocity = 1;
  ASSERT_EQ(
    InitController(
      {"l1", "l2", "l3"}, {"r1", "r2", "r3"},
      {rclcpp::Parameter("enable_wheel_velocity_scaling", true)}, "",
      {{"l1", disabled},
       {"l2", velocity_limit(-1)},
       {"l3", velocity_limit(std::numeric_limits<double>::quiet_NaN())},
       {"r1", velocity_limit(12)},
       {"r2", velocity_limit(10)}}),
    controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->left_wheel_max_velocity_, std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(controller_->right_wheel_max_velocity_, 10);
}

TEST_F(TestDiffDriveController, wheel_scaling_uses_strictest_limit_on_each_side)
{
  ASSERT_EQ(
    InitController(
      {left_wheel_names[0], "l2"}, {right_wheel_names[0], "r2"},
      {rclcpp::Parameter("enable_wheel_velocity_scaling", true),
       rclcpp::Parameter("open_loop", true), rclcpp::Parameter("wheel_separation", 0.5)},
      "",
      {{left_wheel_names[0], velocity_limit(10)},
       {"l2", velocity_limit(12)},
       {right_wheel_names[0], velocity_limit(15)},
       {"r2", velocity_limit(11)}}),
    controller_interface::return_type::OK);
  ASSERT_TRUE(controller_->set_chained_mode(true));
  ASSERT_TRUE(configure_succeeds(controller_));
  auto left = std::make_shared<hardware_interface::CommandInterface>("l2", HW_IF_VELOCITY);
  auto right = std::make_shared<hardware_interface::CommandInterface>("r2", HW_IF_VELOCITY);
  std::vector<LoanedCommandInterface> commands;
  for (const auto & wheel : {left_wheel_vel_cmd_, left, right_wheel_vel_cmd_, right})
  {
    commands.emplace_back(wheel, nullptr);
  }
  controller_->assign_interfaces(std::move(commands), {});
  controller_->export_reference_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  check_wheels(0.9, 1.2, 5.5, 11);
  EXPECT_NEAR(left->get_optional().value(), 5.5, 1e-9);
  EXPECT_NEAR(right->get_optional().value(), 11, 1e-9);
  check_wheels(0.9, -1.2, 10, 5);
  EXPECT_NEAR(left->get_optional().value(), 10, 1e-9);
  EXPECT_NEAR(right->get_optional().value(), 5, 1e-9);
}

TEST_F(TestDiffDriveController, wheel_scaling_reconfigure_without_limits)
{
  ASSERT_EQ(
    InitController(
      left_wheel_names, right_wheel_names,
      {rclcpp::Parameter("enable_wheel_velocity_scaling", true)}),
    controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  // Simulate limits left over from a previous configuration.
  controller_->left_wheel_max_velocity_ = controller_->right_wheel_max_velocity_ = 1;
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->left_wheel_max_velocity_, std::numeric_limits<double>::infinity());
  EXPECT_EQ(controller_->right_wheel_max_velocity_, std::numeric_limits<double>::infinity());
}

TEST_F(TestDiffDriveController, wheel_scaling_without_limits_passes_commands_through)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test({}));
  check_wheels(0.9, 1.2, 6, 12);
}

TEST_F(TestDiffDriveController, wheel_scaling_rejects_invalid_geometry)
{
  for (const auto & parameter :
       {rclcpp::Parameter("left_wheel_radius_multiplier", 0.0),
        rclcpp::Parameter("right_wheel_radius_multiplier", -1.0),
        rclcpp::Parameter("left_wheel_radius_multiplier", std::numeric_limits<double>::infinity()),
        rclcpp::Parameter("wheel_separation_multiplier", std::numeric_limits<double>::quiet_NaN()),
        rclcpp::Parameter("wheel_separation_multiplier", 0.0)})
  {
    SCOPED_TRACE(parameter.get_name());
    controller_ = std::make_unique<TestableDiffDriveController>();
    ASSERT_EQ(
      InitController(
        left_wheel_names, right_wheel_names,
        {rclcpp::Parameter("enable_wheel_velocity_scaling", true), parameter}),
      controller_interface::return_type::OK);
    EXPECT_FALSE(configure_succeeds(controller_));
  }
}

TEST_F(TestDiffDriveController, wheel_scaling_stops_on_overflow_and_recovers)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(10)}, {right_wheel_names[0], velocity_limit(10)}}));
  const double large = std::numeric_limits<double>::max();
  check_wheels(0.9, 1.2, 5, 10);
  check_wheels(large, 0, 0, 0);
  check_wheels(0, large, 0, 0);
  // Only the right wheel overflows. Both wheels must stop.
  check_wheels(large / 10, large / 5, 0, 0);
  EXPECT_DOUBLE_EQ(controller_->previous_two_commands_.back()[0], 0.0);
  EXPECT_DOUBLE_EQ(controller_->previous_two_commands_.back()[1], 0.0);
  EXPECT_DOUBLE_EQ(controller_->odometry_.getLinear(), 0.0);
  EXPECT_DOUBLE_EQ(controller_->odometry_.getAngular(), 0.0);
  check_wheels(0.9, 1.2, 5, 10);
}

TEST_F(TestDiffDriveController, wheel_scaling_one_limit)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test({{right_wheel_names[0], velocity_limit(10)}}));
  check_wheels(0.9, 1.2, 5, 10);
  check_wheels(0.9, -1.2, 12, 6);
}

TEST_F(TestDiffDriveController, wheel_scaling_zero_limit)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test({{left_wheel_names[0], velocity_limit(0)}}));
  check_wheels(0.9, 1.2, 0, 0);
  check_wheels(0.5, 2, 0, 10);
}

TEST_F(TestDiffDriveController, wheel_scaling_updates_odometry_and_published_twist)
{
  using Twist = geometry_msgs::msg::TwistStamped;
  auto sub = pub_node->create_subscription<Twist>(
    controller_name + "/cmd_vel_out", rclcpp::SystemDefaultsQoS(), [](Twist::ConstSharedPtr) {});
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(10)}, {right_wheel_names[0], velocity_limit(10)}},
    {rclcpp::Parameter("publish_limited_velocity", true)}));
  const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(sub->get_publisher_count(), 0u) << "Timed out discovering cmd_vel_out publisher";

  Twist msg;
  rclcpp::MessageInfo info;
  bool received = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  do
  {
    check_wheels(0.9, 1.2, 5, 10);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    received = sub->take(msg, info);
  } while (!received && std::chrono::steady_clock::now() < deadline);
  ASSERT_TRUE(received) << "Timed out receiving cmd_vel_out after publisher discovery";
  EXPECT_NEAR(msg.twist.linear.x, 0.75, 1e-9);
  EXPECT_NEAR(msg.twist.angular.z, 1, 1e-9);
  EXPECT_NEAR(controller_->odometry_.getLinear(), 0.75, 1e-9);
  EXPECT_NEAR(controller_->odometry_.getAngular(), 1, 1e-9);
}

TEST_F(TestDiffDriveController, wheel_scaling_takes_priority_over_acceleration_and_jerk)
{
  ASSERT_NO_FATAL_FAILURE(start_wheel_test(
    {{left_wheel_names[0], velocity_limit(10)}, {right_wheel_names[0], velocity_limit(10)}},
    {rclcpp::Parameter("linear.x.max_acceleration", 0.2),
     rclcpp::Parameter("linear.x.max_deceleration", -0.2),
     rclcpp::Parameter("linear.x.max_jerk", 0.2), rclcpp::Parameter("linear.x.min_jerk", -0.2)}));
  check_wheels(1, 0, 10, 10, 10);
  check_wheels(1, 0, 10, 10, 1);
  const auto & history = controller_->previous_two_commands_;
  const double previous_acceleration = history.back()[0] - history.front()[0];
  // At a one-second period, velocity differences give acceleration directly.
  check_wheels(1, 12, -5, 10, 1);
  const double acceleration = history.back()[0] - history.front()[0];
  EXPECT_LT(acceleration, -0.2);
  EXPECT_LT(acceleration - previous_acceleration, -0.2);
  EXPECT_NEAR(history.back()[0], 0.25, 1e-9);
  EXPECT_NEAR(history.back()[1], 3, 1e-9);
  // Jerk limiting gives 0.25 - 0.75 + 0.2, then deceleration limits the drop to 0.2.
  check_wheels(1, 0, 0.5, 0.5, 1);
  EXPECT_NEAR(history.front()[0], 0.25, 1e-9);
  EXPECT_NEAR(history.front()[1], 3, 1e-9);
  EXPECT_NEAR(history.back()[0], 0.05, 1e-9);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
