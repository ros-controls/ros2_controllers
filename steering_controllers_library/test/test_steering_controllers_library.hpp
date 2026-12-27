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

#ifndef TEST_STEERING_CONTROLLERS_LIBRARY_HPP_
#define TEST_STEERING_CONTROLLERS_LIBRARY_HPP_

#include <gmock/gmock.h>

#include <chrono>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "controller_interface/test_utils.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "steering_controllers_library/steering_controllers_library.hpp"

using controller_interface::activate_succeeds;
using controller_interface::configure_succeeds;

using ControllerStateMsg =
  steering_controllers_library::SteeringControllersLibrary::SteeringControllerStateMsg;
using ControllerReferenceMsg =
  steering_controllers_library::SteeringControllersLibrary::ControllerTwistReferenceMsg;

// NOTE: Testing steering_controllers_library for Ackermann vehicle configuration only

// name constants for state interfaces
static constexpr size_t STATE_TRACTION_RIGHT_WHEEL = 0;
static constexpr size_t STATE_TRACTION_LEFT_WHEEL = 1;
static constexpr size_t STATE_STEER_RIGHT_WHEEL = 2;
static constexpr size_t STATE_STEER_LEFT_WHEEL = 3;

// name constants for command interfaces
static constexpr size_t CMD_TRACTION_RIGHT_WHEEL = 0;
static constexpr size_t CMD_TRACTION_LEFT_WHEEL = 1;
static constexpr size_t CMD_STEER_RIGHT_WHEEL = 2;
static constexpr size_t CMD_STEER_LEFT_WHEEL = 3;

static constexpr size_t NR_STATE_ITFS = 4;
static constexpr size_t NR_CMD_ITFS = 4;
static constexpr size_t NR_REF_ITFS = 2;

static constexpr double WHEELBASE_ = 3.24644;
static constexpr double WHEELS_TRACK_ = 2.12321;
static constexpr double WHEELS_RADIUS_ = 0.45;

// subclassing and friending so we can access member variables
class TestableAckermannSteeringController
: public steering_controllers_library::SteeringControllersLibrary
{
  FRIEND_TEST(SteeringControllersLibraryTest, check_exported_interfaces);
  FRIEND_TEST(SteeringControllersLibraryTest, configure_succeeds_tf_prefix_no_namespace);
  FRIEND_TEST(SteeringControllersLibraryTest, configure_succeeds_tf_blank_prefix_no_namespace);
  FRIEND_TEST(SteeringControllersLibraryTest, configure_succeeds_tf_prefix_set_namespace);
  FRIEND_TEST(SteeringControllersLibraryTest, configure_succeeds_tf_tilde_prefix_set_namespace);
  FRIEND_TEST(SteeringControllersLibraryTest, test_position_feedback_ref_timeout);
  FRIEND_TEST(SteeringControllersLibraryTest, test_velocity_feedback_ref_timeout);
  FRIEND_TEST(SteeringControllersLibraryTest, expired_reference_ramps_traction_with_fixed_steering);
  FRIEND_TEST(SteeringControllersLibraryTest, expired_reference_stops_when_deceleration_is_zero);
  FRIEND_TEST(SteeringControllersLibraryTest, expired_reference_stops_after_partial_traction_write);
  FRIEND_TEST(
    SteeringControllersLibraryTest, accepts_republished_reference_after_timeout_becomes_zero);
  FRIEND_TEST(SteeringControllersLibraryTest, expired_reference_stops_after_partial_steering_write);
  FRIEND_TEST(SteeringControllersLibraryTest, timeout_respects_jerk_and_resumes_from_ramped_speed);
  FRIEND_TEST(SteeringControllersLibraryTest, applies_velocity_limits_to_references);
  FRIEND_TEST(SteeringControllersLibraryTest, test_speed_limiter_runtime_update);
  FRIEND_TEST(SteeringControllersLibraryTest, test_reset_buffers_clears_limiter_state);
  FRIEND_TEST(SteeringControllersLibraryTest, test_lifecycle_transitions_reset_limiter_buffers);
  FRIEND_TEST(SteeringControllersLibraryTest, test_limiter_ramps_up_again_after_reference_gap);
  FRIEND_TEST(SteeringControllersLibraryTest, configure_time_parameters_are_read_only);
  FRIEND_TEST(SteeringControllersLibraryTest, limited_velocity_published_when_subscribed);
  FRIEND_TEST(SteeringControllersLibraryTest, limited_velocity_published_without_subscriber);
  FRIEND_TEST(SteeringControllersLibraryTest, reference_callback_uses_runtime_updated_timeout);
  FRIEND_TEST(SteeringControllersLibraryTest, test_limiter_applies_jerk_and_angular_limits);
  FRIEND_TEST(
    SteeringControllersLibraryTest, test_jerk_limiter_restarts_from_rest_after_reference_gap);
  FRIEND_TEST(SteeringControllersLibraryTest, test_limits_enabled_at_runtime_from_nan);
  FRIEND_TEST(SteeringControllersLibraryTest, test_infinite_chained_reference_is_ignored);
  FRIEND_TEST(
    SteeringControllersLibraryTest, normal_update_set_value_failure_still_updates_other_interfaces);
  FRIEND_TEST(SteeringControllersLibraryTest, test_open_loop_update_ignore_nan_vals);
  FRIEND_TEST(SteeringControllersLibraryTest, test_open_loop_update_timeout);
  FRIEND_TEST(SteeringControllersLibraryTest, open_loop_odometry_uses_limited_references);
  FRIEND_TEST(SteeringControllersLibraryTest, odometry_set_service);
  FRIEND_TEST(SteeringControllersLibraryTest, activate_does_not_block_on_locked_reference_box);
  FRIEND_TEST(SteeringControllersLibraryTest, buffered_reference_uses_runtime_increased_timeout);

public:
  void set_received_reference(const ControllerReferenceMsg & reference)
  {
    store_received_reference(reference, reference.header.stamp);
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override
  {
    return steering_controllers_library::SteeringControllersLibrary::on_configure(previous_state);
  }

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override
  {
    // export_reference_interfaces() populates ordered_exported_reference_interfaces_
    export_reference_interfaces();
    export_state_interfaces();
    return steering_controllers_library::SteeringControllersLibrary::on_activate(previous_state);
  }

  /**
   * @brief wait_for_command blocks until a new ControllerReferenceMsg is received.
   * Requires that the executor is not spinned elsewhere between the
   *  message publication and the call to this function.
   */
  void wait_for_command(
    rclcpp::Executor & executor,
    const std::chrono::milliseconds & timeout = std::chrono::milliseconds{500})
  {
    auto until = get_node()->get_clock()->now() + timeout;
    while (get_node()->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
  }

  void wait_for_commands(
    rclcpp::Executor & executor,
    const std::chrono::milliseconds & timeout = std::chrono::milliseconds{500})
  {
    wait_for_command(executor, timeout);
  }

  // implementing methods which are declared virtual in the steering_controllers_library.hpp
  void initialize_implementation_parameter_listener() override
  {
    param_listener_ = std::make_shared<steering_controllers_library::ParamListener>(get_node());
  }

  controller_interface::CallbackReturn configure_odometry() override
  {
    set_interface_numbers(NR_STATE_ITFS, NR_CMD_ITFS, NR_REF_ITFS);
    odometry_.set_wheel_params(WHEELS_RADIUS_, WHEELBASE_, WHEELS_TRACK_);
    odometry_.set_odometry_type(steering_kinematics::ACKERMANN_CONFIG);

    return controller_interface::CallbackReturn::SUCCESS;
  }

  // Manual integration of odometry based on wheel states
  bool update_odometry(const rclcpp::Duration & period) override
  {
    if (params_.open_loop)
    {
      odometry_.update_open_loop(last_linear_velocity_, last_angular_velocity_, period.seconds());
      return true;
    }

    return odometry_.update_from_velocity(
      state_interfaces_[STATE_TRACTION_RIGHT_WHEEL].get_optional().value(),
      state_interfaces_[STATE_TRACTION_LEFT_WHEEL].get_optional().value(),
      state_interfaces_[STATE_STEER_RIGHT_WHEEL].get_optional().value(),
      state_interfaces_[STATE_STEER_LEFT_WHEEL].get_optional().value(), period.seconds());
  }
};

// We are using template class here for easier reuse of Fixture in specializations of controllers
template <typename CtrlType>
class SteeringControllersLibraryFixture : public ::testing::Test
{
public:
  static void SetUpTestCase() {}

  void SetUp()
  {
    // initialize controller
    controller_ = std::make_unique<CtrlType>();

    command_publisher_node_ = std::make_shared<rclcpp::Node>("command_publisher");
    command_publisher_ = command_publisher_node_->create_publisher<ControllerReferenceMsg>(
      "/test_steering_controllers_library/reference", rclcpp::SystemDefaultsQoS());
  }

  static void TearDownTestCase() {}

  void TearDown() { controller_.reset(nullptr); }

protected:
  void SetUpController(
    const std::string controller_name = "test_steering_controllers_library",
    const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions(), const std::string ns = "")
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = controller_name;
    params.robot_description = "";
    params.update_rate = 0;
    params.node_namespace = ns;
    params.node_options = node_options;
    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);

    std::vector<hardware_interface::LoanedCommandInterface> loaned_command_ifs;
    command_itfs_.reserve(joint_command_values_.size());
    loaned_command_ifs.reserve(joint_command_values_.size());

    command_itfs_.emplace_back(
      std::make_shared<hardware_interface::CommandInterface>(
        traction_joints_names_[0], traction_interface_name_));
    std::ignore = command_itfs_.back()->set_value(joint_command_values_[CMD_TRACTION_RIGHT_WHEEL]);
    loaned_command_ifs.emplace_back(command_itfs_.back(), nullptr);

    command_itfs_.emplace_back(
      std::make_shared<hardware_interface::CommandInterface>(
        traction_joints_names_[1], traction_interface_name_));
    std::ignore = command_itfs_.back()->set_value(joint_command_values_[CMD_TRACTION_LEFT_WHEEL]);
    loaned_command_ifs.emplace_back(command_itfs_.back(), nullptr);

    command_itfs_.emplace_back(
      std::make_shared<hardware_interface::CommandInterface>(
        steering_joints_names_[0], steering_interface_name_));
    std::ignore = command_itfs_.back()->set_value(joint_command_values_[CMD_STEER_RIGHT_WHEEL]);
    loaned_command_ifs.emplace_back(command_itfs_.back(), nullptr);

    command_itfs_.emplace_back(
      std::make_shared<hardware_interface::CommandInterface>(
        steering_joints_names_[1], steering_interface_name_));
    std::ignore = command_itfs_.back()->set_value(joint_command_values_[CMD_STEER_LEFT_WHEEL]);
    loaned_command_ifs.emplace_back(command_itfs_.back(), nullptr);

    std::vector<hardware_interface::LoanedStateInterface> loaned_state_ifs;
    state_itfs_.reserve(joint_state_values_.size());
    loaned_state_ifs.reserve(joint_state_values_.size());

    state_itfs_.emplace_back(
      std::make_shared<hardware_interface::StateInterface>(
        traction_joints_names_[0], traction_interface_name_));
    std::ignore = state_itfs_.back()->set_value(joint_state_values_[STATE_TRACTION_RIGHT_WHEEL]);
    loaned_state_ifs.emplace_back(state_itfs_.back(), nullptr);

    state_itfs_.emplace_back(
      std::make_shared<hardware_interface::StateInterface>(
        traction_joints_names_[1], traction_interface_name_));
    std::ignore = state_itfs_.back()->set_value(joint_state_values_[STATE_TRACTION_LEFT_WHEEL]);
    loaned_state_ifs.emplace_back(state_itfs_.back(), nullptr);

    state_itfs_.emplace_back(
      std::make_shared<hardware_interface::StateInterface>(
        steering_joints_names_[0], steering_interface_name_));
    std::ignore = state_itfs_.back()->set_value(joint_state_values_[STATE_STEER_RIGHT_WHEEL]);
    loaned_state_ifs.emplace_back(state_itfs_.back(), nullptr);

    state_itfs_.emplace_back(
      std::make_shared<hardware_interface::StateInterface>(
        steering_joints_names_[1], steering_interface_name_));
    std::ignore = state_itfs_.back()->set_value(joint_state_values_[STATE_STEER_LEFT_WHEEL]);
    loaned_state_ifs.emplace_back(state_itfs_.back(), nullptr);

    controller_->assign_interfaces(std::move(loaned_command_ifs), std::move(loaned_state_ifs));
  }

  void subscribe_and_get_messages(ControllerStateMsg & msg)
  {
    // create a new subscriber
    ControllerStateMsg::ConstSharedPtr received_msg;
    rclcpp::Node test_subscription_node("test_subscription_node");
    auto subs_callback = [&](const ControllerStateMsg::ConstSharedPtr cb_msg)
    { received_msg = cb_msg; };
    auto subscription = test_subscription_node.create_subscription<ControllerStateMsg>(
      "/test_steering_controllers_library/controller_state", 10, subs_callback);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(test_subscription_node.get_node_base_interface());

    // call update to publish the test value
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    // call update to publish the test value
    // since update doesn't guarantee a published message, republish until received
    int max_sub_check_loop_count = 5;  // max number of tries for pub/sub loop
    while (max_sub_check_loop_count--)
    {
      controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.01));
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
    msg = *received_msg;
  }

  void publish_commands(const double linear = 0.1, const double angular = 0.2)
  {
    auto wait_for_topic = [&](const auto topic_name)
    {
      size_t wait_count = 0;
      while (command_publisher_node_->count_subscribers(topic_name) == 0)
      {
        if (wait_count >= 5)
        {
          auto error_msg =
            std::string("publishing to ") + topic_name + " but no node subscribes to it";
          throw std::runtime_error(error_msg);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        ++wait_count;
      }
    };

    wait_for_topic(command_publisher_->get_topic_name());

    ControllerReferenceMsg msg;
    msg.twist.linear.x = linear;
    msg.twist.angular.z = angular;

    command_publisher_->publish(msg);
  }

protected:
  // Controller-related parameters
  const std::vector<std::string> traction_joints_names_ = {
    "rear_right_wheel_joint", "rear_left_wheel_joint"};
  const std::vector<std::string> steering_joints_names_ = {
    "front_right_steering_joint", "front_left_steering_joint"};
  std::array<double, 4> joint_state_values_ = {{0.5, 0.5, 0.0, 0.0}};
  const std::array<double, 4> joint_command_values_ = {{1.1, 3.3, 2.2, 4.4}};

  const std::array<std::string, 2> reference_interface_names_ = {{"linear", "angular"}};
  const std::string steering_interface_name_ = "position";
  const std::string traction_interface_name_ = "velocity";

  std::vector<hardware_interface::StateInterface::SharedPtr> state_itfs_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_itfs_;

  // Test related parameters
  std::unique_ptr<CtrlType> controller_;
  rclcpp::Node::SharedPtr command_publisher_node_;
  rclcpp::Publisher<ControllerReferenceMsg>::SharedPtr command_publisher_;
};

#endif  // TEST_STEERING_CONTROLLERS_LIBRARY_HPP_
