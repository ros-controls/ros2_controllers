// Copyright 2022 ros2_control development team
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
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gmock/gmock.h"

#include "test_parallel_gripper_controller.hpp"

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp_action/create_client.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

using hardware_interface::LoanedCommandInterface;
using hardware_interface::LoanedStateInterface;
using GripperCommandAction = control_msgs::action::ParallelGripperCommand;
using GoalHandle = rclcpp_action::ServerGoalHandle<GripperCommandAction>;
using testing::SizeIs;
using testing::UnorderedElementsAre;

void GripperControllerTest::SetUpTestCase() {}

void GripperControllerTest::TearDownTestCase() {}

void GripperControllerTest::SetUp()
{
  // initialize controller
  controller_ = std::make_unique<FriendGripperController>();
  joint_1_pos_state_ = std::make_shared<hardware_interface::StateInterface>(
    joint_name_, hardware_interface::HW_IF_POSITION);
  std::ignore = joint_1_pos_state_->set_value(joint_states_[0]);
  joint_1_vel_state_ = std::make_shared<hardware_interface::StateInterface>(
    joint_name_, hardware_interface::HW_IF_VELOCITY);
  std::ignore = joint_1_vel_state_->set_value(joint_states_[1]);
  joint_1_cmd_ = std::make_shared<hardware_interface::CommandInterface>(
    joint_name_, hardware_interface::HW_IF_POSITION);
  std::ignore = joint_1_cmd_->set_value(joint_commands_[0]);
  joint_1_effort_cmd_ = std::make_shared<hardware_interface::CommandInterface>(
    joint_name_, hardware_interface::HW_IF_EFFORT);
  std::ignore = joint_1_effort_cmd_->set_value(joint_effort_commands_[0]);
  joint_1_speed_cmd_ = std::make_shared<hardware_interface::CommandInterface>(
    joint_name_, hardware_interface::HW_IF_VELOCITY);
  std::ignore = joint_1_speed_cmd_->set_value(joint_speed_commands_[0]);
}

void GripperControllerTest::TearDown() { controller_.reset(nullptr); }

void GripperControllerTest::SetUpController(
  const std::string & controller_name = "test_gripper_action_position_controller",
  controller_interface::return_type expected_result = controller_interface::return_type::OK)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = controller_name;
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();

  const auto result = controller_->init(params);
  ASSERT_EQ(result, expected_result);

  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
}

TEST_F(GripperControllerTest, ParametersNotSet)
{
  this->SetUpController(
    "test_gripper_action_position_controller_no_parameters",
    controller_interface::return_type::ERROR);
}

TEST_F(GripperControllerTest, JointParameterIsEmpty)
{
  this->SetUpController(
    "test_gripper_action_position_controller_empty_joint",
    controller_interface::return_type::ERROR);
}

TEST_F(GripperControllerTest, ConfigureParamsSuccess)
{
  this->SetUpController();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  this->controller_->get_node()->set_parameter({"joint", "joint1"});
  executor.spin_some();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = this->controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(1lu));
  ASSERT_THAT(
    cmd_if_conf.names,
    UnorderedElementsAre(std::string("joint1/") + hardware_interface::HW_IF_POSITION));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  auto state_if_conf = this->controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(2lu));
  ASSERT_THAT(state_if_conf.names, UnorderedElementsAre("joint1/position", "joint1/velocity"));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(GripperControllerTest, ConfigureCleanupConfigureSameInterfaces)
{
  this->SetUpController("test_gripper_controller_with_effort_and_velocity");

  ASSERT_TRUE(configure_succeeds(controller_));
  const auto cmd_if_names = this->controller_->command_interface_configuration().names;
  const auto state_if_names = this->controller_->state_interface_configuration().names;
  ASSERT_FALSE(cmd_if_names.empty());
  ASSERT_FALSE(state_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(this->controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(this->controller_->state_interface_configuration().names, state_if_names);
}

TEST_F(GripperControllerTest, ActivateSuccess)
{
  this->SetUpController();

  this->controller_->get_node()->set_parameter({"joint", "joint1"});

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(GripperControllerTest, ActivateDeactivateActivateSuccess)
{
  this->SetUpController();

  this->controller_->get_node()->set_parameter({"joint", "joint1"});

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  this->controller_->release_interfaces();

  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(GripperControllerTest, ActivateWithEffortInterfaceSuccess)
{
  this->SetUpController("test_gripper_controller_with_effort");

  this->controller_->release_interfaces();
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_effort_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = this->controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, testing::Contains("joint1/effort"));

  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(GripperControllerTest, ActivateWithVelocityInterfaceSuccess)
{
  this->SetUpController("test_gripper_controller_with_velocity");

  this->controller_->release_interfaces();
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_speed_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = this->controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, testing::Contains("joint1/velocity"));

  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(GripperControllerTest, ActivateWithEffortAndVelocityInterfaceSuccess)
{
  this->SetUpController("test_gripper_controller_with_effort_and_velocity");

  this->controller_->release_interfaces();
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_effort_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_speed_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = this->controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, testing::Contains("joint1/effort"));
  ASSERT_THAT(cmd_if_conf.names, testing::Contains("joint1/velocity"));

  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(GripperControllerTest, DeactivateWithEffortAndVelocitySuccess)
{
  this->SetUpController("test_gripper_controller_with_effort_and_velocity");

  this->controller_->release_interfaces();
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_effort_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_speed_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(GripperControllerTest, ActivateFailsWhenEffortInterfaceMissing)
{
  // effort interface configured in params but NOT provided as a hardware interface
  this->SetUpController("test_gripper_controller_with_effort");

  ASSERT_TRUE(configure_succeeds(controller_));

  // on_activate should FAIL because effort configured but not found
  ASSERT_EQ(
    this->controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::FAILURE);
}

namespace
{
template <typename FutureT>
bool spin_until_ready(
  rclcpp::executors::SingleThreadedExecutor & executor, FutureT & future,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline)
  {
    if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
    {
      return true;
    }
    executor.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
}
}  // namespace

TEST_F(GripperControllerTest, DeactivateTerminatesActiveGoalAndReactivates)
{
  this->SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto client_node = rclcpp::Node::make_shared("test_deactivate_gripper_client");
  auto action_client = rclcpp_action::create_client<GripperCommandAction>(
    client_node, "/test_gripper_action_position_controller/gripper_cmd");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());

  ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(2)));

  GripperCommandAction::Goal goal;
  goal.command.position = {0.5};
  auto goal_future = action_client->async_send_goal(goal);
  ASSERT_TRUE(spin_until_ready(executor, goal_future));
  auto goal_handle = goal_future.get();
  ASSERT_NE(goal_handle, nullptr);

  auto result_future = action_client->async_get_result(goal_handle);
  executor.spin_some(std::chrono::milliseconds(10));

  ASSERT_TRUE(deactivate_succeeds(controller_));

  FriendGripperController::RealtimeGoalHandlePtr stored_goal;
  controller_->rt_active_goal_.get([&](const FriendGripperController::RealtimeGoalHandlePtr & g)
                                   { stored_goal = g; });
  EXPECT_EQ(stored_goal, nullptr);

  ASSERT_TRUE(spin_until_ready(executor, result_future));
  const auto wrapped_result = result_future.get();
  EXPECT_EQ(wrapped_result.code, rclcpp_action::ResultCode::ABORTED);

  // New goals must be rejected while the controller is inactive
  GripperCommandAction::Goal inactive_goal;
  inactive_goal.command.position = {0.3};
  auto inactive_goal_future = action_client->async_send_goal(inactive_goal);
  ASSERT_TRUE(spin_until_ready(executor, inactive_goal_future));
  EXPECT_EQ(inactive_goal_future.get(), nullptr);

  // Reactivate and verify a subsequent goal completes cleanly without nullopt dereference
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(2)));

  GripperCommandAction::Goal goal2;
  goal2.command.position = {joint_states_[0]};
  auto goal2_future = action_client->async_send_goal(goal2);
  ASSERT_TRUE(spin_until_ready(executor, goal2_future));
  auto goal2_handle = goal2_future.get();
  ASSERT_NE(goal2_handle, nullptr);

  auto result2_future = action_client->async_get_result(goal2_handle);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, result2_future));
  const auto wrapped_result2 = result2_future.get();
  EXPECT_EQ(wrapped_result2.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(wrapped_result2.result->reached_goal);
  EXPECT_FALSE(wrapped_result2.result->stalled);

  // Non-RT cleanup releases the wall timer and action server
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_EQ(controller_->goal_handle_timer_, nullptr);
  EXPECT_EQ(controller_->action_server_, nullptr);
}

TEST_F(GripperControllerTest, PreemptActiveGoalDeliversTerminalResult)
{
  this->SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto client_node = rclcpp::Node::make_shared("test_preempt_gripper_client");
  auto action_client = rclcpp_action::create_client<GripperCommandAction>(
    client_node, "/test_gripper_action_position_controller/gripper_cmd");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());

  ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(2)));

  GripperCommandAction::Goal goal1;
  goal1.command.position = {0.2};
  auto goal1_future = action_client->async_send_goal(goal1);
  ASSERT_TRUE(spin_until_ready(executor, goal1_future));
  auto goal1_handle = goal1_future.get();
  ASSERT_NE(goal1_handle, nullptr);
  auto result1_future = action_client->async_get_result(goal1_handle);
  executor.spin_some(std::chrono::milliseconds(10));

  GripperCommandAction::Goal goal2;
  goal2.command.position = {joint_states_[0]};
  auto goal2_future = action_client->async_send_goal(goal2);
  ASSERT_TRUE(spin_until_ready(executor, goal2_future));
  auto goal2_handle = goal2_future.get();
  ASSERT_NE(goal2_handle, nullptr);

  ASSERT_TRUE(spin_until_ready(executor, result1_future));
  const auto wrapped_result1 = result1_future.get();
  EXPECT_EQ(wrapped_result1.code, rclcpp_action::ResultCode::ABORTED);

  auto result2_future = action_client->async_get_result(goal2_handle);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, result2_future));
  const auto wrapped_result2 = result2_future.get();
  EXPECT_EQ(wrapped_result2.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(wrapped_result2.result->reached_goal);
}

TEST_F(GripperControllerTest, SetHoldPositionHandlesNulloptAndNaNAndInactive)
{
  this->SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  controller_->command_struct_.position_cmd_ = 0.42;
  controller_->command_.set(controller_->command_struct_);

  // 1) Locked state interface forces get_optional() == std::nullopt
  {
    std::unique_lock<std::shared_mutex> lock(joint_1_pos_state_->get_mutex());
    EXPECT_NO_THROW(controller_->set_hold_position());
  }
  auto cmd_after_nullopt = controller_->command_.try_get();
  ASSERT_TRUE(cmd_after_nullopt.has_value());
  EXPECT_DOUBLE_EQ(cmd_after_nullopt->position_cmd_, 0.42);

  // 2) NaN position reading must not poison command_struct_
  ASSERT_TRUE(joint_1_pos_state_->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_NO_THROW(controller_->set_hold_position());
  auto cmd_after_nan = controller_->command_.try_get();
  ASSERT_TRUE(cmd_after_nan.has_value());
  EXPECT_DOUBLE_EQ(cmd_after_nan->position_cmd_, 0.42);

  // 3) Inactive controller (joint_position_state_interface_ == std::nullopt) must not dereference
  ASSERT_TRUE(deactivate_succeeds(controller_));
  EXPECT_FALSE(controller_->joint_position_state_interface_.has_value());
  EXPECT_NO_THROW(controller_->set_hold_position());
}

TEST_F(GripperControllerTest, InvalidGoalRejectionPreservesPreAllocResult)
{
  this->SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto client_node = rclcpp::Node::make_shared("test_invalid_goal_gripper_client");
  auto action_client = rclcpp_action::create_client<GripperCommandAction>(
    client_node, "/test_gripper_action_position_controller/gripper_cmd");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());

  ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(2)));

  const auto * original_result_ptr = controller_->pre_alloc_result_.get();
  ASSERT_NE(original_result_ptr, nullptr);

  GripperCommandAction::Goal active_goal;
  active_goal.command.position = {0.2};
  auto active_future = action_client->async_send_goal(active_goal);
  ASSERT_TRUE(spin_until_ready(executor, active_future));
  auto active_handle = active_future.get();
  ASSERT_NE(active_handle, nullptr);

  // Reject empty position vector while active goal is running
  GripperCommandAction::Goal empty_goal;
  auto empty_future = action_client->async_send_goal(empty_goal);
  ASSERT_TRUE(spin_until_ready(executor, empty_future));
  EXPECT_EQ(empty_future.get(), nullptr);
  EXPECT_EQ(controller_->pre_alloc_result_.get(), original_result_ptr);

  // Reject oversized position vector while active goal is running
  GripperCommandAction::Goal oversized_goal;
  oversized_goal.command.position = {0.1, 0.2};
  auto oversized_future = action_client->async_send_goal(oversized_goal);
  ASSERT_TRUE(spin_until_ready(executor, oversized_future));
  EXPECT_EQ(oversized_future.get(), nullptr);
  EXPECT_EQ(controller_->pre_alloc_result_.get(), original_result_ptr);

  // Active goal still completes cleanly using the preserved pre_alloc_result_
  auto result_future = action_client->async_get_result(active_handle);
  ASSERT_TRUE(joint_1_pos_state_->set_value(0.2));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, result_future));
  const auto wrapped_result = result_future.get();
  EXPECT_EQ(wrapped_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(wrapped_result.result->reached_goal);
  ASSERT_EQ(wrapped_result.result->state.position.size(), 1u);
  EXPECT_DOUBLE_EQ(wrapped_result.result->state.position[0], 0.2);
}

TEST_F(GripperControllerTest, GoalSuccessAndStallReportFiniteDeterministicEffort)
{
  // 1) Position-only controller reports 0.0 finite effort on success
  this->SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto client_node = rclcpp::Node::make_shared("test_effort_result_gripper_client");
  auto pos_client = rclcpp_action::create_client<GripperCommandAction>(
    client_node, "/test_gripper_action_position_controller/gripper_cmd");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());

  ASSERT_TRUE(pos_client->wait_for_action_server(std::chrono::seconds(2)));

  GripperCommandAction::Goal pos_goal;
  pos_goal.command.position = {joint_states_[0]};
  auto pos_goal_future = pos_client->async_send_goal(pos_goal);
  ASSERT_TRUE(spin_until_ready(executor, pos_goal_future));
  auto pos_goal_handle = pos_goal_future.get();
  ASSERT_NE(pos_goal_handle, nullptr);

  auto pos_result_future = pos_client->async_get_result(pos_goal_handle);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, pos_result_future));
  const auto pos_result = pos_result_future.get();
  EXPECT_EQ(pos_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_EQ(pos_result.result->state.effort.size(), 1u);
  EXPECT_TRUE(std::isfinite(pos_result.result->state.effort[0]));
  EXPECT_DOUBLE_EQ(pos_result.result->state.effort[0], 0.0);

  executor.remove_node(controller_->get_node()->get_node_base_interface());

  // 2) Controller with effort interface reports initialized finite effort on both success and stall
  controller_ = std::make_unique<FriendGripperController>();
  this->SetUpController("test_gripper_controller_with_effort");
  this->controller_->release_interfaces();
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(this->joint_1_cmd_, nullptr);
  command_ifs.emplace_back(this->joint_1_effort_cmd_, nullptr);
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(this->joint_1_pos_state_, nullptr);
  state_ifs.emplace_back(this->joint_1_vel_state_, nullptr);
  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  controller_->get_node()->set_parameter({"stall_timeout", 0.0});
  controller_->get_node()->set_parameter({"allow_stalling", true});
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  executor.add_node(controller_->get_node()->get_node_base_interface());
  auto eff_client = rclcpp_action::create_client<GripperCommandAction>(
    client_node, "/test_gripper_controller_with_effort/gripper_cmd");
  ASSERT_TRUE(eff_client->wait_for_action_server(std::chrono::seconds(2)));

  // 2a) Goal success
  GripperCommandAction::Goal eff_success_goal;
  eff_success_goal.command.position = {joint_states_[0]};
  eff_success_goal.command.effort = {4.5};
  auto eff_goal_future = eff_client->async_send_goal(eff_success_goal);
  ASSERT_TRUE(spin_until_ready(executor, eff_goal_future));
  auto eff_goal_handle = eff_goal_future.get();
  ASSERT_NE(eff_goal_handle, nullptr);

  auto eff_result_future = eff_client->async_get_result(eff_goal_handle);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, eff_result_future));
  const auto eff_result = eff_result_future.get();
  EXPECT_EQ(eff_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(eff_result.result->reached_goal);
  EXPECT_FALSE(eff_result.result->stalled);
  ASSERT_EQ(eff_result.result->state.effort.size(), 1u);
  EXPECT_TRUE(std::isfinite(eff_result.result->state.effort[0]));
  EXPECT_DOUBLE_EQ(eff_result.result->state.effort[0], 0.0);

  // 2b) Goal stall (velocity = 0.0, position away from goal, stall_timeout = 0.0)
  ASSERT_TRUE(joint_1_vel_state_->set_value(0.0));
  GripperCommandAction::Goal eff_stall_goal;
  eff_stall_goal.command.position = {0.2};
  eff_stall_goal.command.effort = {3.5};
  auto stall_goal_future = eff_client->async_send_goal(eff_stall_goal);
  ASSERT_TRUE(spin_until_ready(executor, stall_goal_future));
  auto stall_goal_handle = stall_goal_future.get();
  ASSERT_NE(stall_goal_handle, nullptr);

  auto stall_result_future = eff_client->async_get_result(stall_goal_handle);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(spin_until_ready(executor, stall_result_future));
  const auto stall_result = stall_result_future.get();
  EXPECT_EQ(stall_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(stall_result.result->reached_goal);
  EXPECT_TRUE(stall_result.result->stalled);
  ASSERT_EQ(stall_result.result->state.effort.size(), 1u);
  EXPECT_TRUE(std::isfinite(stall_result.result->state.effort[0]));
  EXPECT_DOUBLE_EQ(stall_result.result->state.effort[0], 0.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
