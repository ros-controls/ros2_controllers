// Copyright 2017 Open Source Robotics Foundation, Inc.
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

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

#include <algorithm>
#include <atomic>
#include <cstddef>

#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/time.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "test_assets.hpp"
#include "test_trajectory_controller_utils.hpp"

using lifecycle_msgs::msg::State;
using test_trajectory_controllers::TrajectoryControllerTest;
using test_trajectory_controllers::TrajectoryControllerTestParameterized;

// Floating-point value comparison threshold
const double EPS = 1e-6;

TEST_P(TrajectoryControllerTestParameterized, invalid_robot_description)
{
  ASSERT_EQ(
    controller_interface::return_type::ERROR,
    SetUpTrajectoryControllerLocal({}, "<invalid_robot_description/>"));
}

// Continuous joints need not declare <limit>; on_init must not dereference null limits.
TEST_P(TrajectoryControllerTestParameterized, continuous_joint_without_urdf_limits)
{
  ASSERT_EQ(
    controller_interface::return_type::OK,
    SetUpTrajectoryControllerLocal(
      {}, test_trajectory_controllers::urdf_rrrbot_continuous_no_limits));
  ASSERT_TRUE(configure_succeeds(traj_controller_));
}

TEST_P(TrajectoryControllerTestParameterized, check_interface_names)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  compare_joints(joint_names_, joint_names_);
}

TEST_P(TrajectoryControllerTestParameterized, check_interface_names_with_command_joints)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // set command_joints parameter different than joint_names_
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names_);
  SetUpTrajectoryController(executor, {command_joint_names_param});

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  compare_joints(joint_names_, command_joint_names_);
}

/**
 * \brief same as check_interface_names_with_command_joints but with #command-joints < #dof
 */
TEST_P(
  TrajectoryControllerTestParameterized, check_interface_names_with_command_joints_less_than_dof)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // set command_joints parameter to a subset of joint_names_
  std::vector<std::string> command_joint_names{joint_names_[0], joint_names_[1]};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  SetUpTrajectoryController(executor, {command_joint_names_param});

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  compare_joints(joint_names_, command_joint_names);
}

TEST_P(
  TrajectoryControllerTestParameterized, check_interface_names_with_command_joints_greater_than_dof)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // set command_joints parameter
  std::vector<std::string> command_joint_names{
    joint_names_[0], joint_names_[1], joint_names_[2], "joint_4"};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  SetUpTrajectoryController(executor, {command_joint_names_param});

  ASSERT_FALSE(configure_succeeds(traj_controller_));
}

TEST_P(
  TrajectoryControllerTestParameterized,
  check_interface_names_with_command_joints_different_than_dof)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // set command_joints parameter
  std::vector<std::string> command_joint_names{joint_names_[0], "joint_4"};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  SetUpTrajectoryController(executor, {command_joint_names_param});

  ASSERT_FALSE(configure_succeeds(traj_controller_));
}

TEST_P(TrajectoryControllerTestParameterized, activate)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  auto cmd_if_conf = traj_controller_->command_interface_configuration();
  ASSERT_EQ(cmd_if_conf.names.size(), joint_names_.size() * command_interface_types_.size());
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_if_conf = traj_controller_->state_interface_configuration();
  ASSERT_EQ(state_if_conf.names.size(), joint_names_.size() * state_interface_types_.size());
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, reactivate_after_deactivate_returned_early)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);
  ASSERT_TRUE(configure_succeeds(traj_controller_));
  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));

  // Hold the command handles of the first joint: on_deactivate only try-locks them, so its
  // get_optional()/set_value() fail and it returns early, as it does when the update thread
  // holds a handle at that moment.
  {
    std::scoped_lock lock(
      pos_cmd_interfaces_[0]->get_mutex(), vel_cmd_interfaces_[0]->get_mutex(),
      acc_cmd_interfaces_[0]->get_mutex(), eff_cmd_interfaces_[0]->get_mutex());
    ASSERT_TRUE(deactivate_succeeds(traj_controller_));
  }
  traj_controller_->release_interfaces();

  // A later activation must order exactly the interfaces it is given
  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, cleanup)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(executor, params);

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 5.5}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  // *INDENT-ON*
  publish(time_from_start, points, rclcpp::Time(), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);

  traj_controller_->update(
    rclcpp::Time(static_cast<uint64_t>(0.5 * 1e9)), rclcpp::Duration::from_seconds(0.5));

  DeactivateTrajectoryController();

  ASSERT_TRUE(cleanup_succeeds(traj_controller_));

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, cleanup_after_configure)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);

  // configure controller
  ASSERT_TRUE(configure_succeeds(traj_controller_));

  // cleanup controller
  ASSERT_TRUE(cleanup_succeeds(traj_controller_));

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, configure_cleanup_configure_same_interfaces)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);

  ASSERT_TRUE(configure_succeeds(traj_controller_));
  const auto cmd_if_names = traj_controller_->command_interface_configuration().names;
  const auto state_if_names = traj_controller_->state_interface_configuration().names;
  const auto num_pids = traj_controller_->get_pids().size();
  ASSERT_FALSE(cmd_if_names.empty());
  ASSERT_FALSE(state_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(traj_controller_));
  ASSERT_TRUE(configure_succeeds(traj_controller_));
  EXPECT_EQ(traj_controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(traj_controller_->state_interface_configuration().names, state_if_names);
  EXPECT_EQ(traj_controller_->get_pids().size(), num_pids);

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, correct_initialization_using_parameters)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);
  traj_controller_->get_node()->set_parameter(
    rclcpp::Parameter("allow_nonzero_velocity_at_trajectory_end", true));
  traj_controller_->get_node()->set_parameter(rclcpp::Parameter("update_rate", 10));

  // This call is replacing the way parameters are set via launch
  ASSERT_TRUE(configure_succeeds(traj_controller_));

  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));
  EXPECT_EQ(INITIAL_POS_JOINT1, pos_cmd_interfaces_[0]->get_optional().value());
  EXPECT_EQ(INITIAL_POS_JOINT2, pos_cmd_interfaces_[1]->get_optional().value());
  EXPECT_EQ(INITIAL_POS_JOINT3, pos_cmd_interfaces_[2]->get_optional().value());

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 5.5}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  // *INDENT-ON*
  publish(time_from_start, points, rclcpp::Time(), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);

  // first update
  traj_controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));

  // wait for reaching the first point
  // controller would process the second point when deactivated below
  // Since the trajectory will be sampled at time + update_period, we need to pass the time 0.15
  // seconds to sample at t=0.25 sec
  traj_controller_->update(
    rclcpp::Time(static_cast<uint64_t>(0.15 * 1e9)), rclcpp::Duration::from_seconds(0.15));
  EXPECT_TRUE(traj_controller_->has_active_traj());
  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(
      points.at(0).at(0), pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      points.at(0).at(1), pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      points.at(0).at(2), pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  // deactivate
  std::vector<double> deactivated_positions{
    pos_cmd_interfaces_[0]->get_optional().value(), pos_cmd_interfaces_[1]->get_optional().value(),
    pos_cmd_interfaces_[2]->get_optional().value()};
  DeactivateTrajectoryController();

  // it should be holding the current point
  expectHoldingPointDeactivated(deactivated_positions);

  // reactivate
  // wait so controller would have processed the third point when reactivated -> but it shouldn't
  std::this_thread::sleep_for(std::chrono::milliseconds(3000));

  AssignInterfaces(false, deactivated_positions);
  ASSERT_TRUE(activate_succeeds(traj_controller_));

  // it should still be holding the position at time of deactivation
  // i.e., active but trivial trajectory (one point only)
  traj_controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));
  expectCommandPoint(deactivated_positions);

  executor.cancel();
}

/**
 * @brief test if correct topic is received, consistent with parameters
 *
 * this test doesn't use class variables but subscribes to the state topic
 */
TEST_P(TrajectoryControllerTestParameterized, state_topic_consistency)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {});
  subscribeToState(executor);
  updateController();

  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();

  size_t n_joints = joint_names_.size();

  for (unsigned int i = 0; i < n_joints; ++i)
  {
    EXPECT_EQ(joint_names_[i], state->joint_names[i]);
  }

  // No trajectory by default, no reference state or error
  EXPECT_TRUE(
    state->reference.positions.empty() || state->reference.positions == INITIAL_POS_JOINTS);
  EXPECT_TRUE(
    state->reference.velocities.empty() || state->reference.velocities == INITIAL_VEL_JOINTS);
  EXPECT_TRUE(
    state->reference.accelerations.empty() || state->reference.accelerations == INITIAL_EFF_JOINTS);

  std::vector<double> zeros(3, 0);
  EXPECT_EQ(state->error.positions, zeros);
  EXPECT_TRUE(state->error.velocities.empty() || state->error.velocities == zeros);
  EXPECT_TRUE(state->error.accelerations.empty() || state->error.accelerations == zeros);

  // expect feedback including all state_interfaces
  EXPECT_EQ(n_joints, state->feedback.positions.size());
  if (
    std::find(state_interface_types_.begin(), state_interface_types_.end(), "velocity") ==
    state_interface_types_.end())
  {
    EXPECT_TRUE(state->feedback.velocities.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->feedback.velocities.size());
  }
  if (
    std::find(state_interface_types_.begin(), state_interface_types_.end(), "acceleration") ==
    state_interface_types_.end())
  {
    EXPECT_TRUE(state->feedback.accelerations.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->feedback.accelerations.size());
  }

  // expect output including all command_interfaces
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "position") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.positions.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.positions.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "velocity") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.velocities.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.velocities.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "acceleration") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.accelerations.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.accelerations.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "effort") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.effort.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.effort.size());
  }
}

/**
 * @brief same as state_topic_consistency but with #command-joints < #dof
 */
TEST_P(TrajectoryControllerTestParameterized, state_topic_consistency_command_joints_less_than_dof)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<std::string> command_joint_names{joint_names_[0], joint_names_[1]};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  SetUpAndActivateTrajectoryController(executor, {command_joint_names_param});
  subscribeToState(executor);
  updateController();

  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();

  size_t n_joints = joint_names_.size();

  for (unsigned int i = 0; i < n_joints; ++i)
  {
    EXPECT_EQ(joint_names_[i], state->joint_names[i]);
  }

  // No trajectory by default, no reference state or error
  EXPECT_TRUE(
    state->reference.positions.empty() || state->reference.positions == INITIAL_POS_JOINTS);
  EXPECT_TRUE(
    state->reference.velocities.empty() || state->reference.velocities == INITIAL_VEL_JOINTS);
  EXPECT_TRUE(
    state->reference.accelerations.empty() || state->reference.accelerations == INITIAL_EFF_JOINTS);

  std::vector<double> zeros(3, 0);
  EXPECT_EQ(state->error.positions, zeros);
  EXPECT_TRUE(state->error.velocities.empty() || state->error.velocities == zeros);
  EXPECT_TRUE(state->error.accelerations.empty() || state->error.accelerations == zeros);

  // expect feedback including all state_interfaces
  EXPECT_EQ(n_joints, state->feedback.positions.size());
  if (
    std::find(state_interface_types_.begin(), state_interface_types_.end(), "velocity") ==
    state_interface_types_.end())
  {
    EXPECT_TRUE(state->feedback.velocities.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->feedback.velocities.size());
  }
  if (
    std::find(state_interface_types_.begin(), state_interface_types_.end(), "acceleration") ==
    state_interface_types_.end())
  {
    EXPECT_TRUE(state->feedback.accelerations.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->feedback.accelerations.size());
  }

  // expect output including all command_interfaces
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "position") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.positions.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.positions.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "velocity") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.velocities.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.velocities.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "acceleration") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.accelerations.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.accelerations.size());
  }
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "effort") ==
    command_interface_types_.end())
  {
    EXPECT_TRUE(state->output.effort.empty());
  }
  else
  {
    EXPECT_EQ(n_joints, state->output.effort.size());
  }
}

TEST_F(TrajectoryControllerTest, time_from_start_populated)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {});
  subscribeToState(executor);

  // schedule a single waypoint at 100ms:
  builtin_interfaces::msg::Duration tfs;
  tfs.sec = 0;
  tfs.nanosec = 100000000u;
  publish(tfs, {INITIAL_POS_JOINTS}, rclcpp::Time(0));
  traj_controller_->wait_for_trajectory(executor);

  // update for 0.2s
  updateController(rclcpp::Duration::from_seconds(0.2));
  // give the publish timer one more spin
  executor.spin_some();

  auto state = getState();
  ASSERT_TRUE(state);
  // should be around 0.2s
  EXPECT_EQ(state->feedback.time_from_start.sec, 0u);
  EXPECT_NEAR(state->feedback.time_from_start.nanosec, 200000000u, 10000000u);
  EXPECT_EQ(state->reference.time_from_start.sec, 0u);
  EXPECT_NEAR(state->reference.time_from_start.nanosec, 200000000u, 10000000u);
}

/**
 * @brief check if dynamic parameters are updated
 */
TEST_P(TrajectoryControllerTestParameterized, update_dynamic_parameters)
{
  rclcpp::executors::MultiThreadedExecutor executor;

  SetUpAndActivateTrajectoryController(executor);

  updateControllerAsync();
  auto pids = traj_controller_->get_pids();

  if (traj_controller_->use_closed_loop_pid_adapter())
  {
    EXPECT_EQ(pids.size(), 3);
    auto gain_0 = pids.at(0)->get_gains();
    EXPECT_EQ(gain_0.p_gain_, 0.0);

    double kp = 1.0;
    SetPidParameters(kp);
    updateControllerAsync();

    pids = traj_controller_->get_pids();
    EXPECT_EQ(pids.size(), 3);
    gain_0 = pids.at(0)->get_gains();
    EXPECT_EQ(gain_0.p_gain_, kp);
  }
  else
  {
    // nothing to check here, skip further test
    EXPECT_EQ(pids.size(), 0);
  }

  executor.cancel();
}

/**
 * @brief check if dynamic tolerances are updated
 */
TEST_P(TrajectoryControllerTestParameterized, update_dynamic_tolerances)
{
  rclcpp::executors::MultiThreadedExecutor executor;

  SetUpAndActivateTrajectoryController(executor);

  updateControllerAsync();

  // test default parameters
  {
    auto tols = traj_controller_->get_tolerances();
    EXPECT_EQ(tols.goal_time_tolerance, 10.0);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      EXPECT_EQ(tols.state_tolerance.at(i).position, 0.0);
      EXPECT_EQ(tols.goal_state_tolerance.at(i).position, 0.0);
      EXPECT_EQ(tols.goal_state_tolerance.at(i).velocity, 0.01);
    }
  }

  // change parameters, update and see what happens
  std::vector<rclcpp::Parameter> new_tolerances{
    rclcpp::Parameter("constraints.goal_time", 1.0),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.02),
    rclcpp::Parameter("constraints.joint1.trajectory", 1.0),
    rclcpp::Parameter("constraints.joint2.trajectory", 2.0),
    rclcpp::Parameter("constraints.joint3.trajectory", 3.0),
    rclcpp::Parameter("constraints.joint1.goal", 10.0),
    rclcpp::Parameter("constraints.joint2.goal", 20.0),
    rclcpp::Parameter("constraints.joint3.goal", 30.0)};
  for (const auto & param : new_tolerances)
  {
    traj_controller_->get_node()->set_parameter(param);
  }
  updateControllerAsync();

  {
    auto tols = traj_controller_->get_tolerances();
    EXPECT_EQ(tols.goal_time_tolerance, 1.0);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      EXPECT_EQ(tols.state_tolerance.at(i).position, static_cast<double>(i) + 1.0);
      EXPECT_EQ(tols.goal_state_tolerance.at(i).position, 10.0 * (static_cast<double>(i) + 1.0));
      EXPECT_EQ(tols.goal_state_tolerance.at(i).velocity, 0.02);
    }
  }

  executor.cancel();
}

/**
 * @brief check if hold on startup
 */
TEST_P(TrajectoryControllerTestParameterized, hold_on_startup)
{
  rclcpp::executors::MultiThreadedExecutor executor;

  SetUpAndActivateTrajectoryController(executor, {});

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  updateControllerAsync(rclcpp::Duration(FIRST_POINT_TIME));
  // after startup, we expect an active trajectory:
  ASSERT_TRUE(traj_controller_->has_active_traj());
  // one point, being the position at startup
  std::vector<double> initial_positions{INITIAL_POS_JOINT1, INITIAL_POS_JOINT2, INITIAL_POS_JOINT3};
  expectCommandPoint(initial_positions);

  executor.cancel();
}

/**
 * @brief check if calculated trajectory error is correct (angle wraparound) for continuous joints
 */
TEST_P(TrajectoryControllerTestParameterized, compute_error_angle_wraparound_true)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(
    executor, params, true, 0.0, 1.0, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, INITIAL_ACC_JOINTS,
    INITIAL_EFF_JOINTS, test_trajectory_controllers::urdf_rrrbot_continuous);

  size_t n_joints = joint_names_.size();

  // send msg
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  std::vector<std::vector<double>> points_accelerations{
    {{0.1, 0.1, 0.1}}, {{0.5, 0.5, 0.5}}, {{0.6, 0.6, 0.6}}};
  // *INDENT-ON*

  trajectory_msgs::msg::JointTrajectoryPoint error, current, desired;
  current.positions = {points[0].begin(), points[0].end()};
  current.velocities = {points_velocities[0].begin(), points_velocities[0].end()};
  current.accelerations = {points_accelerations[0].begin(), points_accelerations[0].end()};
  traj_controller_->resize_joint_trajectory_point(error, n_joints);

  // zero error
  desired = current;
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    EXPECT_NEAR(error.positions[i], 0., EPS);
    if (traj_controller_->has_velocity_state_interface())
    {
      // expect: error.velocities = desired.velocities - current.velocities;
      EXPECT_NEAR(error.velocities[i], 0., EPS);
    }
    if (
      traj_controller_->has_acceleration_state_interface() &&
      traj_controller_->has_acceleration_command_interface())
    {
      // expect: error.accelerations = desired.accelerations - current.accelerations;
      EXPECT_NEAR(error.accelerations[i], 0., EPS);
    }
  }

  // angle wraparound of position error
  desired.positions[0] += 3.0 * M_PI_2;
  desired.velocities[0] += 1.0;
  desired.accelerations[0] += 1.0;
  traj_controller_->resize_joint_trajectory_point(error, n_joints);
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    if (i == 0)
    {
      EXPECT_NEAR(
        error.positions[i], desired.positions[i] - current.positions[i] - 2.0 * M_PI, EPS);
    }
    else
    {
      EXPECT_NEAR(error.positions[i], desired.positions[i] - current.positions[i], EPS);
    }

    if (traj_controller_->has_velocity_state_interface())
    {
      // expect: error.velocities = desired.velocities - current.velocities;
      EXPECT_NEAR(error.velocities[i], desired.velocities[i] - current.velocities[i], EPS);
    }
    if (
      traj_controller_->has_acceleration_state_interface() &&
      traj_controller_->has_acceleration_command_interface())
    {
      // expect: error.accelerations = desired.accelerations - current.accelerations;
      EXPECT_NEAR(error.accelerations[i], desired.accelerations[i] - current.accelerations[i], EPS);
    }
  }

  // empty desired velocities should yield zero velocity error without out-of-bounds access
  desired.velocities.clear();
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    if (traj_controller_->has_velocity_state_interface())
    {
      EXPECT_NEAR(error.velocities[i], 0., EPS);
    }
  }

  executor.cancel();
}

/**
 * @brief check if calculated trajectory error is correct (no angle wraparound) for revolute joints
 */
TEST_P(TrajectoryControllerTestParameterized, compute_error_angle_wraparound_false)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(
    executor, params, true, 0.0, 1.0, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, INITIAL_ACC_JOINTS,
    INITIAL_EFF_JOINTS, test_trajectory_controllers::urdf_rrrbot_revolute);

  size_t n_joints = joint_names_.size();

  // send msg
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  std::vector<std::vector<double>> points_accelerations{
    {{0.1, 0.1, 0.1}}, {{0.5, 0.5, 0.5}}, {{0.6, 0.6, 0.6}}};
  // *INDENT-ON*

  trajectory_msgs::msg::JointTrajectoryPoint error, current, desired;
  current.positions = {points[0].begin(), points[0].end()};
  current.velocities = {points_velocities[0].begin(), points_velocities[0].end()};
  current.accelerations = {points_accelerations[0].begin(), points_accelerations[0].end()};
  traj_controller_->resize_joint_trajectory_point(error, n_joints);

  // zero error
  desired = current;
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    EXPECT_NEAR(error.positions[i], 0., EPS);
    if (traj_controller_->has_velocity_state_interface())
    {
      // expect: error.velocities = desired.velocities - current.velocities;
      EXPECT_NEAR(error.velocities[i], 0., EPS);
    }
    if (
      traj_controller_->has_acceleration_state_interface() &&
      traj_controller_->has_acceleration_command_interface())
    {
      // expect: error.accelerations = desired.accelerations - current.accelerations;
      EXPECT_NEAR(error.accelerations[i], 0., EPS);
    }
  }

  // no normalization of position error
  desired.positions[0] += 3.0 * M_PI_4;
  desired.velocities[0] += 1.0;
  desired.accelerations[0] += 1.0;
  traj_controller_->resize_joint_trajectory_point(error, n_joints);
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    EXPECT_NEAR(error.positions[i], desired.positions[i] - current.positions[i], EPS);
    if (traj_controller_->has_velocity_state_interface())
    {
      // expect: error.velocities = desired.velocities - current.velocities;
      EXPECT_NEAR(error.velocities[i], desired.velocities[i] - current.velocities[i], EPS);
    }
    if (
      traj_controller_->has_acceleration_state_interface() &&
      traj_controller_->has_acceleration_command_interface())
    {
      // expect: error.accelerations = desired.accelerations - current.accelerations;
      EXPECT_NEAR(error.accelerations[i], desired.accelerations[i] - current.accelerations[i], EPS);
    }
  }

  // empty desired velocities should yield zero velocity error without out-of-bounds access
  desired.velocities.clear();
  for (size_t i = 0; i < n_joints; ++i)
  {
    traj_controller_->testable_compute_error_for_joint(error, i, current, desired);
    if (traj_controller_->has_velocity_state_interface())
    {
      EXPECT_NEAR(error.velocities[i], 0., EPS);
    }
  }

  executor.cancel();
}

/**
 * @brief check if position error of revolute joints aren't wrapped around (state topic)
 */
TEST_P(TrajectoryControllerTestParameterized, position_error_not_angle_wraparound)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double k_p = 10.0;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(
    executor, params, true, k_p, 0.0, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, INITIAL_ACC_JOINTS,
    INITIAL_EFF_JOINTS, test_trajectory_controllers::urdf_rrrbot_revolute);

  size_t n_joints = joint_names_.size();

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(300);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> effort{
    {{0.3, 0.4, 0.6}}, {{1.7, 1.8, 1.9}}, {{2.10, 2.11, 2.12}}};
  std::vector<std::vector<double>> empty_effort;
  // *INDENT-ON*
  publish(
    time_from_start, points, rclcpp::Time(), {}, {},
    traj_controller_->has_effort_command_interface() ? effort : empty_effort);
  traj_controller_->wait_for_trajectory(executor);

  const rclcpp::Duration controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());
  auto end_time = updateControllerAsync(
    rclcpp::Duration(FIRST_POINT_TIME) - controller_period, rclcpp::Time(0, 0, RCL_STEADY_TIME),
    controller_period);

  if (traj_controller_->has_position_command_interface())
  {
    // check command interface
    // One step before the first point, the target should hit the setpoint
    EXPECT_NEAR(points[0][0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][1], pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][2], pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  // Propagate to actual setpoint time
  traj_controller_->update(end_time + controller_period, controller_period);

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto command_next = traj_controller_->get_command_next();
  auto state_error = traj_controller_->get_state_error();

  // no update of state_interface
  EXPECT_EQ(state_feedback.positions, INITIAL_POS_JOINTS);

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());
  EXPECT_EQ(n_joints, state_feedback.positions.size());
  EXPECT_EQ(n_joints, state_error.positions.size());

  // are the correct reference positions used?
  EXPECT_NEAR(points[0][0], state_reference.positions[0], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][1], state_reference.positions[1], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][2], state_reference.positions[2], COMMON_THRESHOLD);

  // no normalization of position error
  EXPECT_NEAR(state_error.positions[0], state_reference.positions[0] - INITIAL_POS_JOINTS[0], EPS);
  EXPECT_NEAR(state_error.positions[1], state_reference.positions[1] - INITIAL_POS_JOINTS[1], EPS);
  EXPECT_NEAR(state_error.positions[2], state_reference.positions[2] - INITIAL_POS_JOINTS[2], EPS);

  if (traj_controller_->has_velocity_command_interface())
  {
    // use_closed_loop_pid_adapter_
    if (traj_controller_->use_closed_loop_pid_adapter())
    {
      // we expect u = k_p * (s_d-s) for positions
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]),
        vel_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]),
        vel_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[2] - INITIAL_POS_JOINTS[2]),
        vel_cmd_interfaces_[2]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
    else
    {
      // interpolated points_velocities only
      // check command interface
      EXPECT_LT(0.0, vel_cmd_interfaces_[0]->get_optional().value());
      EXPECT_LT(0.0, vel_cmd_interfaces_[1]->get_optional().value());
      EXPECT_LT(0.0, vel_cmd_interfaces_[2]->get_optional().value());
    }
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      // with position and effort command interface, we expect u = ff for feed forward effort,
      // positions are passed directly to the position command interface (no PID is done)
      EXPECT_NEAR(
        state_reference.effort[0], eff_cmd_interfaces_[0]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort[1], eff_cmd_interfaces_[1]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort[2], eff_cmd_interfaces_[2]->get_optional().value(),
        COMMON_THRESHOLD);
    }
    else
    {
      // with effort command interface, use_closed_loop_pid_adapter is always true
      // we expect u = k_p * (s_d-s) + ff for positions and feed forward effort
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]) + command_next.effort[0],
        eff_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]) + command_next.effort[1],
        eff_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[2] - INITIAL_POS_JOINTS[2]) + command_next.effort[2],
        eff_cmd_interfaces_[2]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
  }

  executor.cancel();
}

/**
 * @brief check if position error of continuous joints are wrapped around (state topic)
 */
TEST_P(TrajectoryControllerTestParameterized, position_error_angle_wraparound)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double k_p = 10.0;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(
    executor, params, true, k_p, 0.0, INITIAL_POS_JOINTS, INITIAL_VEL_JOINTS, INITIAL_ACC_JOINTS,
    INITIAL_EFF_JOINTS, test_trajectory_controllers::urdf_rrrbot_continuous);

  size_t n_joints = joint_names_.size();

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(300);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> effort{
    {{0.3, 0.4, 0.6}}, {{1.7, 1.8, 1.9}}, {{2.10, 2.11, 2.12}}};
  std::vector<std::vector<double>> empty_effort;
  // *INDENT-ON*
  publish(
    time_from_start, points, rclcpp::Time(), {}, {},
    traj_controller_->has_effort_command_interface() ? effort : empty_effort);
  traj_controller_->wait_for_trajectory(executor);

  const rclcpp::Duration controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());
  auto end_time = updateControllerAsync(
    rclcpp::Duration(FIRST_POINT_TIME) - controller_period, rclcpp::Time(0, 0, RCL_STEADY_TIME),
    controller_period);

  if (traj_controller_->has_position_command_interface())
  {
    // check command interface
    // One step before the first point, the target should hit the setpoint
    EXPECT_NEAR(points[0][0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][1], pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][2], pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  // Propagate to actual setpoint time
  traj_controller_->update(end_time + controller_period, controller_period);

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto command_next = traj_controller_->get_command_next();
  auto state_error = traj_controller_->get_state_error();

  // no update of state_interface
  EXPECT_EQ(state_feedback.positions, INITIAL_POS_JOINTS);

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());
  EXPECT_EQ(n_joints, state_feedback.positions.size());
  EXPECT_EQ(n_joints, state_error.positions.size());

  // are the correct reference positions used?
  EXPECT_NEAR(points[0][0], state_reference.positions[0], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][1], state_reference.positions[1], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][2], state_reference.positions[2], COMMON_THRESHOLD);

  // is error.positions[2] wrapped around?
  EXPECT_NEAR(state_error.positions[0], state_reference.positions[0] - INITIAL_POS_JOINTS[0], EPS);
  EXPECT_NEAR(state_error.positions[1], state_reference.positions[1] - INITIAL_POS_JOINTS[1], EPS);
  EXPECT_NEAR(
    state_error.positions[2], state_reference.positions[2] - INITIAL_POS_JOINTS[2] - 2 * M_PI, EPS);

  if (traj_controller_->has_velocity_command_interface())
  {
    // use_closed_loop_pid_adapter_
    if (traj_controller_->use_closed_loop_pid_adapter())
    {
      // we expect u = k_p * (s_d-s) for joint0 and joint1
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]),
        vel_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]),
        vel_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
      // is error of positions[2] wrapped around?
      EXPECT_GT(
        0.0,
        vel_cmd_interfaces_[2]->get_optional().value());  // direction change because of angle wrap
      EXPECT_NEAR(
        k_p * (state_reference.positions[2] - INITIAL_POS_JOINTS[2] - 2 * M_PI),
        vel_cmd_interfaces_[2]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
    else
    {
      // interpolated points_velocities only
      // check command interface
      EXPECT_LT(0.0, vel_cmd_interfaces_[0]->get_optional().value());
      EXPECT_LT(0.0, vel_cmd_interfaces_[1]->get_optional().value());
      EXPECT_LT(0.0, vel_cmd_interfaces_[2]->get_optional().value());
    }
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      // with position and effort command interface, we expect u = ff for feed forward effort,
      // positions are passed directly to the position command interface (no PID is done)
      EXPECT_NEAR(
        state_reference.effort[0], eff_cmd_interfaces_[0]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort[1], eff_cmd_interfaces_[1]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort[2], eff_cmd_interfaces_[2]->get_optional().value(),
        COMMON_THRESHOLD);
    }
    else
    {
      // with effort command interface, use_closed_loop_pid_adapter is always true
      // we expect u = k_p * (s_d-s) + ff for positions and feed forward effort
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]) + command_next.effort[0],
        eff_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]) + command_next.effort[1],
        eff_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
      // is error of positions[2] wrapped around?
      EXPECT_GT(0.0, eff_cmd_interfaces_[2]->get_optional().value());
      EXPECT_NEAR(
        k_p * (state_reference.positions[2] - INITIAL_POS_JOINTS[2] - 2 * M_PI) +
          command_next.effort[2],
        eff_cmd_interfaces_[2]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
  }

  executor.cancel();
}

/**
 * @brief check if trajectory error is calculated correctly in case #command-joints < #dof
 */
TEST_P(TrajectoryControllerTestParameterized, trajectory_error_command_joints_less_than_dof)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double k_p = 10.0;
  std::vector<std::string> command_joint_names{joint_names_[0], joint_names_[1]};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  std::vector<rclcpp::Parameter> params = {command_joint_names_param};
  SetUpAndActivateTrajectoryController(executor, params, true, k_p, 0.0);

  size_t n_joints = joint_names_.size();

  // send msg for all joints
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  std::vector<std::vector<double>> points_effort{
    {{0.3, 0.4, 0.6}}, {{1.7, 1.8, 1.9}}, {{2.10, 2.11, 2.12}}};
  std::vector<std::vector<double>> empty_effort;
  // *INDENT-ON*
  publish(
    time_from_start, points, rclcpp::Time(), {}, points_velocities,
    traj_controller_->has_effort_command_interface() ? points_effort : empty_effort);
  traj_controller_->wait_for_trajectory(executor);

  const rclcpp::Duration controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());
  auto end_time = updateControllerAsync(
    rclcpp::Duration(FIRST_POINT_TIME) - controller_period, rclcpp::Time(0, 0, RCL_STEADY_TIME),
    controller_period);

  if (traj_controller_->has_position_command_interface())
  {
    // check command interface
    // One step before the first point, the target should hit the setpoint
    EXPECT_NEAR(points[0][0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][1], pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_TRUE(std::isnan(traj_controller_->get_current_command().positions[2]));
  }

  // Propagate to actual setpoint time
  traj_controller_->update(end_time + controller_period, controller_period);

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto state_error = traj_controller_->get_state_error();
  auto current_command = traj_controller_->get_current_command();

  // no update of state_interface
  EXPECT_EQ(state_feedback.positions, INITIAL_POS_JOINTS);

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());
  EXPECT_EQ(n_joints, state_feedback.positions.size());
  EXPECT_EQ(n_joints, state_error.positions.size());

  // are the correct reference positions used?
  EXPECT_NEAR(points[0][0], state_reference.positions[0], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][1], state_reference.positions[1], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][2], state_reference.positions[2], COMMON_THRESHOLD);

  // no normalization of position error
  EXPECT_NEAR(state_error.positions[0], state_reference.positions[0] - INITIAL_POS_JOINTS[0], EPS);
  EXPECT_NEAR(state_error.positions[1], state_reference.positions[1] - INITIAL_POS_JOINTS[1], EPS);
  EXPECT_NEAR(state_error.positions[2], state_reference.positions[2] - INITIAL_POS_JOINTS[2], EPS);

  if (traj_controller_->has_velocity_command_interface())
  {
    // check command interface
    EXPECT_LT(0.0, vel_cmd_interfaces_[0]->get_optional().value());
    EXPECT_LT(0.0, vel_cmd_interfaces_[1]->get_optional().value());
    EXPECT_TRUE(std::isnan(current_command.velocities[2]));

    // use_closed_loop_pid_adapter_
    if (traj_controller_->use_closed_loop_pid_adapter())
    {
      // we expect u = k_p * (s_d-s)
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]),
        vel_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]),
        vel_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      EXPECT_NEAR(
        state_reference.effort.at(0), eff_cmd_interfaces_[0]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort.at(1), eff_cmd_interfaces_[1]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_TRUE(std::isnan(current_command.effort[2]));
    }
    else
    {
      // effort should be nonzero, because we use PID with feedforward term
      EXPECT_LT(points_effort[0].at(0), eff_cmd_interfaces_[0]->get_optional().value());
      EXPECT_LT(points_effort[0].at(1), eff_cmd_interfaces_[1]->get_optional().value());
      EXPECT_TRUE(std::isnan(current_command.effort[2]));
    }
  }

  executor.cancel();
}

/**
 * @brief check if trajectory error is calculated correctly in case #command-joints < #dof, but with
 * jumbled order of command joints
 */
TEST_P(TrajectoryControllerTestParameterized, trajectory_error_command_joints_less_than_dof_jumbled)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double k_p = 10.0;
  std::vector<std::string> command_joint_names{joint_names_[1], joint_names_[0]};
  const rclcpp::Parameter command_joint_names_param("command_joints", command_joint_names);
  std::vector<rclcpp::Parameter> params = {command_joint_names_param};
  SetUpAndActivateTrajectoryController(executor, params, true, k_p, 0.0);

  size_t n_joints = joint_names_.size();

  // send msg for all joints
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  std::vector<std::vector<double>> points_effort{
    {{0.3, 0.4, 0.6}}, {{1.7, 1.8, 1.9}}, {{2.10, 2.11, 2.12}}};
  std::vector<std::vector<double>> empty_effort;
  // *INDENT-ON*
  publish(
    time_from_start, points, rclcpp::Time(), {}, points_velocities,
    traj_controller_->has_effort_command_interface() ? points_effort : empty_effort);
  traj_controller_->wait_for_trajectory(executor);

  const rclcpp::Duration controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());
  auto end_time = updateControllerAsync(
    rclcpp::Duration(FIRST_POINT_TIME) - controller_period, rclcpp::Time(0, 0, RCL_STEADY_TIME),
    controller_period);

  if (traj_controller_->has_position_command_interface())
  {
    // check command interface
    // One step before the first point, the target should hit the setpoint
    EXPECT_NEAR(points[0][0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(points[0][1], pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_TRUE(std::isnan(traj_controller_->get_current_command().positions[2]));
  }

  // Propagate to actual setpoint time
  traj_controller_->update(end_time + controller_period, controller_period);

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto state_error = traj_controller_->get_state_error();
  auto current_command = traj_controller_->get_current_command();

  // no update of state_interface
  EXPECT_EQ(state_feedback.positions, INITIAL_POS_JOINTS);

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());
  EXPECT_EQ(n_joints, state_feedback.positions.size());
  EXPECT_EQ(n_joints, state_error.positions.size());

  // are the correct reference positions used?
  EXPECT_NEAR(points[0][0], state_reference.positions[0], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][1], state_reference.positions[1], COMMON_THRESHOLD);
  EXPECT_NEAR(points[0][2], state_reference.positions[2], COMMON_THRESHOLD);

  // no normalization of position error
  EXPECT_NEAR(state_error.positions[0], state_reference.positions[0] - INITIAL_POS_JOINTS[0], EPS);
  EXPECT_NEAR(state_error.positions[1], state_reference.positions[1] - INITIAL_POS_JOINTS[1], EPS);
  EXPECT_NEAR(state_error.positions[2], state_reference.positions[2] - INITIAL_POS_JOINTS[2], EPS);

  if (traj_controller_->has_velocity_command_interface())
  {
    // check command interface
    EXPECT_LT(0.0, vel_cmd_interfaces_[0]->get_optional().value());
    EXPECT_LT(0.0, vel_cmd_interfaces_[1]->get_optional().value());
    EXPECT_TRUE(std::isnan(current_command.velocities[2]));

    // use_closed_loop_pid_adapter_
    if (traj_controller_->use_closed_loop_pid_adapter())
    {
      // we expect u = k_p * (s_d-s)
      EXPECT_NEAR(
        k_p * (state_reference.positions[0] - INITIAL_POS_JOINTS[0]),
        vel_cmd_interfaces_[0]->get_optional().value(), k_p * COMMON_THRESHOLD);
      EXPECT_NEAR(
        k_p * (state_reference.positions[1] - INITIAL_POS_JOINTS[1]),
        vel_cmd_interfaces_[1]->get_optional().value(), k_p * COMMON_THRESHOLD);
    }
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      EXPECT_NEAR(
        state_reference.effort.at(0), eff_cmd_interfaces_[0]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_NEAR(
        state_reference.effort.at(1), eff_cmd_interfaces_[1]->get_optional().value(),
        COMMON_THRESHOLD);
      EXPECT_TRUE(std::isnan(current_command.effort[2]));
    }
    else
    {
      // effort should be nonzero, because we use PID with feedforward term
      EXPECT_LT(points_effort[0].at(0), eff_cmd_interfaces_[0]->get_optional().value());
      EXPECT_LT(points_effort[0].at(1), eff_cmd_interfaces_[1]->get_optional().value());
      EXPECT_TRUE(std::isnan(current_command.effort[2]));
    }
  }

  executor.cancel();
}

/**
 * @brief cmd_timeout must be greater than constraints.goal_time
 */
TEST_P(TrajectoryControllerTestParameterized, accept_correct_cmd_timeout)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // zero is default value, just for demonstration
  double cmd_timeout = 3.0;
  rclcpp::Parameter cmd_timeout_parameter("cmd_timeout", cmd_timeout);
  rclcpp::Parameter goal_time_parameter("constraints.goal_time", 2.0);
  SetUpAndActivateTrajectoryController(
    executor, {cmd_timeout_parameter, goal_time_parameter}, false);

  EXPECT_DOUBLE_EQ(cmd_timeout, traj_controller_->get_cmd_timeout());
}

/**
 * @brief cmd_timeout must be greater than constraints.goal_time
 */
TEST_P(TrajectoryControllerTestParameterized, decline_false_cmd_timeout)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // zero is default value, just for demonstration
  rclcpp::Parameter cmd_timeout_parameter("cmd_timeout", 1.0);
  rclcpp::Parameter goal_time_parameter("constraints.goal_time", 2.0);
  SetUpAndActivateTrajectoryController(
    executor, {cmd_timeout_parameter, goal_time_parameter}, false);

  EXPECT_DOUBLE_EQ(0.0, traj_controller_->get_cmd_timeout());
}

/**
 * @brief check if no timeout is triggered
 */
// TODO(anyone) make test independent of clock source to use updateControllerAsync
TEST_P(TrajectoryControllerTestParameterized, no_timeout)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  // zero is default value, just for demonstration
  rclcpp::Parameter cmd_timeout_parameter("cmd_timeout", 0.0);
  SetUpAndActivateTrajectoryController(executor, {cmd_timeout_parameter}, false);

  size_t n_joints = joint_names_.size();

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  // *INDENT-ON*
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME) * 4);

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto state_error = traj_controller_->get_state_error();

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());

  // is the trajectory still active?
  EXPECT_TRUE(traj_controller_->has_active_traj());
  // should still hold the points from above
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());
  EXPECT_NEAR(state_reference.positions[0], points.at(2).at(0), 1e-2);
  EXPECT_NEAR(state_reference.positions[1], points.at(2).at(1), 1e-2);
  EXPECT_NEAR(state_reference.positions[2], points.at(2).at(2), 1e-2);
  // value of velocities is different from above due to spline interpolation
  EXPECT_GT(state_reference.velocities[0], 0.0);
  EXPECT_GT(state_reference.velocities[1], 0.0);
  EXPECT_GT(state_reference.velocities[2], 0.0);

  executor.cancel();
}

/**
 * @brief check if timeout is triggered
 */
// TODO(anyone) make test independent of clock source to use updateControllerAsync
TEST_P(TrajectoryControllerTestParameterized, timeout)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  rclcpp::Parameter cmd_timeout_parameter("cmd_timeout", cmd_timeout);
  // timeout only activates when cmd_timeout > constraints.goal_time
  rclcpp::Parameter goal_time_parameter("constraints.goal_time", 0.001);
  double kp = 1.0;  // activate feedback control for testing velocity/effort PID
  SetUpAndActivateTrajectoryController(
    executor, {cmd_timeout_parameter, goal_time_parameter}, false, kp);

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  // *INDENT-ON*

  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);

  // update until end of trajectory -> no timeout should have occurred
  updateController(rclcpp::Duration(FIRST_POINT_TIME) * 3);
  // is a trajectory active?
  EXPECT_TRUE(traj_controller_->has_active_traj());
  // should have the trajectory with three points
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());

  // update until timeout should have happened
  updateController(rclcpp::Duration(FIRST_POINT_TIME));

  // after timeout, set_hold_position adds a new trajectory
  // is a trajectory active?
  EXPECT_TRUE(traj_controller_->has_active_traj());
  // should be not more than one point now (from hold position)
  EXPECT_FALSE(traj_controller_->has_nontrivial_traj());
  // should hold last position with zero velocity
  if (traj_controller_->has_position_command_interface())
  {
    expectCommandPoint(points.at(2));
  }
  else
  {
    // no integration to position state interface from velocity/acceleration
    expectCommandPoint(INITIAL_POS_JOINTS);
  }

  executor.cancel();
}

/**
 * @brief check if use_closed_loop_pid is active
 */
TEST_P(TrajectoryControllerTestParameterized, use_closed_loop_pid)
{
  rclcpp::executors::MultiThreadedExecutor executor;

  SetUpAndActivateTrajectoryController(executor);

  if (
    (traj_controller_->has_velocity_command_interface() &&
     !traj_controller_->has_position_command_interface() &&
     !traj_controller_->has_effort_command_interface() &&
     !traj_controller_->has_acceleration_command_interface()) ||
    (traj_controller_->has_effort_command_interface() &&
     !traj_controller_->has_position_command_interface()))
  {
    EXPECT_TRUE(traj_controller_->use_closed_loop_pid_adapter());
  }
}

/**
 * @brief check if velocity error is calculated correctly
 */
TEST_P(TrajectoryControllerTestParameterized, velocity_error)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {}, true);

  size_t n_joints = joint_names_.size();

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points_positions{
    {{3.3, 4.4, 6.6}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.1, 0.1, 0.1}}, {{0.2, 0.2, 0.2}}, {{0.3, 0.3, 0.3}}};
  // *INDENT-ON*
  publish(time_from_start, points_positions, rclcpp::Time(), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);

  updateControllerAsync(rclcpp::Duration(FIRST_POINT_TIME));

  // get states from class variables
  auto state_feedback = traj_controller_->get_state_feedback();
  auto state_reference = traj_controller_->get_state_reference();
  auto state_error = traj_controller_->get_state_error();

  // has the msg the correct vector sizes?
  EXPECT_EQ(n_joints, state_reference.positions.size());
  EXPECT_EQ(n_joints, state_feedback.positions.size());
  EXPECT_EQ(n_joints, state_error.positions.size());
  if (traj_controller_->has_velocity_state_interface())
  {
    EXPECT_EQ(n_joints, state_reference.velocities.size());
    EXPECT_EQ(n_joints, state_feedback.velocities.size());
    EXPECT_EQ(n_joints, state_error.velocities.size());
  }
  if (traj_controller_->has_acceleration_state_interface())
  {
    EXPECT_EQ(n_joints, state_reference.accelerations.size());
    EXPECT_EQ(n_joints, state_feedback.accelerations.size());
    EXPECT_EQ(n_joints, state_error.accelerations.size());
  }

  // no change in state interface should happen
  if (traj_controller_->has_velocity_state_interface())
  {
    EXPECT_EQ(state_feedback.velocities, INITIAL_VEL_JOINTS);
  }
  // is the velocity error correct?
  if (traj_controller_->has_velocity_state_interface())
  {
    // don't check against a value, because spline interpolation might overshoot depending on
    // interface combinations
    EXPECT_GE(state_error.velocities[0], points_velocities[0][0]);
    EXPECT_GE(state_error.velocities[1], points_velocities[0][1]);
    EXPECT_GE(state_error.velocities[2], points_velocities[0][2]);
  }

  executor.cancel();
}

/**
 * @brief test_jumbled_joint_order Test sending trajectories with a joint order different from
 * internal controller order
 */
TEST_P(TrajectoryControllerTestParameterized, test_jumbled_joint_order)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor);
  std::vector<double> points_positions = {1.0, 2.0, 3.0};
  std::vector<double> points_effort = {4.0, 5.0, 6.0};
  std::vector<size_t> jumble_map = {1, 2, 0};
  double dt = 0.25;
  {
    trajectory_msgs::msg::JointTrajectory traj_msg;
    const std::vector<std::string> jumbled_joint_names{
      joint_names_[jumble_map[0]], joint_names_[jumble_map[1]], joint_names_[jumble_map[2]]};

    traj_msg.joint_names = jumbled_joint_names;
    traj_msg.header.stamp = rclcpp::Time(0);
    traj_msg.points.resize(1);

    traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(dt);
    traj_msg.points[0].positions.resize(3);
    traj_msg.points[0].positions[0] = points_positions.at(jumble_map[0]);
    traj_msg.points[0].positions[1] = points_positions.at(jumble_map[1]);
    traj_msg.points[0].positions[2] = points_positions.at(jumble_map[2]);
    traj_msg.points[0].velocities.resize(3);
    traj_msg.points[0].accelerations.resize(3);
    if (traj_controller_->has_effort_command_interface())
    {
      traj_msg.points[0].effort.resize(3);
      traj_msg.points[0].effort[0] = points_effort.at(jumble_map[0]);
      traj_msg.points[0].effort[1] = points_effort.at(jumble_map[1]);
      traj_msg.points[0].effort[2] = points_effort.at(jumble_map[2]);
    }

    for (size_t dof = 0; dof < 3; dof++)
    {
      traj_msg.points[0].velocities[dof] =
        (traj_msg.points[0].positions[dof] -
         pos_cmd_interfaces_[jumble_map[dof]]->get_optional().value()) /
        dt;
      traj_msg.points[0].accelerations[dof] =
        (traj_msg.points[0].velocities[dof] -
         vel_cmd_interfaces_[jumble_map[dof]]->get_optional().value()) /
        dt;
    }

    trajectory_publisher_->publish(traj_msg);
  }

  traj_controller_->wait_for_trajectory(executor);
  updateControllerAsync(rclcpp::Duration::from_seconds(dt));

  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(
      points_positions.at(0), pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      points_positions.at(1), pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      points_positions.at(2), pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  if (traj_controller_->has_velocity_command_interface())
  {
    // if use_closed_loop_pid_adapter_==false: we expect desired velocities from direct sampling
    // if use_closed_loop_pid_adapter_==true: we expect desired velocities, because we use PID with
    // feedforward term only
    EXPECT_GT(0.0, vel_cmd_interfaces_[0]->get_optional().value());
    EXPECT_GT(0.0, vel_cmd_interfaces_[1]->get_optional().value());
    EXPECT_GT(0.0, vel_cmd_interfaces_[2]->get_optional().value());
  }

  if (traj_controller_->has_acceleration_command_interface())
  {
    EXPECT_GT(0.0, acc_cmd_interfaces_[0]->get_optional().value());
    EXPECT_GT(0.0, acc_cmd_interfaces_[1]->get_optional().value());
    EXPECT_GT(0.0, acc_cmd_interfaces_[2]->get_optional().value());
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      EXPECT_NEAR(
        points_effort.at(0), eff_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
      EXPECT_NEAR(
        points_effort.at(1), eff_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
      EXPECT_NEAR(
        points_effort.at(2), eff_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
    }
    else
    {
      // effort should be nonzero, because we use PID with feedforward term
      EXPECT_GT(points_effort.at(0), eff_cmd_interfaces_[0]->get_optional().value());
      EXPECT_GT(points_effort.at(1), eff_cmd_interfaces_[1]->get_optional().value());
      EXPECT_GT(points_effort.at(2), eff_cmd_interfaces_[2]->get_optional().value());
    }
  }
}

/**
 * @brief test_partial_joint_list Test sending trajectories with a subset of the controlled
 * joints
 */
TEST_P(TrajectoryControllerTestParameterized, test_partial_joint_list)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", true);

  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters});

  const double initial_joint1_cmd = pos_cmd_interfaces_[0]->get_optional().value();
  const double initial_joint2_cmd = pos_cmd_interfaces_[1]->get_optional().value();
  const double initial_joint3_cmd = pos_cmd_interfaces_[2]->get_optional().value();
  const double dt = 0.25;
  trajectory_msgs::msg::JointTrajectory traj_msg;

  {
    std::vector<size_t> jumble_map = {1, 0};
    std::vector<std::string> partial_joint_names{
      joint_names_[jumble_map[0]], joint_names_[jumble_map[1]]};
    traj_msg.joint_names = partial_joint_names;
    traj_msg.header.stamp = rclcpp::Time(0);
    traj_msg.points.resize(1);

    traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(dt);
    traj_msg.points[0].positions.resize(2);
    traj_msg.points[0].positions[0] = 2.0;
    traj_msg.points[0].positions[1] = 1.0;
    traj_msg.points[0].velocities.resize(2);
    traj_msg.points[0].accelerations.resize(2);
    for (size_t dof = 0; dof < 2; dof++)
    {
      traj_msg.points[0].velocities[dof] =
        (traj_msg.points[0].positions[dof] -
         pos_cmd_interfaces_[jumble_map[dof]]->get_optional().value()) /
        dt;
      traj_msg.points[0].accelerations[dof] =
        (traj_msg.points[0].velocities[dof] -
         vel_cmd_interfaces_[jumble_map[dof]]->get_optional().value()) /
        dt;
    }

    trajectory_publisher_->publish(traj_msg);
  }

  traj_controller_->wait_for_trajectory(executor);
  updateControllerAsync(rclcpp::Duration::from_seconds(dt));

  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(
      traj_msg.points[0].positions[1], pos_cmd_interfaces_[0]->get_optional().value(),
      COMMON_THRESHOLD);
    EXPECT_NEAR(
      traj_msg.points[0].positions[0], pos_cmd_interfaces_[1]->get_optional().value(),
      COMMON_THRESHOLD);
    EXPECT_NEAR(
      initial_joint3_cmd, pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "Joint 3 command should be current position";
  }

  if (traj_controller_->has_velocity_command_interface())
  {
    // estimate the sign of the velocity
    // joint rotates forward
    EXPECT_TRUE(is_same_sign_or_zero(
      traj_msg.points[0].positions[0] - initial_joint2_cmd,
      vel_cmd_interfaces_[0]->get_optional().value()));
    EXPECT_TRUE(is_same_sign_or_zero(
      traj_msg.points[0].positions[1] - initial_joint1_cmd,
      vel_cmd_interfaces_[1]->get_optional().value()));
    EXPECT_NEAR(0.0, vel_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "Joint 3 velocity should be 0.0 since it's not in the goal";
  }

  if (traj_controller_->has_acceleration_command_interface())
  {
    // estimate the sign of the acceleration
    // joint rotates forward
    EXPECT_TRUE(is_same_sign_or_zero(
      traj_msg.points[0].positions[0] - initial_joint2_cmd,
      acc_cmd_interfaces_[0]->get_optional().value()))
      << "Joint1: " << traj_msg.points[0].positions[0] - initial_joint2_cmd << " vs. "
      << acc_cmd_interfaces_[0]->get_optional().value();
    EXPECT_TRUE(is_same_sign_or_zero(
      traj_msg.points[0].positions[1] - initial_joint1_cmd,
      acc_cmd_interfaces_[1]->get_optional().value()))
      << "Joint2: " << traj_msg.points[0].positions[1] - initial_joint1_cmd << " vs. "
      << acc_cmd_interfaces_[1]->get_optional().value();
    EXPECT_NEAR(0.0, acc_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "Joint 3 acc should be 0.0 since it's not in the goal";
  }

  if (traj_controller_->has_effort_command_interface())
  {
    if (traj_controller_->has_position_command_interface())
    {
      EXPECT_NEAR(0.0, eff_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
      EXPECT_NEAR(0.0, eff_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
      EXPECT_NEAR(0.0, eff_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
        << "Joint 3 effort should be 0.0 since it's not in the goal";
    }
    else
    {
      // estimate the sign of the effort
      // joint rotates forward
      EXPECT_TRUE(is_same_sign_or_zero(
        traj_msg.points[0].positions[0] - initial_joint2_cmd,
        eff_cmd_interfaces_[0]->get_optional().value()));
      EXPECT_TRUE(is_same_sign_or_zero(
        traj_msg.points[0].positions[1] - initial_joint1_cmd,
        eff_cmd_interfaces_[1]->get_optional().value()));
      EXPECT_NEAR(0.0, eff_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
        << "Joint 3 effort should be 0.0 since it's not in the goal";
    }
  }

  executor.cancel();
}

/**
 * @brief test_partial_joint_list Test sending trajectories with a subset of the controlled
 * joints without allow_partial_joints_goal
 */
TEST_P(TrajectoryControllerTestParameterized, test_partial_joint_list_not_allowed)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", false);

  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters});

  const double initial_joint1_cmd = pos_cmd_interfaces_[0]->get_optional().value();
  const double initial_joint2_cmd = pos_cmd_interfaces_[1]->get_optional().value();
  const double initial_joint3_cmd = pos_cmd_interfaces_[2]->get_optional().value();
  trajectory_msgs::msg::JointTrajectory traj_msg;

  {
    std::vector<std::string> partial_joint_names{joint_names_[1], joint_names_[0]};
    traj_msg.joint_names = partial_joint_names;
    traj_msg.header.stamp = rclcpp::Time(0);
    traj_msg.points.resize(1);

    traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
    traj_msg.points[0].positions.resize(2);
    traj_msg.points[0].positions[0] = 2.0;
    traj_msg.points[0].positions[1] = 1.0;
    traj_msg.points[0].velocities.resize(2);
    traj_msg.points[0].velocities[0] = 2.0;
    traj_msg.points[0].velocities[1] = 1.0;

    trajectory_publisher_->publish(traj_msg);
  }

  traj_controller_->wait_for_trajectory(executor);
  // update for 0.5 seconds
  updateControllerAsync(rclcpp::Duration::from_seconds(0.25));

  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(
      initial_joint1_cmd, pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints command should be current position because goal was rejected";
    EXPECT_NEAR(
      initial_joint2_cmd, pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints command should be current position because goal was rejected";
    EXPECT_NEAR(
      initial_joint3_cmd, pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints command should be current position because goal was rejected";
  }

  if (traj_controller_->has_velocity_command_interface())
  {
    EXPECT_NEAR(
      INITIAL_VEL_JOINTS[0], vel_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints velocities should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_VEL_JOINTS[1], vel_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints velocities should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_VEL_JOINTS[2], vel_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints velocities should be 0.0 because goal was rejected";
  }

  if (traj_controller_->has_acceleration_command_interface())
  {
    EXPECT_NEAR(
      INITIAL_ACC_JOINTS[0], acc_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints accelerations should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_ACC_JOINTS[1], acc_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints accelerations should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_ACC_JOINTS[2], acc_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints accelerations should be 0.0 because goal was rejected";
  }

  if (traj_controller_->has_effort_command_interface())
  {
    EXPECT_NEAR(
      INITIAL_EFF_JOINTS[0], eff_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints efforts should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_EFF_JOINTS[1], eff_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints efforts should be 0.0 because goal was rejected";
    EXPECT_NEAR(
      INITIAL_EFF_JOINTS[2], eff_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
      << "All joints efforts should be 0.0 because goal was rejected";
  }

  executor.cancel();
}

/**
 * @brief invalid_message Test mismatched joint and reference vector sizes
 */
TEST_P(TrajectoryControllerTestParameterized, invalid_message)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", false);
  rclcpp::Parameter allow_integration_parameters("allow_integration_in_goal_trajectories", false);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {partial_joints_parameters, allow_integration_parameters});

  trajectory_msgs::msg::JointTrajectory traj_msg, good_traj_msg;

  good_traj_msg.joint_names = joint_names_;
  good_traj_msg.header.stamp = rclcpp::Time(0);
  good_traj_msg.points.resize(1);
  good_traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  good_traj_msg.points[0].positions.resize(1);
  good_traj_msg.points[0].positions = {1.0, 2.0, 3.0};
  good_traj_msg.points[0].velocities.resize(1);
  good_traj_msg.points[0].velocities = {-1.0, -2.0, -3.0};
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(good_traj_msg));

  // Incompatible joint names
  traj_msg = good_traj_msg;
  traj_msg.joint_names = {"bad_name"};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // empty message
  traj_msg = good_traj_msg;
  traj_msg.points.clear();
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // No position data
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions.clear();
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few positions
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions = {1.0, 2.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too many positions
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions = {1.0, 2.0, 3.0, 4.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few velocities
  traj_msg = good_traj_msg;
  traj_msg.points[0].velocities = {1.0, 2.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few accelerations
  traj_msg = good_traj_msg;
  traj_msg.points[0].accelerations = {1.0, 2.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Effort is not supported in trajectory message
  traj_msg = good_traj_msg;
  traj_msg.points[0].effort = {1.0, 2.0, 3.0};
  bool has_effort_command_interface =
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "effort") !=
    command_interface_types_.end();
  if (has_effort_command_interface)
  {
    EXPECT_TRUE(traj_controller_->validate_trajectory_msg(traj_msg));
  }
  else
  {
    EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));
  }

  // Non-strictly increasing waypoint times
  traj_msg = good_traj_msg;
  traj_msg.points.push_back(traj_msg.points.front());
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // End time in the past
  traj_msg = good_traj_msg;
  traj_msg.header.stamp = rclcpp::Time(1);
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // End time in the future
  traj_msg = good_traj_msg;
  traj_msg.header.stamp = traj_controller_->get_node()->now();
  traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(10);
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(traj_msg));
}

/**
 * @brief Test invalid velocity at trajectory end with parameter set to false
 */
TEST_P(
  TrajectoryControllerTestParameterized,
  expect_invalid_when_message_with_nonzero_end_velocity_and_when_param_false)
{
  rclcpp::Parameter nonzero_vel_parameters("allow_nonzero_velocity_at_trajectory_end", false);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {nonzero_vel_parameters});

  trajectory_msgs::msg::JointTrajectory traj_msg;
  traj_msg.joint_names = joint_names_;
  traj_msg.header.stamp = rclcpp::Time(0);

  // empty message (no throw!)
  ASSERT_NO_THROW(traj_controller_->validate_trajectory_msg(traj_msg));
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Nonzero velocity at trajectory end!
  traj_msg.points.resize(1);
  traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  traj_msg.points[0].positions.resize(1);
  traj_msg.points[0].positions = {1.0, 2.0, 3.0};
  traj_msg.points[0].velocities.resize(1);
  traj_msg.points[0].velocities = {-1.0, -2.0, -3.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));
}

TEST_P(TrajectoryControllerTestParameterized, reject_oversized_last_point_velocities)
{
  rclcpp::Parameter nonzero_vel_parameters("allow_nonzero_velocity_at_trajectory_end", false);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {nonzero_vel_parameters});

  trajectory_msgs::msg::JointTrajectory traj_msg;
  traj_msg.joint_names = joint_names_;
  traj_msg.header.stamp = rclcpp::Time(0);
  traj_msg.points.resize(1);
  traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  traj_msg.points[0].positions = {1.0, 1.0, 1.0};
  traj_msg.points[0].velocities = {0.0, 0.0, 0.0, 1.0};

  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  traj_msg.points[0].velocities = {0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));
}

/**
 * @brief missing_positions_message_accepted Test mismatched joint and reference vector sizes
 *
 * @note With allow_integration_in_goal_trajectories parameter trajectory missing position or
 * velocities are accepted
 */
TEST_P(TrajectoryControllerTestParameterized, missing_positions_message_accepted)
{
  rclcpp::Parameter allow_integration_parameters("allow_integration_in_goal_trajectories", true);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {allow_integration_parameters});

  trajectory_msgs::msg::JointTrajectory traj_msg, good_traj_msg;

  good_traj_msg.joint_names = joint_names_;
  good_traj_msg.header.stamp = rclcpp::Time(0);
  good_traj_msg.points.resize(1);
  good_traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  good_traj_msg.points[0].positions.resize(1);
  good_traj_msg.points[0].positions = {1.0, 2.0, 3.0};
  good_traj_msg.points[0].velocities.resize(1);
  good_traj_msg.points[0].velocities = {-1.0, -2.0, -3.0};
  good_traj_msg.points[0].accelerations.resize(1);
  good_traj_msg.points[0].accelerations = {1.0, 2.0, 3.0};
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(good_traj_msg));

  // No position data
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions.clear();
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(traj_msg));

  // No position and velocity data
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions.clear();
  traj_msg.points[0].velocities.clear();
  EXPECT_TRUE(traj_controller_->validate_trajectory_msg(traj_msg));

  // All empty
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions.clear();
  traj_msg.points[0].velocities.clear();
  traj_msg.points[0].accelerations.clear();
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few positions
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions = {1.0, 2.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too many positions
  traj_msg = good_traj_msg;
  traj_msg.points[0].positions = {1.0, 2.0, 3.0, 4.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few velocities
  traj_msg = good_traj_msg;
  traj_msg.points[0].velocities = {1.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));

  // Incompatible data sizes, too few accelerations
  traj_msg = good_traj_msg;
  traj_msg.points[0].accelerations = {2.0};
  EXPECT_FALSE(traj_controller_->validate_trajectory_msg(traj_msg));
}

/**
 * @brief test_trajectory_replace Test replacing an existing trajectory
 */
TEST_P(TrajectoryControllerTestParameterized, test_trajectory_replace)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", true);
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters});

  std::vector<std::vector<double>> points_old{{{2., 3., 4.}}};
  std::vector<std::vector<double>> points_old_velocities{{{0.2, 0.3, 0.4}}};
  std::vector<std::vector<double>> points_partial_new{{1.5}};
  std::vector<std::vector<double>> points_partial_new_velocities{{0.15}};

  const auto delay = std::chrono::milliseconds(500);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(delay)};
  publish(time_from_start, points_old, rclcpp::Time(), {}, points_old_velocities);
  trajectory_msgs::msg::JointTrajectoryPoint expected_actual, expected_desired;
  expected_actual.positions = {points_old[0].begin(), points_old[0].end()};
  expected_desired.positions = {points_old[0].begin(), points_old[0].end()};
  expected_actual.velocities = {points_old_velocities[0].begin(), points_old_velocities[0].end()};
  expected_desired.velocities = {points_old_velocities[0].begin(), points_old_velocities[0].end()};
  //  Check that we reached end of points_old trajectory
  auto end_time =
    waitAndCompareState(expected_actual, expected_desired, executor, rclcpp::Duration(delay), 0.1);

  RCLCPP_INFO(traj_controller_->get_node()->get_logger(), "Sending new trajectory");
  points_partial_new_velocities[0][0] =
    std::copysign(0.15, points_partial_new[0][0] - joint_state_pos_[0]);
  publish(time_from_start, points_partial_new, rclcpp::Time(), {}, points_partial_new_velocities);

  // Replaced trajectory is a mix of previous and current goal
  expected_desired.positions[0] = points_partial_new[0][0];
  expected_desired.positions[1] = points_old[0][1];
  expected_desired.positions[2] = points_old[0][2];
  expected_desired.velocities[0] = points_partial_new_velocities[0][0];
  expected_desired.velocities[1] = 0.0;
  expected_desired.velocities[2] = 0.0;
  expected_actual = expected_desired;
  waitAndCompareState(
    expected_actual, expected_desired, executor, rclcpp::Duration(delay), 0.1, end_time);
}

/**
 * @brief test_ignore_old_trajectory Sending an old trajectory replacing an existing trajectory
 */
TEST_P(TrajectoryControllerTestParameterized, test_ignore_old_trajectory)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {});

  // TODO(anyone): add expectations for velocities and accelerations
  std::vector<std::vector<double>> points_old{{{2., 3., 4.}, {4., 5., 6.}}};
  std::vector<std::vector<double>> points_new{{{-1., -2., -3.}}};

  RCLCPP_INFO(traj_controller_->get_node()->get_logger(), "Sending new trajectory in the future");
  const auto delay = std::chrono::milliseconds(500);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(delay)};
  publish(time_from_start, points_old, rclcpp::Time());
  trajectory_msgs::msg::JointTrajectoryPoint expected_actual, expected_desired;
  expected_actual.positions = {points_old[0].begin(), points_old[0].end()};
  expected_desired = expected_actual;
  traj_controller_->wait_for_trajectory(executor);
  auto end_time = updateControllerAsync(
    rclcpp::Duration(delay), rclcpp::Time(0, 0, RCL_STEADY_TIME),
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate()));

  //  Check that we reached end of points_old[0] trajectory
  if (traj_controller_->has_position_command_interface())
  {
    auto state_feedback = traj_controller_->get_state_feedback();
    for (size_t i = 0; i < expected_actual.positions.size(); ++i)
    {
      EXPECT_NEAR(expected_actual.positions[i], state_feedback.positions[i], 0.01);
    }
  }

  RCLCPP_INFO(traj_controller_->get_node()->get_logger(), "Sending new trajectory in the past");
  //  New trajectory will end before current time
  rclcpp::Time new_traj_start =
    rclcpp::Clock(RCL_STEADY_TIME).now() - delay - std::chrono::milliseconds(100);
  expected_actual.positions = {points_old[1].begin(), points_old[1].end()};
  expected_desired = expected_actual;  // robot should be standing still by now
  publish(time_from_start, points_new, new_traj_start);
  waitAndCompareState(
    expected_actual, expected_desired, executor, rclcpp::Duration(delay), 0.1, end_time);
}

TEST_P(TrajectoryControllerTestParameterized, test_ignore_partial_old_trajectory)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {});

  std::vector<std::vector<double>> points_old{{{2., 3., 4.}, {4., 5., 6.}}};
  std::vector<std::vector<double>> points_new{{{-1., -2., -3.}, {-2., -4., -6.}}};
  trajectory_msgs::msg::JointTrajectoryPoint expected_actual, expected_desired;
  const auto delay = std::chrono::milliseconds(500);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(delay)};

  // send points_old and wait to reach first point
  publish(time_from_start, points_old, rclcpp::Time());
  expected_actual.positions = {points_old[0].begin(), points_old[0].end()};
  traj_controller_->wait_for_trajectory(executor);
  auto end_time = updateControllerAsync(
    rclcpp::Duration(delay), rclcpp::Time(0, 0, RCL_STEADY_TIME),
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate()));

  if (traj_controller_->has_position_command_interface())
  {
    //  Check that we reached end of points_old[0] trajectory
    auto state_feedback = traj_controller_->get_state_feedback();
    for (size_t i = 0; i < expected_actual.positions.size(); ++i)
    {
      EXPECT_NEAR(expected_actual.positions[i], state_feedback.positions[i], 0.01);
    }
  }

  // send points_new before the old trajectory is finished
  RCLCPP_INFO(
    traj_controller_->get_node()->get_logger(), "Sending new trajectory partially in the past");
  //  New trajectory first point is in the past, second is in the future
  rclcpp::Time new_traj_start = end_time - delay - std::chrono::milliseconds(100);
  publish(time_from_start, points_new, new_traj_start);
  // it should not have accepted the new goal but finish the old one
  expected_actual.positions = {points_old[1].begin(), points_old[1].end()};
  expected_desired.positions = {points_old[1].begin(), points_old[1].end()};
  waitAndCompareState(
    expected_actual, expected_desired, executor, rclcpp::Duration(delay), 0.1, end_time);
}

TEST_P(TrajectoryControllerTestParameterized, test_execute_partial_traj_in_future)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", true);
  rclcpp::Parameter blending_parameters("allow_trajectory_replacement", true);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters, blending_parameters});

  // *INDENT-OFF*
  std::vector<std::vector<double>> full_traj{{{2., 3., 4.}, {4., 6., 8.}}};
  std::vector<std::vector<double>> full_traj_velocities{{{0.2, 0.3, 0.4}, {0.4, 0.6, 0.8}}};
  std::vector<std::vector<double>> partial_traj{{{-1., -2.}, {-2., -4}}};
  std::vector<std::vector<double>> partial_traj_velocities{{{-0.1, -0.2}, {-0.2, -0.4}}};
  // *INDENT-ON*
  const auto delay = std::chrono::milliseconds(500);
  builtin_interfaces::msg::Duration points_delay{rclcpp::Duration(delay)};

  // Use node clock so future-stamped publish and controller update() share the same time base.
  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  publish(points_delay, full_traj, rclcpp::Time(), {}, full_traj_velocities);

  trajectory_msgs::msg::JointTrajectoryPoint expected_actual, expected_desired;
  expected_actual.positions = {full_traj[0].begin(), full_traj[0].end()};
  expected_desired = expected_actual;
  auto end_time = waitAndCompareState(
    expected_actual, expected_desired, executor, rclcpp::Duration(delay), 0.1, start_time);

  RCLCPP_INFO(traj_controller_->get_node()->get_logger(), "Sending new trajectory in the future");
  publish(
    points_delay, partial_traj, end_time + rclcpp::Duration(delay * 2), {},
    partial_traj_velocities);

  // joints 0 and 1 follow partial_traj; joint 2 holds at full_traj's last position
  expected_actual.positions = {partial_traj.back()[0], partial_traj.back()[1], full_traj.back()[2]};
  expected_desired = expected_actual;

  waitAndCompareState(
    expected_actual, expected_desired, executor, rclcpp::Duration(delay * (2 + 2)), 0.1, end_time);
}

TEST_F(TrajectoryControllerTest, blend_no_position_jump_under_speed_scaling)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("allow_trajectory_replacement", true),
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", 0.5)};
  SetUpAndActivateTrajectoryController(executor, params);

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  std::vector<std::vector<double>> old_traj{{{11.1, 12.1, 13.1}, {21.1, 22.1, 23.1}}};
  publish(rclcpp::Duration::from_seconds(1.0), old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  // after 1 s wall-clock at 0.5x the cursor is only ~0.5 s in
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(1.0), start_time);
  const auto ref_before = traj_controller_->get_state_reference();

  std::vector<std::vector<double>> new_traj{{{0., 0., 0.}, {-5., -5., -5.}}};
  publish(rclcpp::Duration::from_seconds(1.0), new_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.03), t);
  const auto ref_after = traj_controller_->get_state_reference();

  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "installed via the legacy path, so this test does not cover blending";

  for (size_t i = 0; i < ref_before.positions.size(); ++i)
  {
    EXPECT_NEAR(ref_before.positions[i], ref_after.positions[i], 0.3)
      << "reference jumped forward on blend install under speed scaling, joint " << i;
  }
}

TEST_P(TrajectoryControllerTestParameterized, blend_omitted_joint_outlasts_shorter_new_trajectory)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", true);
  rclcpp::Parameter blending_parameters("allow_trajectory_replacement", true);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters, blending_parameters});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // joint3 ramps to +23 over 1.5 s; new partial trajectory (joints 0,1 only) ends at 0.6 s
  std::vector<std::vector<double>> old_traj{{{1.1, 2.1, 13.1}, {1.1, 2.1, 23.1}}};
  publish(rclcpp::Duration::from_seconds(1.5), old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.3), start_time);

  std::vector<std::vector<double>> new_traj{{{-3.9, -2.9}, {-8.9, -7.9}}};
  publish(rclcpp::Duration::from_seconds(0.3), new_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);

  // sample omitted joint at two points after the new trajectory ends — must still be moving
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.8), t);
  const double omitted_first = traj_controller_->get_state_reference().positions[2];
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.6), t);
  const double omitted_second = traj_controller_->get_state_reference().positions[2];

  EXPECT_GT(omitted_second, omitted_first + 0.5)
    << "omitted joint froze at the new trajectory's end instead of continuing the old trajectory";
}

TEST_P(TrajectoryControllerTestParameterized, blend_commanded_joint_follows_old_path)
{
  rclcpp::Parameter blending_parameters("allow_trajectory_replacement", true);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {blending_parameters});

  const auto delay = std::chrono::milliseconds(500);
  builtin_interfaces::msg::Duration points_delay{rclcpp::Duration(delay)};
  // node clock domain so the future-stamped trajectory validates and is reached by update()
  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // old: joint1 peaks at 10 at 0.5 s, then returns to 0 — peak is before the handoff
  std::vector<std::vector<double>> old_traj{{{10., 2.1, 3.1}, {0., 2.1, 3.1}}};
  publish(points_delay, old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.05), start_time);

  std::vector<std::vector<double>> new_traj{{{-5., -5., -5.}, {-5., -5., -5.}}};
  publish(points_delay, new_traj, start_time + rclcpp::Duration(delay * 3));
  traj_controller_->wait_for_trajectory(executor);

  double max_joint1 = -1e9;
  for (int k = 0; k < 14; ++k)
  {
    t = updateControllerAsync(rclcpp::Duration::from_seconds(0.1), t);
    max_joint1 = std::max(max_joint1, traj_controller_->get_state_reference().positions[0]);
  }
  EXPECT_GT(max_joint1, 8.0)
    << "commanded joint shortcut toward the new trajectory instead of following the old path";
}

TEST_P(TrajectoryControllerTestParameterized, blend_omitted_joint_during_new_traj_follows_old)
{
  rclcpp::Parameter partial_joints_parameters("allow_partial_joints_goal", true);
  rclcpp::Parameter blending_parameters("allow_trajectory_replacement", true);
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, {partial_joints_parameters, blending_parameters});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // joint2 ramps 3.1→13.1 over 0-1.5 s then 13.1→23.1 over 1.5-3.0 s
  // Two waypoints required so has_nontrivial_msg() is true and blend fires
  std::vector<std::vector<double>> old_traj{{{1.1, 2.1, 13.1}, {1.1, 2.1, 23.1}}};
  publish(rclcpp::Duration::from_seconds(1.5), old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.3), start_time);

  // partial traj (joints 0,1) fires at 0.7 s, runs to 1.2 s — omitted joint2 must keep moving
  std::vector<std::vector<double>> new_traj{{{-3.0, -3.0}}};
  publish(
    rclcpp::Duration::from_seconds(0.5), new_traj,
    start_time + rclcpp::Duration::from_seconds(0.7));
  traj_controller_->wait_for_trajectory(executor);

  // sample at 0.2 s and 0.4 s inside the new-trajectory window
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.6), t);
  const double omitted_first = traj_controller_->get_state_reference().positions[2];
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.2), t);
  const double omitted_second = traj_controller_->get_state_reference().positions[2];

  EXPECT_GT(omitted_second, omitted_first + 0.5)
    << "omitted joint froze during the new trajectory's execution window";
}

TEST_F(TrajectoryControllerTest, blend_no_active_trajectory_falls_back_to_legacy)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {rclcpp::Parameter("allow_trajectory_replacement", true)});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // future-stamped traj arrives while controller is in hold (no active trajectory).
  // has_nontrivial_msg() is false for the hold traj so blend must not trigger.
  std::vector<std::vector<double>> traj{{{4.0, 5.0, 6.0}}};
  publish(
    rclcpp::Duration::from_seconds(0.3), traj, start_time + rclcpp::Duration::from_seconds(0.5));
  traj_controller_->wait_for_trajectory(executor);

  // advance past stamp + duration (0.5 + 0.3 = 0.8 s)
  updateControllerAsync(rclcpp::Duration::from_seconds(1.2), start_time);

  if (traj_controller_->has_position_command_interface())
  {
    auto state = traj_controller_->get_state_reference();
    EXPECT_NEAR(4.0, state.positions[0], 0.1);
    EXPECT_NEAR(5.0, state.positions[1], 0.1);
    EXPECT_NEAR(6.0, state.positions[2], 0.1);
  }
}

TEST_F(TrajectoryControllerTest, blend_successive_blends)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {rclcpp::Parameter("allow_trajectory_replacement", true)});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  std::vector<std::vector<double>> traj_a{{{5.0, 5.0, 5.0}, {5.0, 5.0, 5.0}}};
  publish(rclcpp::Duration::from_seconds(2.0), traj_a, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.2), start_time);

  // first blend: B is future-stamped, fires at 0.6 s
  std::vector<std::vector<double>> traj_b{{{-3.0, -3.0, -3.0}}};
  publish(
    rclcpp::Duration::from_seconds(0.5), traj_b, start_time + rclcpp::Duration::from_seconds(0.6));
  traj_controller_->wait_for_trajectory(executor);
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.05), t);
  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "B was installed via the legacy path, so the first blend is not covered";
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.45), t);

  // second blend: C arrives stamp=0 while B-blend is active
  std::vector<std::vector<double>> traj_c{{{7.0, 7.0, 7.0}}};
  publish(rclcpp::Duration::from_seconds(0.5), traj_c, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  t = updateControllerAsync(rclcpp::Duration::from_seconds(0.05), t);
  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "C was installed via the legacy path, so the second blend is not covered";
  updateControllerAsync(rclcpp::Duration::from_seconds(0.75), t);

  if (traj_controller_->has_position_command_interface())
  {
    auto state = traj_controller_->get_state_reference();
    EXPECT_NEAR(7.0, state.positions[0], 0.2);
    EXPECT_NEAR(7.0, state.positions[1], 0.2);
    EXPECT_NEAR(7.0, state.positions[2], 0.2);
  }
}

// A goal that starts now and commands every joint is blended like any other: the bridge anchors it
// at the current reference so the handoff stays velocity-continuous instead of stepping.
TEST_F(TrajectoryControllerTest, blend_immediate_full_goal)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {rclcpp::Parameter("allow_trajectory_replacement", true)});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  std::vector<std::vector<double>> old_traj{{{5.0, 5.0, 5.0}, {50.0, 50.0, 50.0}}};
  publish(rclcpp::Duration::from_seconds(1.0), old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.3), start_time);
  const auto ref_before = traj_controller_->get_state_reference();

  std::vector<std::vector<double>> new_traj{{{-5.0, -5.0, -5.0}, {-9.0, -9.0, -9.0}}};
  publish(rclcpp::Duration::from_seconds(1.0), new_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  updateControllerAsync(rclcpp::Duration::from_seconds(0.03), t);
  const auto ref_after = traj_controller_->get_state_reference();

  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "an immediate goal for all joints took the legacy path instead of blending";

  for (size_t i = 0; i < ref_before.positions.size(); ++i)
  {
    EXPECT_NEAR(ref_before.positions[i], ref_after.positions[i], 0.3)
      << "reference stepped on install instead of bridging from the current state, joint " << i;
  }
}

// Needs all three to be visible: a partial goal, a new trajectory outlasting the old one, and a
// handoff between old waypoints so the state there differs from the old trajectory's last point.
TEST_F(TrajectoryControllerTest, blend_partial_goal_outlasting_old_trajectory)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {rclcpp::Parameter("allow_trajectory_replacement", true),
               rclcpp::Parameter("allow_partial_joints_goal", true)});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // waypoints at 1.0 s and 2.0 s
  std::vector<std::vector<double>> old_traj{{{5.0, 5.0, 5.0}, {50.0, 50.0, 50.0}}};
  publish(rclcpp::Duration::from_seconds(1.0), old_traj, rclcpp::Time());
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.3), start_time);

  // joint3 omitted; hands off at 1.5 s and runs to 4.5 s, past the old trajectory's end
  std::vector<std::vector<double>> new_traj{{{-5.0, -5.0}}};
  publish(
    rclcpp::Duration::from_seconds(3.0), new_traj,
    start_time + rclcpp::Duration::from_seconds(1.5));
  traj_controller_->wait_for_trajectory(executor);

  double peak = -std::numeric_limits<double>::max();
  for (int i = 0; i < 13; ++i)
  {
    t = updateControllerAsync(rclcpp::Duration::from_seconds(0.1), t);
    peak = std::max(peak, traj_controller_->get_state_reference().positions[0]);
  }

  // the old trajectory is half way from 5.0 to 50.0 at the handoff
  EXPECT_NEAR(27.5, peak, 2.0)
    << "blend anchored on the wrong point of the active trajectory (final waypoint is 50.0)";
}

// The active trajectory is itself future-stamped, so its start time is still ahead of the play
// cursor. The bridge must be sampled where the reference will actually be at the handoff, not at
// the same offset measured on the old trajectory's own not-yet-started timeline.
TEST_F(TrajectoryControllerTest, blend_onto_not_yet_started_trajectory_holds_the_reference)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {rclcpp::Parameter("allow_trajectory_replacement", true)});

  const rclcpp::Time start_time = traj_controller_->get_node()->now();

  // A starts in 5 s with waypoints at 6 s and 7 s, so it spends the whole test in its lead-in ramp
  // from INITIAL_POS_JOINTS towards 10.0
  std::vector<std::vector<double>> traj_a{{{10.0, 10.0, 10.0}, {20.0, 20.0, 20.0}}};
  publish(
    rclcpp::Duration::from_seconds(1.0), traj_a, start_time + rclcpp::Duration::from_seconds(5.0));
  traj_controller_->wait_for_trajectory(executor);
  auto t = updateControllerAsync(rclcpp::Duration::from_seconds(0.5), start_time);
  const double ref_at_arrival = traj_controller_->get_state_reference().positions[0];

  // B arrives at 0.5 s, hands off at 1.0 s and reaches -5.0 at 1.5 s
  std::vector<std::vector<double>> traj_b{{{-5.0, -5.0, -5.0}}};
  publish(
    rclcpp::Duration::from_seconds(0.5), traj_b, start_time + rclcpp::Duration::from_seconds(1.0));
  traj_controller_->wait_for_trajectory(executor);

  double peak = -std::numeric_limits<double>::max();
  for (int i = 0; i < 22; ++i)
  {
    t = updateControllerAsync(rclcpp::Duration::from_seconds(0.05), t);
    peak = std::max(peak, traj_controller_->get_state_reference().positions[0]);
  }

  // A's lead-in ramp is at ~2.6 at the 1.0 s handoff. Sampling A 0.5 s past its own start instead
  // lands at ~9.3, which the merged trajectory then has to reach within that same 0.5 s.
  EXPECT_LT(peak, 4.0) << "blend bridged onto the old trajectory's un-started timeline, driving the"
                          " reference far past it (reference was "
                       << ref_at_arrival << " when the new trajectory arrived)";
}

TEST_P(TrajectoryControllerTestParameterized, test_jump_when_state_tracking_error_updated)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  // default is false so it will not be actually set parameter
  rclcpp::Parameter interp_desired_state_parameter("interpolate_from_desired_state", false);
  SetUpAndActivateTrajectoryController(executor, {interp_desired_state_parameter}, true);

  if (traj_controller_->has_position_command_interface() == false)
  {
    // only makes sense with position command interface
    return;
  }
  auto controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());

  // goal setup
  std::vector<double> first_goal = {3.3, 4.4, 5.5};
  std::vector<std::vector<double>> first_goal_velocities = {{0.33, 0.44, 0.55}};
  std::vector<double> second_goal = {6.6, 8.8, 11.0};
  std::vector<std::vector<double>> second_goal_velocities = {{0.66, 0.88, 1.1}};
  double state_from_command_offset = 0.3;

  // send msg
  builtin_interfaces::msg::Duration time_from_start;
  time_from_start.sec = 1;
  time_from_start.nanosec = 0;
  double trajectory_frac =
    controller_period.seconds() / (time_from_start.sec + time_from_start.nanosec * 1e-9);
  std::vector<std::vector<double>> points{{first_goal}};
  publish(
    time_from_start, points, rclcpp::Time(0.0, 0.0, RCL_STEADY_TIME), {}, first_goal_velocities);
  traj_controller_->wait_for_trajectory(executor);
  auto end_time = updateControllerAsync(rclcpp::Duration::from_seconds(1.1));

  // JTC is NOT executing trajectory with interpolate_from_desired_state, therefore:
  // - internal state does not have to be updated (in this test-case it shouldn't)
  // - internal command is updated
  EXPECT_NEAR(INITIAL_POS_JOINT1, joint_state_pos_[0], COMMON_THRESHOLD);
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  // State interface should have offset from the command before starting a new trajectory
  joint_state_pos_[0] = first_goal[0] - state_from_command_offset;
  std::ignore = pos_state_interfaces_[0]->set_value(joint_state_pos_[0]);

  // Move joint further in the same direction as before (to the second goal)
  points = {{second_goal}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME), {}, second_goal_velocities);
  traj_controller_->wait_for_trajectory(executor);

  // One the first update(s) there should be a "jump" in opposite direction from command
  // (towards the state value)
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
  end_time = updateControllerAsync(controller_period, end_time);
  // Expect backward commands at first, consider advancement of the trajectory
  // exact value is not directly predictable, because of the spline interpolation -> increase
  // tolerance
  EXPECT_NEAR(
    joint_state_pos_[0] + (second_goal[0] - joint_state_pos_[0]) * trajectory_frac,
    pos_cmd_interfaces_[0]->get_optional().value(), 0.1);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);

  // Finally the second goal will be commanded/reached
  end_time = updateControllerAsync(rclcpp::Duration::from_seconds(1.1), end_time);
  EXPECT_NEAR(second_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  // State interface should have offset from the command before starting a new trajectory
  joint_state_pos_[0] = second_goal[0] - state_from_command_offset;
  std::ignore = pos_state_interfaces_[0]->set_value(joint_state_pos_[0]);

  // Move joint back to the first goal
  points = {{first_goal}};
  publish(time_from_start, points, rclcpp::Time(0.0, 0.0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  // One the first update(s) there should be a "jump" in the goal direction from command
  // (towards the state value)
  EXPECT_NEAR(second_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
  end_time = updateControllerAsync(controller_period);
  // Expect backward commands at first, consider advancement of the trajectory
  // exact value is not directly predictable, because of the spline interpolation -> increase
  // tolerance
  EXPECT_NEAR(
    joint_state_pos_[0] + (first_goal[0] - joint_state_pos_[0]) * trajectory_frac,
    pos_cmd_interfaces_[0]->get_optional().value(), 0.1);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), joint_state_pos_[0]);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);

  // Finally the first goal will be commanded/reached
  updateControllerAsync(rclcpp::Duration::from_seconds(1.1), end_time);
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, test_no_jump_when_state_tracking_error_not_updated)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  // set interpolate_from_desired_state to true, this should change behavior from above
  rclcpp::Parameter interp_desired_state_parameter("interpolate_from_desired_state", true);
  rclcpp::Parameter update_rate_param("update_rate", 100);
  SetUpAndActivateTrajectoryController(
    executor, {interp_desired_state_parameter, update_rate_param}, true);

  if (traj_controller_->has_position_command_interface() == false)
  {
    // only makes sense with position command interface
    return;
  }
  auto controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());

  // goal setup
  std::vector<double> first_goal = {3.3, 4.4, 5.5};
  std::vector<double> second_goal = {6.6, 8.8, 11.0};
  double state_from_command_offset = 0.3;

  // send msg
  builtin_interfaces::msg::Duration time_from_start;
  time_from_start.sec = 1;
  time_from_start.nanosec = 0;
  double trajectory_frac =
    controller_period.seconds() / (time_from_start.sec + time_from_start.nanosec * 1e-9);
  std::vector<std::vector<double>> points{{first_goal}};
  publish(time_from_start, points, rclcpp::Time(0.0, 0.0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);
  auto end_time = updateControllerAsync(rclcpp::Duration::from_seconds(1.1));

  // JTC is executing trajectory with interpolate_from_desired_state therefore:
  // - internal state does not have to be updated (in this test-case it shouldn't)
  // - internal command is updated
  EXPECT_NEAR(INITIAL_POS_JOINT1, joint_state_pos_[0], COMMON_THRESHOLD);
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  // State interface should have offset from the command before starting a new trajectory
  joint_state_pos_[0] = first_goal[0] - state_from_command_offset;
  std::ignore = pos_state_interfaces_[0]->set_value(joint_state_pos_[0]);

  // Move joint further in the same direction as before (to the second goal)
  points = {{second_goal}};
  publish(time_from_start, points, rclcpp::Time(0.0, 0.0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  // One the first update(s) there **should not** be a "jump" in opposite direction from
  // command (towards the state value)
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
  end_time = updateControllerAsync(controller_period, end_time);
  // There should not be backward commands
  // exact value is not directly predictable, because of the spline interpolation -> increase
  // tolerance
  EXPECT_NEAR(
    first_goal[0] + (second_goal[0] - first_goal[0]) * trajectory_frac,
    pos_cmd_interfaces_[0]->get_optional().value(), 0.1);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);

  // Finally the second goal will be commanded/reached
  end_time = updateControllerAsync(rclcpp::Duration::from_seconds(1.1), end_time);
  EXPECT_NEAR(second_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  // State interface should have offset from the command before starting a new trajectory
  joint_state_pos_[0] = second_goal[0] - state_from_command_offset;
  std::ignore = pos_state_interfaces_[0]->set_value(joint_state_pos_[0]);

  // Move joint back to the first goal
  points = {{first_goal}};
  publish(time_from_start, points, rclcpp::Time(0.0, 0.0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  // One the first update(s) there **should not** be a "jump" in the goal direction from
  // command (towards the state value)
  EXPECT_NEAR(second_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
  end_time = updateControllerAsync(controller_period, end_time);
  // There should not be a jump toward commands
  // exact value is not directly predictable, because of the spline interpolation -> increase
  // tolerance
  EXPECT_NEAR(
    second_goal[0] + (first_goal[0] - second_goal[0]) * trajectory_frac,
    pos_cmd_interfaces_[0]->get_optional().value(), 0.1);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);
  end_time = updateControllerAsync(controller_period, end_time);
  EXPECT_GT(pos_cmd_interfaces_[0]->get_optional().value(), first_goal[0]);
  EXPECT_LT(pos_cmd_interfaces_[0]->get_optional().value(), second_goal[0]);

  // Finally the first goal will be commanded/reached
  updateControllerAsync(rclcpp::Duration::from_seconds(1.1), end_time);
  EXPECT_NEAR(first_goal[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);

  executor.cancel();
}

// Testing that values are read from state interfaces when hardware is started for the first
// time and hardware state has offset --> this is indicated by NaN values in command interfaces
TEST_P(TrajectoryControllerTestParameterized, test_hw_states_has_offset_first_controller_start)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Parameter interp_desired_state_parameter("interpolate_from_desired_state", true);

  // set command values to NaN
  std::vector<double> initial_pos_cmd(3, std::numeric_limits<double>::quiet_NaN());
  std::vector<double> initial_vel_cmd(3, std::numeric_limits<double>::quiet_NaN());
  std::vector<double> initial_acc_cmd(3, std::numeric_limits<double>::quiet_NaN());

  SetUpAndActivateTrajectoryController(
    executor, {interp_desired_state_parameter}, true, 0., 1., initial_pos_cmd, initial_vel_cmd,
    initial_acc_cmd);

  // no call of update method, so the values should be read from state interfaces
  // (command interface are NaN)

  auto current_state_when_offset = traj_controller_->get_current_state_when_offset();

  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_EQ(current_state_when_offset.positions[i], joint_state_pos_[i]);

    // check velocity
    if (traj_controller_->has_velocity_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.velocities[i], joint_state_vel_[i]);
    }

    // check acceleration
    if (traj_controller_->has_acceleration_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.accelerations[i], joint_state_acc_[i]);
    }
  }

  executor.cancel();
}

// Testing that values are read from command interfaces when hardware is started after some values
// are set on the hardware commands
TEST_P(TrajectoryControllerTestParameterized, test_hw_states_has_offset_later_controller_start)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Parameter interp_desired_state_parameter("interpolate_from_desired_state", true);

  // set command values to arbitrary values
  std::vector<double> initial_pos_cmd, initial_vel_cmd, initial_acc_cmd;
  for (size_t i = 0; i < 3; ++i)
  {
    initial_pos_cmd.push_back(3.1 + static_cast<double>(i));
    initial_vel_cmd.push_back(0.25 + static_cast<double>(i));
    initial_acc_cmd.push_back(0.02 + static_cast<double>(i) / 10.0);
  }
  SetUpAndActivateTrajectoryController(
    executor, {interp_desired_state_parameter}, true, 0., 1., initial_pos_cmd, initial_vel_cmd,
    initial_acc_cmd);

  // no call of update method, so the values should be read from command interfaces
  auto current_state_when_offset = traj_controller_->get_current_state_when_offset();

  for (size_t i = 0; i < 3; ++i)
  {
    if (traj_controller_->has_position_command_interface())
    {
      EXPECT_EQ(current_state_when_offset.positions[i], initial_pos_cmd[i]);
    }
    else
    {
      // should have set it to the state interface instead
      EXPECT_EQ(current_state_when_offset.positions[i], joint_state_pos_[i]);
    }

    if (traj_controller_->has_velocity_command_interface())
    {
      EXPECT_EQ(current_state_when_offset.velocities[i], initial_vel_cmd[i]);
    }
    else if (traj_controller_->has_velocity_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.velocities[i], joint_state_vel_[i]);
    }

    if (traj_controller_->has_acceleration_command_interface())
    {
      EXPECT_EQ(current_state_when_offset.accelerations[i], initial_acc_cmd[i]);
    }
    else if (traj_controller_->has_acceleration_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.accelerations[i], joint_state_acc_[i]);
    }
  }

  executor.cancel();
}

// Testing the behavior when set_last_command_interface_value_as_state_on_activation is false.
// On activation, both command and state should be equal to the current state values
TEST_P(TrajectoryControllerTestParameterized, test_set_last_command_interface_on_activation_false)
{
  rclcpp::Parameter const set_last_command_on_activation(
    "set_last_command_interface_value_as_state_on_activation", false);

  // set command values to arbitrary values
  std::vector<double> initial_pos_cmd, initial_vel_cmd, initial_acc_cmd;
  for (size_t i = 0; i < 3; ++i)
  {
    initial_pos_cmd.push_back(3.1 + static_cast<double>(i));
    initial_vel_cmd.push_back(0.25 + static_cast<double>(i));
    initial_acc_cmd.push_back(0.02 + static_cast<double>(i) / 10.0);
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(
    executor, {set_last_command_on_activation}, true, 0., 1., initial_pos_cmd, initial_vel_cmd,
    initial_acc_cmd);

  // no call of update method, so the values should be read from command interfaces
  auto current_state_when_offset = traj_controller_->get_current_state_when_offset();

  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_EQ(current_state_when_offset.positions[i], INITIAL_POS_JOINTS[i]);

    if (traj_controller_->has_velocity_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.velocities[i], INITIAL_VEL_JOINTS[i]);
    }

    if (traj_controller_->has_acceleration_state_interface())
    {
      EXPECT_EQ(current_state_when_offset.accelerations[i], INITIAL_ACC_JOINTS[i]);
    }
  }

  executor.cancel();
}

TEST_P(TrajectoryControllerTestParameterized, test_state_tolerances_fail)
{
  // set joint tolerance parameters
  const double state_tol = 0.0001;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint2.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint3.trajectory", state_tol)};

  rclcpp::executors::MultiThreadedExecutor executor;
  double kp = 1.0;  // activate feedback control for testing velocity/effort PID
  SetUpAndActivateTrajectoryController(executor, params, true, kp);

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(100);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 5.5}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  // *INDENT-ON*
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME), {}, points_velocities);
  traj_controller_->wait_for_trajectory(executor);
  updateControllerAsync(rclcpp::Duration(FIRST_POINT_TIME));

  // it should have aborted and be holding now
  expectCommandPoint(joint_state_pos_);
}

TEST_P(TrajectoryControllerTestParameterized, test_goal_tolerances_fail)
{
  // set joint tolerance parameters
  const double goal_tol = 0.1;
  // set very small goal_time so that goal_time is violated
  const double goal_time = 0.000001;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.goal", goal_tol),
    rclcpp::Parameter("constraints.joint2.goal", goal_tol),
    rclcpp::Parameter("constraints.joint3.goal", goal_tol),
    rclcpp::Parameter("constraints.goal_time", goal_time)};

  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpAndActivateTrajectoryController(executor, params, true, 1.0);

  // send msg
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(100);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // *INDENT-OFF*
  std::vector<std::vector<double>> points{
    {{3.3, 4.4, 5.5}}, {{7.7, 8.8, 9.9}}, {{10.10, 11.11, 12.12}}};
  std::vector<std::vector<double>> points_velocities{
    {{0.01, 0.01, 0.01}}, {{0.05, 0.05, 0.05}}, {{0.06, 0.06, 0.06}}};
  std::vector<std::vector<double>> points_effort{
    {{0.0, 0.0, 0.0}}, {{1.0, 1.0, 1.0}}, {{2.0, 2.0, 2.0}}};
  std::vector<std::vector<double>> empty_effort;
  // *INDENT-ON*
  bool has_effort_command_interface =
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "effort") !=
    command_interface_types_.end();
  publish(
    time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME), {}, points_velocities,
    has_effort_command_interface ? points_effort : empty_effort);
  traj_controller_->wait_for_trajectory(executor);
  auto end_time = updateControllerAsync(rclcpp::Duration(4 * FIRST_POINT_TIME));

  // it should have aborted and be holding now
  expectCommandPoint(joint_state_pos_);

  // what happens if we wait longer but it harms the tolerance again?
  auto hold_position = joint_state_pos_;
  joint_state_pos_.at(0) = -3.3;
  updateControllerAsync(rclcpp::Duration(FIRST_POINT_TIME), end_time);
  // it should be still holding the old point
  expectCommandPoint(hold_position);
}

// position controllers
INSTANTIATE_TEST_SUITE_P(
  PositionTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(std::vector<std::string>({"position"}), std::vector<std::string>({"position"})),
    std::make_tuple(
      std::vector<std::string>({"position"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// position_velocity controllers
INSTANTIATE_TEST_SUITE_P(
  PositionVelocityTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}), std::vector<std::string>({"position"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}),
      std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// position_velocity_acceleration controllers
INSTANTIATE_TEST_SUITE_P(
  PositionVelocityAccelerationTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"position", "velocity", "acceleration"}),
      std::vector<std::string>({"position"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity", "acceleration"}),
      std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity", "acceleration"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// only velocity controller
INSTANTIATE_TEST_SUITE_P(
  OnlyVelocityTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"velocity"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"velocity"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// only effort controller
INSTANTIATE_TEST_SUITE_P(
  OnlyEffortTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"effort"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"effort"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// position effort controller
INSTANTIATE_TEST_SUITE_P(
  PositionEffortTrajectoryControllers, TrajectoryControllerTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"position", "effort"}),
      std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position", "effort"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

/**
 * @brief see if parameter validation is correct
 *
 * Note: generate_parameter_library validates parameters itself during on_init() method, but
 * combinations of parameters are checked from JTC during on_configure()
 */
TEST_F(TrajectoryControllerTest, incorrect_initialization_using_interface_parameters)
{
  // command interfaces: empty
  command_interface_types_ = {};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // command interfaces: bad_name
  command_interface_types_ = {"bad_name"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // command interfaces: effort has to be only or with position
  command_interface_types_ = {"effort", "velocity"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);
  command_interface_types_ = {"effort", "acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);
  command_interface_types_ = {"effort", "velocity", "acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // command interfaces: velocity - position not present
  command_interface_types_ = {"velocity", "acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // command interfaces: acceleration without position and velocity
  command_interface_types_ = {"acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // state interfaces: empty
  state_interface_types_ = {};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // state interfaces: cannot not be effort
  state_interface_types_ = {"effort"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // state interfaces: bad name
  state_interface_types_ = {"bad_name"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // state interfaces: velocity - position not present
  state_interface_types_ = {"velocity"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);
  state_interface_types_ = {"velocity", "acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // state interfaces: acceleration without position and velocity
  state_interface_types_ = {"acceleration"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // velocity-only command interface: position - velocity not present
  command_interface_types_ = {"velocity"};
  state_interface_types_ = {"position"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::OK);
  ASSERT_FALSE(configure_succeeds(traj_controller_));
  state_interface_types_ = {"velocity"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // effort-only command interface: position - velocity not present
  command_interface_types_ = {"effort"};
  state_interface_types_ = {"position"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::OK);
  ASSERT_FALSE(configure_succeeds(traj_controller_));
  state_interface_types_ = {"velocity"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);

  // effort-position command interface: position - velocity not present
  command_interface_types_ = {"effort", "position"};
  state_interface_types_ = {"position"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::OK);
  ASSERT_FALSE(configure_succeeds(traj_controller_));
  state_interface_types_ = {"velocity"};
  EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::ERROR);
}

TEST_F(TrajectoryControllerTest, setting_scaling_factor_works_correctly)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {};
  SetUpAndActivateTrajectoryController(executor, params);
  // Create a QoS profile that matches the controller's speed_scaling subscriber
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  auto speed_scaling_pub = node_->create_publisher<control_msgs::msg::SpeedScalingFactor>(
    controller_name_ + "/speed_scaling_input", qos);
  subscribeToState(executor);

  control_msgs::msg::SpeedScalingFactor msg;
  msg.factor = 0.765;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);

  updateController();

  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();
  EXPECT_EQ(state->speed_scaling_factor, 0.765);

  // 0.0 should work as an edge case
  msg.factor = 0.0;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);
  updateController();
  executor.spin_some();
  state = getState();
  EXPECT_EQ(state->speed_scaling_factor, 0.0);

  // Sending a negative value will be ignored
  msg.factor = 0.45;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);
  msg.factor = -0.12;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);
  updateController();
  executor.spin_some();
  state = getState();
  EXPECT_EQ(state->speed_scaling_factor, 0.45);
}

TEST_F(TrajectoryControllerTest, scaling_factor_from_param)
{
  double initial_factor = 0.123;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", initial_factor),
  };
  SetUpAndActivateTrajectoryController(executor, params);
  subscribeToState(executor);
  updateController();
  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();
  EXPECT_EQ(state->speed_scaling_factor, initial_factor);
}

TEST_F(
  TrajectoryControllerTest, wrong_scaling_state_interface_parameter_controller_fails_activation)
{
  double initial_factor = 0.123;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", initial_factor),
    rclcpp::Parameter("speed_scaling.state_interface", "idontexist"),
  };
  SetUpTrajectoryController(executor, params);

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  AssignInterfaces();
  try
  {
    activate_succeeds(traj_controller_);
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

TEST_F(
  TrajectoryControllerTest, wrong_scaling_command_interface_parameter_controller_fails_activation)
{
  double initial_factor = 0.123;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", initial_factor),
    rclcpp::Parameter("speed_scaling.command_interface", "idontexist"),
  };
  SetUpTrajectoryController(executor, params);

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  AssignInterfaces();
  try
  {
    activate_succeeds(traj_controller_);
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

TEST_F(TrajectoryControllerTest, scaling_state_interface_sets_value)
{
  double initial_factor = 0.123;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", initial_factor),
    rclcpp::Parameter("speed_scaling.state_interface", "speed_scaling/speed_scaling_factor"),
  };
  SetUpAndActivateTrajectoryController(executor, params);

  // Create a QoS profile that matches the controller's speed_scaling subscriber
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  auto speed_scaling_pub = node_->create_publisher<control_msgs::msg::SpeedScalingFactor>(
    controller_name_ + "/speed_scaling_input", qos);
  subscribeToState(executor);
  updateController();
  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();
  EXPECT_EQ(state->speed_scaling_factor, speed_scaling_factor_);

  control_msgs::msg::SpeedScalingFactor msg;
  msg.factor = 0.765;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);

  updateController();

  // Spin to receive latest state
  executor.spin_some();
  state = getState();
  // Since we have a speed scaling state interface active, the value set via topic will be
  // overwritten from the state interface.
  EXPECT_EQ(state->speed_scaling_factor, speed_scaling_factor_);
}

TEST_F(TrajectoryControllerTest, scaling_command_interface_sets_value)
{
  double initial_factor = 0.123;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", initial_factor),
    rclcpp::Parameter("speed_scaling.state_interface", "speed_scaling/speed_scaling_factor"),
    rclcpp::Parameter("speed_scaling.command_interface", "speed_scaling/target_speed_fraction_cmd"),
  };
  SetUpAndActivateTrajectoryController(executor, params);

  // Create a QoS profile that matches the controller's speed_scaling subscriber
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  auto speed_scaling_pub = node_->create_publisher<control_msgs::msg::SpeedScalingFactor>(
    controller_name_ + "/speed_scaling_input", qos);
  subscribeToState(executor);
  updateController();
  // Spin to receive latest state
  executor.spin_some();
  auto state = getState();
  // The initial value should be written to the hardware
  EXPECT_EQ(state->speed_scaling_factor, initial_factor);

  control_msgs::msg::SpeedScalingFactor msg;
  msg.factor = 0.765;
  speed_scaling_pub->publish(msg);
  traj_controller_->wait_for_trajectory(executor);

  // Value will be set during the first update and read in the second update
  updateController();
  updateController();

  // Spin to receive latest state
  executor.spin_some();
  state = getState();
  EXPECT_EQ(state->speed_scaling_factor, 0.765);
}

TEST_F(TrajectoryControllerTest, activate_with_scaling_interfaces)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.state_interface", "speed_scaling/speed_scaling_factor"),
    rclcpp::Parameter("speed_scaling.command_interface", "speed_scaling/target_speed_fraction_cmd"),
  };
  SetUpTrajectoryController(executor, params);

  ASSERT_TRUE(configure_succeeds(traj_controller_));

  auto cmd_if_conf = traj_controller_->command_interface_configuration();
  ASSERT_EQ(cmd_if_conf.names.size(), joint_names_.size() * command_interface_types_.size() + 1);
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_if_conf = traj_controller_->state_interface_configuration();
  ASSERT_EQ(state_if_conf.names.size(), joint_names_.size() * state_interface_types_.size() + 1);
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));

  executor.cancel();
}

// ===========================================================================
// Tests for decelerate_to_hold_position
// ===========================================================================

/**
 * @brief When no velocity state interface is configured, decelerate_to_hold_position
 * must fall back to set_hold_position, producing a trivial (single-point) trajectory.
 *
 * The function explicitly checks has_velocity_state_interface_ and calls
 * set_hold_position() when it is false.
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_fallback_no_velocity_state)
{
  // Remove velocity from state interfaces so has_velocity_state_interface_ == false
  state_interface_types_ = {"position"};

  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(executor, params);

  ASSERT_FALSE(traj_controller_->has_velocity_state_interface());

  // Publish a trajectory to exit the initial holding state (rt_is_holding_ = true on activate)
  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  // Run until trajectory ends, then until cmd_timeout fires
  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  // Without velocity state, must fall back to set_hold_position -> trivial trajectory
  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_trivial_traj());
  expectCommandPoint(INITIAL_POS_JOINTS);

  executor.cancel();
}

TEST_F(TrajectoryControllerTest, activate_fails_without_finite_hold_position)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  SetUpTrajectoryController(executor);
  ASSERT_TRUE(configure_succeeds(traj_controller_));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  AssignInterfaces(false, {nan, nan, nan});

  EXPECT_NE(
    traj_controller_->get_node()->activate().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  executor.cancel();
}

// std::max(0.0, NaN) == 0.0, so an unwritten (NaN) velocity state must not reach the ramp.
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_nan_velocity_state_commands_no_nan)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<double> nan_vel = {nan, nan, nan};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(
    executor, params, false, 0.0, 1.0, INITIAL_POS_JOINTS, nan_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));
  updateController(rclcpp::Duration::from_seconds(0.1));

  for (size_t i = 0; i < 3; ++i)
  {
    const auto commanded = pos_cmd_interfaces_[i]->get_optional();
    ASSERT_TRUE(commanded.has_value());
    EXPECT_TRUE(std::isfinite(commanded.value()))
      << "joint " << i << " was commanded a non-finite position: " << commanded.value();
  }

  executor.cancel();
}

/**
 * @brief When max_deceleration_on_cancel is 0.0 (the default) for any joint, the
 * controller disables should_decelerate_on_cancel_ internally during configure and falls back
 * to set_hold_position on timeout.
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_fallback_zero_max_decel)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  // decelerate_on_cancel = true but no max_deceleration_on_cancel set (defaults to 0.0)
  // -> controller disables should_decelerate_on_cancel_ and falls back to set_hold_position
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(executor, params);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  // Zero max_decel disables the feature; should produce a trivial hold trajectory
  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_trivial_traj());
  expectCommandPoint(INITIAL_POS_JOINTS);

  executor.cancel();
}

/**
 * @brief With positive joint velocities, decelerate_to_hold_position should create a
 * non-trivial multi-point trajectory and command the analytically-computed hold position:
 *   hold_pos = p0 + v0^2 / (2 * max_decel)
 *
 * With position-only command interface the velocity state (joint_vel_) is initialised
 * to initial_vel_joints and not overwritten during trajectory execution, so the
 * function sees a constant nonzero v0 when the timeout fires.
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_positive_velocity)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  constexpr double max_decel = 10.0;
  // Use the URDF velocity limit (0.2 rad/s) to stay within the pre-allocated stop
  // trajectory size and avoid a resize warning during the test
  const std::vector<double> initial_vel = {0.2, 0.2, 0.2};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  // separate_cmd_and_state_values=false: joint_vel_ backs both the velocity command
  // interface (unused here) and the velocity state interface.  With a position-only
  // command interface the controller never writes to joint_vel_, so the velocity
  // state remains at initial_vel throughout the test.
  SetUpAndActivateTrajectoryController(
    executor, params, false, 0.0, 1.0, INITIAL_POS_JOINTS, initial_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // Target the current position so joint_pos_ stays at INITIAL_POS_JOINTS
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  // Run trajectory to completion then wait for cmd_timeout to fire
  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  // Timeout fired: decelerate_to_hold_position should have installed a non-trivial trajectory
  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());

  // Execute the deceleration trajectory (max stop time = 0.2 / 10.0 = 0.02 s)
  updateController(rclcpp::Duration::from_seconds(0.1));

  // Analytical hold position: p0 + v0^2 / (2 * max_decel)
  const double stop_dist = (initial_vel[0] * initial_vel[0]) / (2.0 * max_decel);
  const std::vector<double> expected_hold = {
    INITIAL_POS_JOINTS[0] + stop_dist, INITIAL_POS_JOINTS[1] + stop_dist,
    INITIAL_POS_JOINTS[2] + stop_dist};

  // expect_trivial_traj=false: stop_trajectory_ has multiple points and stays active
  expectCommandPoint(expected_hold, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false);

  executor.cancel();
}

/**
 * @brief With negative joint velocities, decelerate_to_hold_position should produce a
 * non-trivial trajectory and command a hold position that is below p0:
 *   hold_pos = p0 - v0^2 / (2 * max_decel)
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_negative_velocity)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  constexpr double max_decel = 10.0;
  const std::vector<double> initial_vel = {-0.2, -0.2, -0.2};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(
    executor, params, false, 0.0, 1.0, INITIAL_POS_JOINTS, initial_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());

  updateController(rclcpp::Duration::from_seconds(0.1));

  // Negative velocity: stop direction is -1.0, so hold_pos = p0 - v0^2 / (2 * max_decel)
  const double stop_dist = (initial_vel[0] * initial_vel[0]) / (2.0 * max_decel);
  const std::vector<double> expected_hold = {
    INITIAL_POS_JOINTS[0] - stop_dist, INITIAL_POS_JOINTS[1] - stop_dist,
    INITIAL_POS_JOINTS[2] - stop_dist};

  expectCommandPoint(expected_hold, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false);

  executor.cancel();
}

/**
 * @brief Each joint should decelerate independently based on its own initial velocity.
 * With asymmetric per-joint velocities the hold positions follow:
 *   hold_pos_i = p0_i + sign(v0_i) * v0_i^2 / (2 * max_decel)
 *
 * A joint with zero velocity should remain at its initial position.
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_per_joint_calculation)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  constexpr double max_decel = 10.0;
  // joint1 moves forward, joint2 moves backward, joint3 is stationary
  const std::vector<double> initial_vel = {0.2, -0.1, 0.0};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(
    executor, params, false, 0.0, 1.0, INITIAL_POS_JOINTS, initial_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());

  updateController(rclcpp::Duration::from_seconds(0.1));

  // Compute per-joint expected hold positions analytically
  std::vector<double> expected_hold(3);
  for (size_t i = 0; i < 3; ++i)
  {
    const double direction = (initial_vel[i] >= 0.0) ? 1.0 : -1.0;
    const double stop_dist = (initial_vel[i] * initial_vel[i]) / (2.0 * max_decel);
    expected_hold[i] = INITIAL_POS_JOINTS[i] + direction * stop_dist;
  }

  // Sanity check: joint3 had zero velocity so its hold position equals the initial
  EXPECT_NEAR(INITIAL_POS_JOINTS[2], expected_hold[2], EPS);

  expectCommandPoint(expected_hold, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false);

  executor.cancel();
}

// command_joints = [joint3, joint1] is a non-prefix, reordered subset of joint_names_, so
// map_cmd_to_joints_ = [2, 0]: command index i must not be used as the state index directly.
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_non_prefix_command_joints)
{
  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  constexpr double max_decel = 10.0;
  // distinct per-joint velocities: a wrong state index yields a visibly different hold position
  const std::vector<double> initial_vel = {0.2, -0.3, 0.4};
  const std::vector<std::string> command_joint_names{joint_names_[2], joint_names_[0]};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("command_joints", command_joint_names),
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  SetUpAndActivateTrajectoryController(
    executor, params, false, 0.0, 1.0, INITIAL_POS_JOINTS, initial_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));
  updateController(rclcpp::Duration::from_seconds(0.1));

  const auto hold_for_state_index = [&](size_t state_index)
  {
    const double direction = (initial_vel[state_index] >= 0.0) ? 1.0 : -1.0;
    const double stop_dist =
      (initial_vel[state_index] * initial_vel[state_index]) / (2.0 * max_decel);
    return INITIAL_POS_JOINTS[state_index] + direction * stop_dist;
  };

  // joint3 (state index 2) is command index 0; joint1 (state index 0) is command index 1.
  EXPECT_NEAR(
    hold_for_state_index(2), pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD)
    << "joint3 held using the wrong joint's state";
  EXPECT_NEAR(
    hold_for_state_index(0), pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD)
    << "joint1 held using the wrong joint's state";

  executor.cancel();
}

/**
 * @brief With a position+velocity command interface, verify that velocity commands
 * are ramped to zero during deceleration and that the position command reaches the
 * analytical hold position.
 *
 * separate_cmd_and_state_values=true decouples the velocity state interface
 * (joint_state_vel_) from the velocity command output (joint_vel_), so a stable
 * nonzero v0 is presented to the function regardless of what the controller wrote
 * during the preceding trajectory.
 */
TEST_F(TrajectoryControllerTest, decelerate_to_hold_position_velocity_command_ramps_to_zero)
{
  command_interface_types_ = {"position", "velocity"};

  rclcpp::executors::MultiThreadedExecutor executor;
  constexpr double cmd_timeout = 0.1;
  constexpr double max_decel = 10.0;
  const std::vector<double> initial_vel = {0.2, 0.2, 0.2};

  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("cmd_timeout", cmd_timeout),
    // timeout only activates when cmd_timeout > constraints.goal_time
    rclcpp::Parameter("constraints.goal_time", 0.001),
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};

  // separate_cmd_and_state_values=true: position/velocity commands write to joint_pos_/
  // joint_vel_; state interfaces read from joint_state_pos_/joint_state_vel_.
  // AssignInterfaces initialises joint_state_vel_ to INITIAL_VEL_JOINTS (0.0),
  // so we set it manually to initial_vel after activation.
  SetUpAndActivateTrajectoryController(
    executor, params, true, 0.0, 1.0, INITIAL_POS_JOINTS, initial_vel);

  ASSERT_TRUE(traj_controller_->has_velocity_state_interface());
  ASSERT_TRUE(traj_controller_->has_velocity_command_interface());

  // Present a nonzero velocity state so decelerate_to_hold_position sees v0 != 0
  joint_state_vel_[0] = initial_vel[0];
  joint_state_vel_[1] = initial_vel[1];
  joint_state_vel_[2] = initial_vel[2];
  std::ignore = vel_state_interfaces_[0]->set_value(joint_state_vel_[0]);
  std::ignore = vel_state_interfaces_[1]->set_value(joint_state_vel_[1]);
  std::ignore = vel_state_interfaces_[2]->set_value(joint_state_vel_[2]);

  constexpr auto FIRST_POINT_TIME = std::chrono::milliseconds(250);
  builtin_interfaces::msg::Duration time_from_start{rclcpp::Duration(FIRST_POINT_TIME)};
  // joint_state_pos_ stays at INITIAL_POS_JOINTS (separate state is not updated by
  // position commands), so targeting INITIAL_POS_JOINTS requires zero commanded movement
  std::vector<std::vector<double>> points{{INITIAL_POS_JOINTS}};
  publish(time_from_start, points, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);

  updateController(rclcpp::Duration(FIRST_POINT_TIME));
  updateController(rclcpp::Duration::from_seconds(cmd_timeout + 0.05));

  EXPECT_TRUE(traj_controller_->has_active_traj());
  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());

  // Execute the deceleration trajectory (stop time = 0.2 / 10.0 = 0.02 s)
  updateController(rclcpp::Duration::from_seconds(0.1));

  // Velocity commands (joint_vel_) must have been driven to zero
  EXPECT_NEAR(0.0, vel_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
  EXPECT_NEAR(0.0, vel_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
  EXPECT_NEAR(0.0, vel_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);

  // Position commands (joint_pos_) must equal the analytical hold position.
  // p0 = joint_state_pos_ = INITIAL_POS_JOINTS (unchanged by separate-mode commands)
  const double stop_dist = (initial_vel[0] * initial_vel[0]) / (2.0 * max_decel);
  const std::vector<double> expected_hold = {
    INITIAL_POS_JOINTS[0] + stop_dist, INITIAL_POS_JOINTS[1] + stop_dist,
    INITIAL_POS_JOINTS[2] + stop_dist};

  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(expected_hold[0], pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(expected_hold[1], pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(expected_hold[2], pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  executor.cancel();
}

/**
 * @brief sort_to_local_joint_order must be safe to call concurrently from different controller
 * instances, e.g. two controller managers in one process. Detection is probabilistic: a shared
 * buffer shows up as wrong values, wrong sizes or heap corruption under this load.
 */
TEST_F(TrajectoryControllerTest, concurrent_sort_to_local_joint_order)
{
  // different dofs, so a shared buffer is also resized while the other instance uses it
  auto make_controller = [this](const std::vector<std::string> & joints)
  {
    joint_names_ = joints;
    controller_name_ = "jtc_" + std::to_string(joints.size());
    EXPECT_EQ(SetUpTrajectoryControllerLocal(), controller_interface::return_type::OK);
    EXPECT_TRUE(configure_succeeds(traj_controller_));
    return std::move(traj_controller_);
  };
  auto controller_a = make_controller({"joint1", "joint2", "joint3"});
  auto controller_b = make_controller({"joint1", "joint2"});

  std::atomic<bool> go{false};
  std::atomic<bool> failed{false};
  auto run =
    [&](test_trajectory_controllers::TestableJointTrajectoryController & controller, double offset)
  {
    const auto joints = controller.get_node()->get_parameter("joints").as_string_array();
    std::vector<double> expected(joints.size());
    for (size_t i = 0; i < expected.size(); ++i)
    {
      expected[i] = offset + static_cast<double>(i);
    }
    trajectory_msgs::msg::JointTrajectory msg;
    msg.joint_names.assign(joints.rbegin(), joints.rend());
    msg.points.resize(1);
    msg.points[0].positions.assign(expected.rbegin(), expected.rend());
    msg.points[0].velocities = msg.points[0].positions;

    while (!go.load())
    {
      std::this_thread::yield();
    }
    for (size_t i = 0; i < 100000 && !failed.load(); ++i)
    {
      auto sorted = std::make_shared<trajectory_msgs::msg::JointTrajectory>(msg);
      controller.sort_to_local_joint_order(sorted);
      if (sorted->points[0].positions != expected || sorted->points[0].velocities != expected)
      {
        failed.store(true);
      }
    }
  };
  std::thread thread_a(run, std::ref(*controller_a), 100.0);
  std::thread thread_b(run, std::ref(*controller_b), 200.0);
  go.store(true);
  thread_a.join();
  thread_b.join();
  EXPECT_FALSE(failed.load());
}

// Chained mode: a preceding controller writes the desired state to the reference interfaces.
class TrajectoryControllerChainedTest : public TrajectoryControllerTest
{
public:
  /// Configure the controller, export its references, set the chained mode and activate it.
  std::vector<hardware_interface::CommandInterface::SharedPtr> SetUpChainedController(
    rclcpp::Executor & executor, bool chained_mode = true, double k_p = 0.0)
  {
    SetUpTrajectoryController(executor, {{"allow_nonzero_velocity_at_trajectory_end", true}});
    SetPidParameters(k_p);
    EXPECT_TRUE(configure_succeeds(traj_controller_));
    auto references = traj_controller_->export_reference_interfaces();
    EXPECT_TRUE(traj_controller_->set_chained_mode(chained_mode));
    AssignInterfaces();
    EXPECT_TRUE(activate_succeeds(traj_controller_));
    return references;
  }

  /// Set the references of one type (0: position, 1: velocity, 2: acceleration, 3: effort).
  void SetReferences(
    const std::vector<hardware_interface::CommandInterface::SharedPtr> & references,
    size_t type_index, const std::vector<double> & values)
  {
    const std::vector<std::string> types = {"position", "velocity", "acceleration", "effort"};
    size_t i = 0;
    for (const auto & reference : references)
    {
      if (reference->get_interface_name() == types[type_index])
      {
        ASSERT_LT(i, values.size());
        ASSERT_TRUE(reference->set_value(values[i++]));
      }
    }
    ASSERT_EQ(i, values.size()) << "references of type '" << types[type_index] << "'";
  }

  /// Configure the controller and check the names of its references.
  void ExpectReferenceTypes(rclcpp::Executor & executor, const std::vector<std::string> & types)
  {
    SetUpTrajectoryController(executor);
    ASSERT_TRUE(configure_succeeds(traj_controller_));
    const auto references = traj_controller_->export_reference_interfaces();
    ASSERT_EQ(references.size(), types.size() * joint_names_.size());
    for (size_t type = 0; type < types.size(); ++type)
    {
      for (size_t i = 0; i < joint_names_.size(); ++i)
      {
        const auto & reference = references[type * joint_names_.size() + i];
        EXPECT_EQ(
          reference->get_name(), controller_name_ + "/" + joint_names_[i] + "/" + types[type]);
        EXPECT_TRUE(std::isnan(reference->get_optional().value()));
      }
    }
    EXPECT_TRUE(traj_controller_->is_chainable());
  }
};

TEST_F(TrajectoryControllerChainedTest, exports_position_velocity_acceleration_references)
{
  command_interface_types_ = {"position"};
  rclcpp::executors::SingleThreadedExecutor executor;
  ExpectReferenceTypes(executor, {"position", "velocity", "acceleration"});
}

TEST_F(TrajectoryControllerChainedTest, exports_effort_references_with_position_and_effort)
{
  command_interface_types_ = {"position", "effort"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  ExpectReferenceTypes(executor, {"position", "velocity", "acceleration", "effort"});
}

TEST_F(TrajectoryControllerChainedTest, exports_effort_references_for_pid_adapter)
{
  command_interface_types_ = {"effort"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  ExpectReferenceTypes(executor, {"position", "velocity", "acceleration", "effort"});
}

TEST_F(TrajectoryControllerChainedTest, holds_position_until_first_reference)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  SetUpChainedController(executor);
  ASSERT_TRUE(traj_controller_->is_in_chained_mode());

  updateController(rclcpp::Duration::from_seconds(0.1));
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(INITIAL_POS_JOINTS[i], pos_cmd_interfaces_[i]->get_optional().value(), EPS);
  }
}

TEST_F(TrajectoryControllerChainedTest, writes_position_references_to_commands)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);

  const std::vector<double> positions = {1.1, 2.2, 3.3};
  SetReferences(references, 0, positions);
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(positions[i], pos_cmd_interfaces_[i]->get_optional().value(), EPS);
  }

  // A missing (NaN) position reference keeps the last command.
  SetReferences(references, 0, {std::numeric_limits<double>::quiet_NaN(), 5.0, 6.0});
  traj_controller_->update(
    rclcpp::Time(0, 10000000, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(1.1, pos_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(5.0, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(6.0, pos_cmd_interfaces_[2]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, writes_velocity_and_acceleration_references_to_commands)
{
  command_interface_types_ = {"position", "velocity", "acceleration"};
  state_interface_types_ = {"position", "velocity", "acceleration"};
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);

  SetReferences(references, 0, {1.1, 2.2, 3.3});
  SetReferences(references, 1, {0.1, 0.2, 0.3});
  SetReferences(references, 2, {0.01, 0.02, 0.03});
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(2.2, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(0.2, vel_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(0.02, acc_cmd_interfaces_[1]->get_optional().value(), EPS);

  // Missing velocity and acceleration references are zero.
  SetReferences(references, 1, std::vector<double>(3, std::numeric_limits<double>::quiet_NaN()));
  SetReferences(references, 2, std::vector<double>(3, std::numeric_limits<double>::quiet_NaN()));
  traj_controller_->update(
    rclcpp::Time(0, 10000000, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(0.0, vel_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(0.0, acc_cmd_interfaces_[1]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, ignores_trajectory_topic_in_chained_mode)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);
  SetReferences(references, 0, {1.1, 2.2, 3.3});

  builtin_interfaces::msg::Duration time_from_start;
  time_from_start.sec = 0;
  time_from_start.nanosec = 100000000;
  publish(time_from_start, {{3.0, 4.0, 5.0}}, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);
  updateController(rclcpp::Duration::from_seconds(0.3));

  EXPECT_NEAR(1.1, pos_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(2.2, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(3.3, pos_cmd_interfaces_[2]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, follows_trajectory_topic_after_chained_mode)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);
  SetReferences(references, 0, {1.1, 2.2, 3.3});
  updateController(rclcpp::Duration::from_seconds(0.05));

  // The controller manager changes the chained mode only of inactive controllers.
  ASSERT_TRUE(deactivate_succeeds(traj_controller_));
  ASSERT_TRUE(traj_controller_->set_chained_mode(false));
  ASSERT_TRUE(activate_succeeds(traj_controller_));
  ASSERT_FALSE(traj_controller_->is_in_chained_mode());

  builtin_interfaces::msg::Duration time_from_start;
  time_from_start.sec = 0;
  time_from_start.nanosec = 100000000;
  publish(time_from_start, {{3.0, 4.0, 5.0}}, rclcpp::Time(0, 0, RCL_STEADY_TIME));
  traj_controller_->wait_for_trajectory(executor);
  updateController(rclcpp::Duration::from_seconds(0.3));

  EXPECT_NEAR(3.0, pos_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(4.0, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(5.0, pos_cmd_interfaces_[2]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, keeps_last_reference_while_writer_holds_lock)
{
  command_interface_types_ = {"position", "velocity"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);
  const size_t velocity_offset = joint_names_.size();

  SetReferences(references, 0, {1.1, 2.2, 3.3});
  SetReferences(references, 1, {0.1, 0.2, 0.3});
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));

  SetReferences(references, 0, {4.4, 5.5, 6.6});
  SetReferences(references, 1, {0.4, 0.5, 0.6});
  {
    // The preceding controller writes the references of joint 1 in this cycle.
    std::unique_lock<std::shared_mutex> position_lock(references[0]->get_mutex());
    std::unique_lock<std::shared_mutex> velocity_lock(references[velocity_offset]->get_mutex());
    traj_controller_->update(
      rclcpp::Time(0, 10000000, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  }
  // The locked references keep the value of the last cycle, the others are new.
  EXPECT_NEAR(1.1, pos_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(0.1, vel_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(5.5, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(0.5, vel_cmd_interfaces_[1]->get_optional().value(), EPS);

  traj_controller_->update(
    rclcpp::Time(0, 20000000, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(4.4, pos_cmd_interfaces_[0]->get_optional().value(), EPS);
  EXPECT_NEAR(0.4, vel_cmd_interfaces_[0]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, pid_adapter_writes_velocity_commands_in_chained_mode)
{
  command_interface_types_ = {"velocity"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  constexpr double k_p = 2.0;
  const auto references = SetUpChainedController(executor, true, k_p);

  // Desired position 0.1 above the current position, desired velocity 0.3.
  std::vector<double> positions(joint_names_.size());
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    positions[i] = INITIAL_POS_JOINTS[i] + 0.1;
  }
  SetReferences(references, 0, positions);
  SetReferences(references, 1, {0.3, 0.3, 0.3});
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));

  // Velocity feed-forward plus P term of the position error.
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(0.3 + k_p * 0.1, vel_cmd_interfaces_[i]->get_optional().value(), 1e-6);
  }
}

TEST_F(TrajectoryControllerChainedTest, writes_effort_references_to_commands)
{
  command_interface_types_ = {"position", "effort"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);

  SetReferences(references, 0, {1.1, 2.2, 3.3});
  SetReferences(references, 3, {0.5, 1.5, 2.5});
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(2.2, pos_cmd_interfaces_[1]->get_optional().value(), EPS);
  EXPECT_NEAR(1.5, eff_cmd_interfaces_[1]->get_optional().value(), EPS);

  // A missing effort reference is zero.
  SetReferences(references, 3, std::vector<double>(3, std::numeric_limits<double>::quiet_NaN()));
  traj_controller_->update(
    rclcpp::Time(0, 10000000, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  EXPECT_NEAR(0.0, eff_cmd_interfaces_[1]->get_optional().value(), EPS);
}

TEST_F(TrajectoryControllerChainedTest, pid_adapter_adds_effort_reference_as_feed_forward)
{
  command_interface_types_ = {"effort"};
  state_interface_types_ = {"position", "velocity"};
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto references = SetUpChainedController(executor);

  // No position and velocity error: the effort command is the effort reference only.
  SetReferences(references, 0, INITIAL_POS_JOINTS);
  SetReferences(references, 1, {0.0, 0.0, 0.0});
  SetReferences(references, 3, {0.5, 1.5, 2.5});
  traj_controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10000000));
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(0.5 + static_cast<double>(i), eff_cmd_interfaces_[i]->get_optional().value(), 1e-6);
  }
}
