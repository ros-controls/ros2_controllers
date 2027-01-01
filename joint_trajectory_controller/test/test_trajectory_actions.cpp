// Copyright 2020 Open Source Robotics Foundation, Inc.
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

#ifndef _MSC_VER
#include <cxxabi.h>
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "control_msgs/action/detail/follow_joint_trajectory__struct.hpp"
#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/client.hpp"
#include "rclcpp_action/client_goal_handle.hpp"
#include "rclcpp_action/create_client.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rcutils/logging.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "test_trajectory_controller_utils.hpp"

using std::placeholders::_1;
using std::placeholders::_2;
using test_trajectory_controllers::TestableJointTrajectoryController;
using test_trajectory_controllers::TrajectoryControllerTest;
using trajectory_msgs::msg::JointTrajectoryPoint;

// Calls a function once, from inside the log call whose message is the given text
class LogHook
{
public:
  LogHook(const std::string & text, std::function<void()> function)
  {
    text_ = text;
    function_ = std::move(function);
    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(
      [](
        const rcutils_log_location_t * location, int severity, const char * name,
        rcutils_time_point_value_t timestamp, const char * format, va_list * args)
      {
        va_list args_copy;
        va_copy(args_copy, *args);
        char message[256];
        std::vsnprintf(message, sizeof(message), format, args_copy);
        va_end(args_copy);
        previous_handler_(location, severity, name, timestamp, format, args);
        if (function_ && message == text_)
        {
          std::exchange(function_, nullptr)();
        }
      });
  }
  ~LogHook() { rcutils_logging_set_output_handler(previous_handler_); }

private:
  static inline std::string text_;
  static inline std::function<void()> function_;
  static inline rcutils_logging_output_handler_t previous_handler_;
};

class TestTrajectoryActions : public TrajectoryControllerTest
{
protected:
  void SetUp()
  {
    TrajectoryControllerTest::SetUp();
    goal_options_.result_callback =
      std::bind(&TestTrajectoryActions::common_result_response, this, _1);
    goal_options_.feedback_callback = nullptr;
  }

  void SetUpExecutor(
    const std::vector<rclcpp::Parameter> & parameters = {},
    bool separate_cmd_and_state_values = false, double kp = 0.0, double ff = 1.0)
  {
    setup_executor_ = true;

    SetUpAndActivateTrajectoryController(
      executor_, parameters, separate_cmd_and_state_values, kp, ff);

    SetUpActionClient();

    executor_.add_node(node_->get_node_base_interface());

    executor_future_handle_ = std::async(std::launch::async, [&]() -> void { executor_.spin(); });
  }

  void SetUpControllerHardware()
  {
    setup_controller_hw_ = true;

    controller_hw_thread_ = std::thread(
      [&]()
      {
        // controller hardware cycle update loop
        auto clock = rclcpp::Clock(RCL_STEADY_TIME);
        auto now_time = clock.now();
        auto last_time = now_time;
        rclcpp::Duration wait = rclcpp::Duration::from_seconds(2.0);
        auto end_time = last_time + wait;
        while (clock.now() < end_time)
        {
          now_time = clock.now();
          traj_controller_->update(now_time, now_time - last_time);
          mirrorCommandToStateIfNotSeparate();
          last_time = now_time;
        }
      });

    // sometimes doesn't receive calls when we don't sleep
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }

  void SetUpActionClient()
  {
    action_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
      node_->get_node_base_interface(), node_->get_node_graph_interface(),
      node_->get_node_logging_interface(), node_->get_node_waitables_interface(),
      controller_name_ + "/follow_joint_trajectory");

    bool response = action_client_->wait_for_action_server(std::chrono::seconds(1));
    if (!response)
    {
      throw std::runtime_error("could not get action server");
    }
  }

  static void TearDownTestCase() { rclcpp::shutdown(); }

  void TearDown()
  {
    TearDownControllerHardware();
    TearDownExecutor();
    TrajectoryControllerTest::TearDown();
  }

  void TearDownExecutor()
  {
    if (setup_executor_)
    {
      setup_executor_ = false;
      executor_.cancel();
      executor_future_handle_.wait();
    }
  }

  void TearDownControllerHardware()
  {
    if (setup_controller_hw_)
    {
      setup_controller_hw_ = false;
      if (controller_hw_thread_.joinable())
      {
        controller_hw_thread_.join();
      }
    }
  }

  using FollowJointTrajectoryMsg = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectoryMsg>;
  using GoalOptions = rclcpp_action::Client<FollowJointTrajectoryMsg>::SendGoalOptions;

  std::shared_future<typename GoalHandle::SharedPtr> sendActionGoal(
    const std::vector<JointTrajectoryPoint> & points, double goal_time_tolerance,
    const GoalOptions & opt,
    const std::vector<control_msgs::msg::JointTolerance> path_tolerance =
      std::vector<control_msgs::msg::JointTolerance>(),
    const std::vector<control_msgs::msg::JointTolerance> goal_tolerance =
      std::vector<control_msgs::msg::JointTolerance>())
  {
    control_msgs::action::FollowJointTrajectory_Goal goal_msg;
    goal_msg.goal_time_tolerance = rclcpp::Duration::from_seconds(goal_time_tolerance);
    goal_msg.goal_tolerance = goal_tolerance;
    goal_msg.path_tolerance = path_tolerance;
    goal_msg.trajectory.joint_names = joint_names_;
    goal_msg.trajectory.points = points;

    return action_client_->async_send_goal(goal_msg, opt);
  }

  void UpdateCycles(size_t cycles)
  {
    const auto period = rclcpp::Duration::from_seconds(0.01);
    for (size_t k = 0; k < cycles; ++k)
    {
      update_time_ += period;
      traj_controller_->update(update_time_, period);
    }
  }

  // update() runs on the test thread here, so the cancel lands between two known cycles
  GoalHandle::SharedPtr SendGoalAndStartMoving()
  {
    std::vector<JointTrajectoryPoint> points(2);
    for (size_t k = 0; k < points.size(); ++k)
    {
      const double offset = 0.5 * static_cast<double>(k + 1);
      points[k].time_from_start = rclcpp::Duration::from_seconds(offset);
      for (const double initial : INITIAL_POS_JOINTS)
      {
        points[k].positions.push_back(initial + offset);
      }
    }
    const auto goal_handle = sendActionGoal(points, 1.0, goal_options_).get();
    if (update_time_.nanoseconds() == 0)
    {
      update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    }
    for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
    {
      UpdateCycles(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    UpdateCycles(10);
    return goal_handle;
  }

  GoalHandle::SharedPtr SendOnePointGoal()
  {
    if (update_time_.nanoseconds() == 0)
    {
      update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    }
    std::vector<JointTrajectoryPoint> points(1);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.5);
    points[0].positions = one_point_goal_;
    // not async_get_result(): it throws if the result has already arrived
    auto result = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    one_point_result_ = result->get_future().share();
    GoalOptions options;
    options.result_callback = [result](const auto & wrapped) { result->set_value(wrapped); };
    return sendActionGoal(points, 1.0, options).get();
  }

  // AssignInterfaces() appends, so the interfaces of the latest activation are the last ones
  std::vector<double> GetCommandedPositions()
  {
    std::vector<double> positions;
    for (size_t k = pos_cmd_interfaces_.size() - joint_names_.size();
         k < pos_cmd_interfaces_.size(); ++k)
    {
      positions.push_back(pos_cmd_interfaces_[k]->get_optional().value());
    }
    return positions;
  }

  const std::vector<double> one_point_goal_{2.0, 3.0, 4.0};
  std::shared_future<GoalHandle::WrappedResult> one_point_result_;

  rclcpp_action::Client<FollowJointTrajectoryMsg>::SharedPtr action_client_;
  rclcpp::Time update_time_{0, 0, RCL_STEADY_TIME};
  rclcpp_action::ResultCode common_resultcode_ = rclcpp_action::ResultCode::UNKNOWN;
  int common_action_result_code_ = control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL;

  bool setup_executor_ = false;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::future<void> executor_future_handle_;

  bool setup_controller_hw_ = false;
  std::thread controller_hw_thread_;

  GoalOptions goal_options_;

public:
  void common_result_response(const GoalHandle::WrappedResult & result)
  {
    RCLCPP_DEBUG(
      node_->get_logger(), "common_result_response time: %f", rclcpp::Clock().now().seconds());
    common_resultcode_ = result.code;
    common_action_result_code_ = result.result->error_code;
    switch (result.code)
    {
      case rclcpp_action::ResultCode::SUCCEEDED:
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_DEBUG(node_->get_logger(), "Goal was aborted");
        return;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_DEBUG(node_->get_logger(), "Goal was canceled");
        return;
      default:
        RCLCPP_DEBUG(node_->get_logger(), "Unknown result code");
        return;
    }
  }

  size_t get_index_from_time(const rclcpp::Time & time, const std::vector<double> & times_vector)
  {
    const double time_in_seconds = time.seconds();
    return static_cast<size_t>(std::distance(
      times_vector.begin(),
      std::upper_bound(times_vector.begin(), times_vector.end(), time_in_seconds)));
  }
};

// From the tutorial: https://www.sandordargo.com/blog/2019/04/24/parameterized-testing-with-gtest
class TestTrajectoryActionsTestParameterized
: public TestTrajectoryActions,
  public ::testing::WithParamInterface<
    std::tuple<std::vector<std::string>, std::vector<std::string>>>
{
public:
  virtual void SetUp()
  {
    TestTrajectoryActions::SetUp();
    command_interface_types_ = std::get<0>(GetParam());
    state_interface_types_ = std::get<1>(GetParam());
  }

  static void TearDownTestCase() { TrajectoryControllerTest::TearDownTestCase(); }
};

class TestTrajectoryActionsTestScalingFactor : public TestTrajectoryActions,
                                               public ::testing::WithParamInterface<double>
{
public:
  virtual void SetUp() { TestTrajectoryActions::SetUp(); }

  static void TearDownTestCase() { TrajectoryControllerTest::TearDownTestCase(); }
};

TEST_P(TestTrajectoryActionsTestParameterized, test_success_single_point_sendgoal)
{
  // deactivate velocity tolerance
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};
  SetUpExecutor(params, false, 1.0, 0.0);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<double> point_positions{1.0, 2.0, 3.0};
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.5);
    point.positions = point_positions;

    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  // note: the action goal also is a trivial trajectory
  expectCommandPoint(point_positions);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_success_single_point_with_velocity_sendgoal)
{
  // deactivate velocity tolerance and allow velocity at trajectory end
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0),
    rclcpp::Parameter("allow_nonzero_velocity_at_trajectory_end", true)};
  SetUpExecutor(params, false, 1.0, 0.0);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<double> point_positions{1.0, 2.0, 3.0};
  std::vector<double> point_velocities{1.0, 1.0, 1.0};
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.5);
    point.positions = point_positions;
    point.velocities = point_velocities;

    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  // note: the action goal also is a trivial trajectory
  expectCommandPoint(point_positions, point_velocities);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_success_multi_point_sendgoal)
{
  // deactivate velocity tolerance
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};
  SetUpExecutor({params}, false, 1.0, 0.0);
  SetUpControllerHardware();

  // defining points and times
  std::vector<double> points_times{0.2, 0.3};
  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};

  // add feedback
  bool feedback_recv = false;
  goal_options_.feedback_callback =
    [&](
      rclcpp_action::ClientGoalHandle<FollowJointTrajectoryMsg>::SharedPtr,
      const std::shared_ptr<const FollowJointTrajectoryMsg::Feedback> feedback_msg)
  {
    feedback_recv = true;

    size_t expected_index =
      get_index_from_time(rclcpp::Time(0, 0) + feedback_msg->desired.time_from_start, points_times);
    EXPECT_EQ(static_cast<int32_t>(expected_index), feedback_msg->index);
  };

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal with multiple points
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(points_times.at(0));
    point1.positions = points_positions.at(0);
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(points_times.at(1));
    point2.positions = points_positions.at(1);
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(feedback_recv);
  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(points_positions.at(1));
}

TEST_P(TestTrajectoryActionsTestParameterized, test_success_multi_point_with_velocity_sendgoal)
{
  // deactivate velocity tolerance and allow velocity at trajectory end
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0),
    rclcpp::Parameter("allow_nonzero_velocity_at_trajectory_end", true)};
  SetUpExecutor(params, false, 1.0, 0.0);
  SetUpControllerHardware();

  // defining points and times
  std::vector<double> points_times{0.2, 0.3};
  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};
  std::vector<std::vector<double>> points_velocities{{{1.0, 1.0, 1.0}}, {{2.0, 2.0, 2.0}}};

  // add feedback
  bool feedback_recv = false;
  goal_options_.feedback_callback =
    [&](
      rclcpp_action::ClientGoalHandle<FollowJointTrajectoryMsg>::SharedPtr,
      const std::shared_ptr<const FollowJointTrajectoryMsg::Feedback> feedback_msg)
  {
    size_t expected_index =
      get_index_from_time(rclcpp::Time(0, 0) + feedback_msg->desired.time_from_start, points_times);
    EXPECT_EQ(static_cast<int32_t>(expected_index), feedback_msg->index);
    feedback_recv = true;
  };

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal with multiple points
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(points_times.at(0));
    point1.positions = points_positions.at(0);
    point1.velocities = points_velocities.at(0);
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(points_times.at(1));
    point2.positions = points_positions.at(1);
    point2.velocities = points_velocities.at(1);
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(feedback_recv);
  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(points_positions.at(1), points_velocities.at(1));
}

/**
 * Makes sense with position command interface only,
 * because no integration to position state interface is implemented
 */
TEST_F(TestTrajectoryActions, test_goal_tolerances_single_point_success)
{
  // set tolerance parameters
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.goal", 0.1),
    rclcpp::Parameter("constraints.joint2.goal", 0.1),
    rclcpp::Parameter("constraints.joint3.goal", 0.1)};

  SetUpExecutor(params);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<std::vector<double>> points_positions{{{1.0, 2.0, 3.0}}};
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.5);
    point.positions.resize(joint_names_.size());

    point.positions = points_positions.at(0);
    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(points_positions.at(0));
}
/**
 * Makes sense with position command interface only,
 * because no integration to position state interface is implemented
 */
TEST_F(TestTrajectoryActions, test_goal_tolerances_multi_point_success)
{
  // set tolerance parameters
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.goal", 0.1),
    rclcpp::Parameter("constraints.joint2.goal", 0.1),
    rclcpp::Parameter("constraints.joint3.goal", 0.1)};

  SetUpExecutor(params);
  SetUpControllerHardware();

  // defining points and times
  std::vector<double> points_times{0.2, 0.3};
  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};

  // add feedback
  bool feedback_recv = false;
  goal_options_.feedback_callback =
    [&](
      rclcpp_action::ClientGoalHandle<FollowJointTrajectoryMsg>::SharedPtr,
      const std::shared_ptr<const FollowJointTrajectoryMsg::Feedback> feedback_msg)
  {
    size_t expected_index =
      get_index_from_time(rclcpp::Time(0, 0) + feedback_msg->desired.time_from_start, points_times);
    EXPECT_EQ(static_cast<int32_t>(expected_index), feedback_msg->index);
    feedback_recv = true;
  };

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal with multiple points
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(points_times.at(0));
    point1.positions.resize(joint_names_.size());

    point1.positions = points_positions.at(0);
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(points_times.at(1));
    point2.positions.resize(joint_names_.size());

    point2.positions = points_positions.at(1);
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(feedback_recv);
  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(points_positions.at(1));
}

/**
 * No need for parameterized tests
 */
TEST_F(TestTrajectoryActions, test_tolerances_via_actions)
{
  // set tolerance parameters
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.goal", 0.1),
    rclcpp::Parameter("constraints.joint2.goal", 0.1),
    rclcpp::Parameter("constraints.joint3.goal", 0.1),
    rclcpp::Parameter("constraints.goal_time", default_goal_time),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.1),
    rclcpp::Parameter("constraints.joint1.trajectory", 0.1),
    rclcpp::Parameter("constraints.joint2.trajectory", 0.1),
    rclcpp::Parameter("constraints.joint3.trajectory", 0.1)};

  SetUpExecutor(params);

  {
    SCOPED_TRACE("Check default values");
    SetUpControllerHardware();
    std::shared_future<typename GoalHandle::SharedPtr> gh_future;
    // send goal
    {
      std::vector<JointTrajectoryPoint> points;
      JointTrajectoryPoint point;
      point.time_from_start = rclcpp::Duration::from_seconds(0.5);
      point.positions.resize(joint_names_.size());

      point.positions[0] = 1.0;
      point.positions[1] = 2.0;
      point.positions[2] = 3.0;
      points.push_back(point);

      gh_future = sendActionGoal(points, 0.0, goal_options_);
    }
    controller_hw_thread_.join();

    EXPECT_TRUE(gh_future.get());
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

    auto active_tolerances = traj_controller_->get_active_tolerances();
    expectDefaultTolerances(active_tolerances);
  }

  // send goal with nonzero tolerances, are they accepted?
  {
    SetUpControllerHardware();
    std::shared_future<typename GoalHandle::SharedPtr> gh_future;
    {
      std::vector<JointTrajectoryPoint> points;
      JointTrajectoryPoint point;
      point.time_from_start = rclcpp::Duration::from_seconds(0.5);
      point.positions.resize(joint_names_.size());

      point.positions[0] = 1.0;
      point.positions[1] = 2.0;
      point.positions[2] = 3.0;
      points.push_back(point);

      std::vector<control_msgs::msg::JointTolerance> path_tolerance;
      control_msgs::msg::JointTolerance tolerance;
      // add the same tolerance for every joint, give it in correct order
      tolerance.name = "joint1";
      tolerance.position = 0.2;
      tolerance.velocity = 0.3;
      tolerance.acceleration = 0.4;
      path_tolerance.push_back(tolerance);
      tolerance.name = "joint2";
      path_tolerance.push_back(tolerance);
      tolerance.name = "joint3";
      path_tolerance.push_back(tolerance);
      std::vector<control_msgs::msg::JointTolerance> goal_tolerance;
      // add different tolerances in jumbled order
      tolerance.name = "joint2";
      tolerance.position = 1.2;
      tolerance.velocity = 2.2;
      tolerance.acceleration = 3.2;
      goal_tolerance.push_back(tolerance);
      tolerance.name = "joint3";
      tolerance.position = 1.3;
      tolerance.velocity = 2.3;
      tolerance.acceleration = 3.3;
      goal_tolerance.push_back(tolerance);
      tolerance.name = "joint1";
      tolerance.position = 1.1;
      tolerance.velocity = 2.1;
      tolerance.acceleration = 3.1;
      goal_tolerance.push_back(tolerance);

      gh_future = sendActionGoal(points, 2.0, goal_options_, path_tolerance, goal_tolerance);
    }
    controller_hw_thread_.join();

    EXPECT_TRUE(gh_future.get());
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

    auto active_tolerances = traj_controller_->get_active_tolerances();
    EXPECT_DOUBLE_EQ(active_tolerances.goal_time_tolerance, 2.0);

    ASSERT_EQ(active_tolerances.state_tolerance.size(), 3);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(0).position, 0.2);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(0).velocity, 0.3);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(0).acceleration, 0.4);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(1).position, 0.2);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(1).velocity, 0.3);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(1).acceleration, 0.4);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(2).position, 0.2);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(2).velocity, 0.3);
    EXPECT_DOUBLE_EQ(active_tolerances.state_tolerance.at(2).acceleration, 0.4);

    ASSERT_EQ(active_tolerances.goal_state_tolerance.size(), 3);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(0).position, 1.1);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(0).velocity, 2.1);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(0).acceleration, 3.1);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(1).position, 1.2);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(1).velocity, 2.2);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(1).acceleration, 3.2);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(2).position, 1.3);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(2).velocity, 2.3);
    EXPECT_DOUBLE_EQ(active_tolerances.goal_state_tolerance.at(2).acceleration, 3.3);
  }

  // send goal without tolerances again, are the default ones used?
  {
    SetUpControllerHardware();

    std::shared_future<typename GoalHandle::SharedPtr> gh_future;
    {
      std::vector<JointTrajectoryPoint> points;
      JointTrajectoryPoint point;
      point.time_from_start = rclcpp::Duration::from_seconds(0.5);
      point.positions.resize(joint_names_.size());

      point.positions[0] = 1.0;
      point.positions[1] = 2.0;
      point.positions[2] = 3.0;
      points.push_back(point);

      gh_future = sendActionGoal(points, 0.0, goal_options_);
    }
    controller_hw_thread_.join();

    EXPECT_TRUE(gh_future.get());
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

    auto active_tolerances = traj_controller_->get_active_tolerances();
    expectDefaultTolerances(active_tolerances);
  }
}

TEST_F(TestTrajectoryActions, stopped_velocity_tolerance_enforced_with_position_only_command)
{
  command_interface_types_ = {"position"};
  state_interface_types_ = {"position", "velocity"};
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.goal_time", 0.25),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.001)};

  SetUpExecutor(params, true);
  update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();

  auto send_stationary_goal = [&](GoalOptions & opts)
  {
    std::vector<JointTrajectoryPoint> points(2);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
    points[0].positions = INITIAL_POS_JOINTS;
    points[0].velocities = {0.0, 0.0, 0.0};
    points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
    points[1].positions = INITIAL_POS_JOINTS;
    points[1].velocities = {0.0, 0.0, 0.0};

    auto gh = sendActionGoal(points, 0.0, opts).get();
    EXPECT_TRUE(gh);
    for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
    {
      UpdateCycles(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(traj_controller_->has_nontrivial_traj());
    return gh;
  };

  {
    SCOPED_TRACE("Control case: zero velocity feedback succeeds");
    for (auto & vel_if : vel_state_interfaces_)
    {
      std::ignore = vel_if->set_value(0.0);
    }
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_stationary_goal(opts));
    UpdateCycles(55);

    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, result.result->error_code);
  }

  {
    SCOPED_TRACE("Moving above stopped_velocity_tolerance aborts after goal_time");
    std::ignore = vel_state_interfaces_[0]->set_value(0.02);
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    struct VelocityErrorCapture
    {
      std::mutex mtx;
      std::vector<double> feedback_vel_error;
      std::vector<double> state_topic_vel_error;
    };
    auto capture = std::make_shared<VelocityErrorCapture>();
    auto state_sub = node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      controller_name_ + "/controller_state", rclcpp::SystemDefaultsQoS(),
      [capture](const control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr msg)
      {
        std::lock_guard<std::mutex> lock(capture->mtx);
        capture->state_topic_vel_error = msg->error.velocities;
      });
    GoalOptions opts;
    opts.feedback_callback =
      [capture](
        GoalHandle::SharedPtr,
        const std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Feedback> fb)
    {
      std::lock_guard<std::mutex> lock(capture->mtx);
      capture->feedback_vel_error = fb->error.velocities;
    };
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_stationary_goal(opts));
    UpdateCycles(55);
    EXPECT_EQ(std::future_status::timeout, result_future.wait_for(std::chrono::milliseconds(100)));

    UpdateCycles(30);
    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::GOAL_TOLERANCE_VIOLATED,
      result.result->error_code);

    const auto state_error = traj_controller_->get_state_error();
    ASSERT_EQ(joint_names_.size(), state_error.velocities.size());
    EXPECT_NEAR(-0.02, state_error.velocities[0], 1e-6);

    std::vector<double> fb_vel_error;
    std::vector<double> topic_vel_error;
    for (int i = 0; i < 50; ++i)
    {
      {
        std::lock_guard<std::mutex> lock(capture->mtx);
        fb_vel_error = capture->feedback_vel_error;
        topic_vel_error = capture->state_topic_vel_error;
      }
      if (
        !fb_vel_error.empty() && std::abs(fb_vel_error[0] - (-0.02)) < 1e-6 &&
        !topic_vel_error.empty() && std::abs(topic_vel_error[0] - (-0.02)) < 1e-6)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    state_sub.reset();
    ASSERT_EQ(joint_names_.size(), fb_vel_error.size());
    EXPECT_NEAR(-0.02, fb_vel_error[0], 1e-6);
    ASSERT_EQ(joint_names_.size(), topic_vel_error.size());
    EXPECT_NEAR(-0.02, topic_vel_error[0], 1e-6);
  }

  {
    SCOPED_TRACE("Settling within goal_time grace period succeeds");
    std::ignore = vel_state_interfaces_[0]->set_value(0.02);
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_stationary_goal(opts));
    UpdateCycles(60);
    EXPECT_EQ(std::future_status::timeout, result_future.wait_for(std::chrono::milliseconds(100)));

    std::ignore = vel_state_interfaces_[0]->set_value(0.0);
    UpdateCycles(2);
    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, result.result->error_code);
  }

  {
    SCOPED_TRACE("Moving positions-only trajectory does not succeed at final-segment speed");
    std::ignore = vel_state_interfaces_[0]->set_value(1.0);
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    std::vector<JointTrajectoryPoint> points(2);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
    points[0].positions = {
      INITIAL_POS_JOINTS[0] + 0.25, INITIAL_POS_JOINTS[1], INITIAL_POS_JOINTS[2]};
    points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
    points[1].positions = {
      INITIAL_POS_JOINTS[0] + 0.5, INITIAL_POS_JOINTS[1], INITIAL_POS_JOINTS[2]};

    ASSERT_TRUE(sendActionGoal(points, 0.0, opts).get());
    for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
    {
      UpdateCycles(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

    for (size_t k = 0; k < 85; ++k)
    {
      for (size_t i = 0; i < pos_state_interfaces_.size(); ++i)
      {
        std::ignore =
          pos_state_interfaces_[i]->set_value(pos_cmd_interfaces_[i]->get_optional().value());
      }
      UpdateCycles(1);
    }

    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::GOAL_TOLERANCE_VIOLATED,
      result.result->error_code);

    const auto state_error = traj_controller_->get_state_error();
    ASSERT_EQ(joint_names_.size(), state_error.velocities.size());
    EXPECT_NEAR(-1.0, state_error.velocities[0], 1e-6);
  }
}

TEST_F(TestTrajectoryActions, velocity_path_tolerance_enforced_with_position_only_command)
{
  command_interface_types_ = {"position"};
  state_interface_types_ = {"position", "velocity"};
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.goal_time", 0.25),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};

  SetUpExecutor(params, true);
  update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
  for (auto & vel_if : vel_state_interfaces_)
  {
    std::ignore = vel_if->set_value(0.0);
  }

  auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
  auto result_future = result_promise->get_future();
  struct VelocityErrorCapture
  {
    std::mutex mtx;
    std::vector<double> feedback_vel_error;
    std::vector<double> state_topic_vel_error;
  };
  auto capture = std::make_shared<VelocityErrorCapture>();
  auto state_sub = node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
    controller_name_ + "/controller_state", rclcpp::SystemDefaultsQoS(),
    [capture](const control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr msg)
    {
      std::lock_guard<std::mutex> lock(capture->mtx);
      capture->state_topic_vel_error = msg->error.velocities;
    });

  GoalOptions opts;
  opts.feedback_callback =
    [capture](
      GoalHandle::SharedPtr,
      const std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Feedback> fb)
  {
    std::lock_guard<std::mutex> lock(capture->mtx);
    capture->feedback_vel_error = fb->error.velocities;
  };
  opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
  { result_promise->set_value(r); };

  std::vector<JointTrajectoryPoint> points(2);
  points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  points[0].positions = INITIAL_POS_JOINTS;
  points[0].velocities = {0.0, 0.0, 0.0};
  points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
  points[1].positions = INITIAL_POS_JOINTS;
  points[1].velocities = {0.0, 0.0, 0.0};

  control_msgs::msg::JointTolerance tol;
  tol.name = joint_names_[0];
  tol.velocity = 0.05;
  const std::vector<control_msgs::msg::JointTolerance> path_tolerance = {tol};

  ASSERT_TRUE(sendActionGoal(points, 0.0, opts, path_tolerance).get());
  for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
  {
    UpdateCycles(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  // In-tolerance velocity error is reported in action feedback while moving
  std::ignore = vel_state_interfaces_[0]->set_value(0.03);
  UpdateCycles(1);
  std::vector<double> fb_vel_error;
  for (int i = 0; i < 50; ++i)
  {
    {
      std::lock_guard<std::mutex> lock(capture->mtx);
      fb_vel_error = capture->feedback_vel_error;
    }
    if (!fb_vel_error.empty() && std::abs(fb_vel_error[0] - (-0.03)) < 1e-6)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(joint_names_.size(), fb_vel_error.size());
  EXPECT_NEAR(-0.03, fb_vel_error[0], 1e-6);

  // Exceed path velocity tolerance while executing the trajectory
  std::ignore = vel_state_interfaces_[0]->set_value(0.5);
  UpdateCycles(5);
  ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
  const auto result = result_future.get();
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::PATH_TOLERANCE_VIOLATED,
    result.result->error_code);

  const auto state_error = traj_controller_->get_state_error();
  ASSERT_EQ(joint_names_.size(), state_error.velocities.size());
  EXPECT_NEAR(-0.5, state_error.velocities[0], 1e-6);

  std::vector<double> topic_vel_error;
  for (int i = 0; i < 50; ++i)
  {
    {
      std::lock_guard<std::mutex> lock(capture->mtx);
      topic_vel_error = capture->state_topic_vel_error;
    }
    if (!topic_vel_error.empty() && std::abs(topic_vel_error[0] - (-0.5)) < 1e-6)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  state_sub.reset();
  ASSERT_EQ(joint_names_.size(), topic_vel_error.size());
  EXPECT_NEAR(-0.5, topic_vel_error[0], 1e-6);
}

TEST_F(TestTrajectoryActions, stopped_velocity_tolerance_enforced_without_interpolation)
{
  command_interface_types_ = {"position"};
  state_interface_types_ = {"position", "velocity"};
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("interpolation_method", "none"),
    rclcpp::Parameter("constraints.goal_time", 0.25),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.001)};

  SetUpExecutor(params, true);
  update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
  std::ignore = vel_state_interfaces_[0]->set_value(0.02);

  auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
  auto result_future = result_promise->get_future();
  GoalOptions opts;
  opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
  { result_promise->set_value(r); };

  std::vector<JointTrajectoryPoint> points(2);
  points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  points[0].positions = INITIAL_POS_JOINTS;
  points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
  points[1].positions = INITIAL_POS_JOINTS;

  ASSERT_TRUE(sendActionGoal(points, 0.0, opts).get());
  for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
  {
    UpdateCycles(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  UpdateCycles(85);
  ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
  const auto result = result_future.get();
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::GOAL_TOLERANCE_VIOLATED,
    result.result->error_code);
}

TEST_F(TestTrajectoryActions, stopped_velocity_tolerance_ignored_without_velocity_state)
{
  command_interface_types_ = {"position"};
  state_interface_types_ = {"position"};
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.goal_time", 0.25),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.001)};

  SetUpExecutor(params, true);
  update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
  std::ignore = vel_state_interfaces_[0]->set_value(0.02);

  auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
  auto result_future = result_promise->get_future();
  GoalOptions opts;
  opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
  { result_promise->set_value(r); };

  std::vector<JointTrajectoryPoint> points(2);
  points[0].time_from_start = rclcpp::Duration::from_seconds(0.25);
  points[0].positions = INITIAL_POS_JOINTS;
  points[0].velocities = {0.0, 0.0, 0.0};
  points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
  points[1].positions = INITIAL_POS_JOINTS;
  points[1].velocities = {0.0, 0.0, 0.0};

  ASSERT_TRUE(sendActionGoal(points, 0.0, opts).get());
  for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
  {
    UpdateCycles(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  UpdateCycles(55);
  ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
  const auto result = result_future.get();
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, result.code);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, result.result->error_code);
}

TEST_F(TestTrajectoryActions, goal_check_runs_at_trajectory_end_not_lookahead)
{
  command_interface_types_ = {"position", "velocity"};
  state_interface_types_ = {"position", "velocity"};
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.goal_time", 0.055),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.01),
    rclcpp::Parameter("constraints.joint1.trajectory", 0.1),
    rclcpp::Parameter("constraints.joint1.goal", 0.1)};

  SetUpExecutor(params, true);
  update_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();

  auto send_two_point_goal = [&](GoalOptions & opts)
  {
    for (size_t k = 0; k < 10 && !traj_controller_->has_trivial_traj(); ++k)
    {
      UpdateCycles(1);
    }
    EXPECT_TRUE(traj_controller_->has_trivial_traj());

    std::vector<JointTrajectoryPoint> points(2);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.05);
    points[0].positions = INITIAL_POS_JOINTS;
    points[0].velocities = {0.0, 0.0, 0.0};
    points[1].time_from_start = rclcpp::Duration::from_seconds(0.10);
    points[1].positions = INITIAL_POS_JOINTS;
    points[1].velocities = {0.0, 0.0, 0.0};

    auto gh = sendActionGoal(points, 0.0, opts).get();
    EXPECT_TRUE(gh);
    for (size_t k = 0; k < 100 && !traj_controller_->has_nontrivial_traj(); ++k)
    {
      UpdateCycles(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(traj_controller_->has_nontrivial_traj());
    return gh;
  };

  {
    SCOPED_TRACE("Goal succeeds when traj_time reaches final point, not one cycle early");
    for (size_t i = 0; i < pos_state_interfaces_.size(); ++i)
    {
      std::ignore = pos_state_interfaces_[i]->set_value(INITIAL_POS_JOINTS[i]);
      std::ignore = vel_state_interfaces_[i]->set_value(0.0);
    }
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_two_point_goal(opts));
    UpdateCycles(9);
    EXPECT_EQ(std::future_status::timeout, result_future.wait_for(std::chrono::milliseconds(100)));

    UpdateCycles(1);
    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, result.result->error_code);
  }

  {
    SCOPED_TRACE("Path tolerance stays active on the cycle before final point");
    for (size_t i = 0; i < pos_state_interfaces_.size(); ++i)
    {
      std::ignore = pos_state_interfaces_[i]->set_value(INITIAL_POS_JOINTS[i]);
      std::ignore = vel_state_interfaces_[i]->set_value(0.0);
    }
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_two_point_goal(opts));
    UpdateCycles(8);
    EXPECT_EQ(std::future_status::timeout, result_future.wait_for(std::chrono::milliseconds(100)));

    std::ignore = pos_state_interfaces_[0]->set_value(INITIAL_POS_JOINTS[0] + 0.5);
    UpdateCycles(1);
    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::PATH_TOLERANCE_VIOLATED,
      result.result->error_code);
  }

  {
    SCOPED_TRACE("Goal tolerance abort respects goal_time after trajectory end");
    for (size_t i = 0; i < pos_state_interfaces_.size(); ++i)
    {
      std::ignore = pos_state_interfaces_[i]->set_value(INITIAL_POS_JOINTS[i]);
      std::ignore = vel_state_interfaces_[i]->set_value(i == 0 ? 0.5 : 0.0);
    }
    auto result_promise = std::make_shared<std::promise<GoalHandle::WrappedResult>>();
    auto result_future = result_promise->get_future();
    GoalOptions opts;
    opts.result_callback = [result_promise](const GoalHandle::WrappedResult & r)
    { result_promise->set_value(r); };

    ASSERT_TRUE(send_two_point_goal(opts));
    UpdateCycles(15);
    EXPECT_EQ(std::future_status::timeout, result_future.wait_for(std::chrono::milliseconds(100)));

    UpdateCycles(1);
    ASSERT_EQ(std::future_status::ready, result_future.wait_for(std::chrono::seconds(1)));
    const auto result = result_future.get();
    EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result.code);
    EXPECT_EQ(
      control_msgs::action::FollowJointTrajectory_Result::GOAL_TOLERANCE_VIOLATED,
      result.result->error_code);
  }
}

TEST_F(TestTrajectoryActions, preempted_goal_receives_aborted_result)
{
  SetUpExecutor();
  SetUpControllerHardware();

  rclcpp_action::ResultCode result_a = rclcpp_action::ResultCode::UNKNOWN;
  int error_code_a = -1;
  {
    std::vector<JointTrajectoryPoint> points(1);
    points[0].time_from_start = rclcpp::Duration::from_seconds(2.0);
    points[0].positions = {4.0, 5.0, 6.0};
    GoalOptions opts_a;
    opts_a.result_callback = [&result_a, &error_code_a](const GoalHandle::WrappedResult & r)
    {
      result_a = r.code;
      error_code_a = r.result->error_code;
    };
    sendActionGoal(points, 1.0, opts_a);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // goal B preempts A
  {
    std::vector<JointTrajectoryPoint> points(1);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.1);
    points[0].positions = {1.0, 2.0, 3.0};
    sendActionGoal(points, 1.0, goal_options_);
  }

  controller_hw_thread_.join();

  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result_a);
  EXPECT_EQ(control_msgs::action::FollowJointTrajectory_Result::INVALID_GOAL, error_code_a);
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
}

TEST_F(TestTrajectoryActions, blend_action_preempt_aborts_old_goal)
{
  // Goal A has a multi-point trajectory (has_nontrivial_msg() == true) so goal B preempts via
  // the blend code path: A is ABORTED and B SUCCEEDS.
  SetUpExecutor({rclcpp::Parameter("allow_trajectory_replacement", true)});
  SetUpControllerHardware();

  rclcpp_action::ResultCode result_a = rclcpp_action::ResultCode::UNKNOWN;
  {
    std::vector<JointTrajectoryPoint> points(2);
    points[0].time_from_start = rclcpp::Duration::from_seconds(1.0);
    points[0].positions = {2.0, 3.0, 4.0};
    points[1].time_from_start = rclcpp::Duration::from_seconds(2.0);
    points[1].positions = {4.0, 5.0, 6.0};
    GoalOptions opts_a;
    opts_a.result_callback = [&result_a](const GoalHandle::WrappedResult & r)
    { result_a = r.code; };
    sendActionGoal(points, 1.0, opts_a);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  {
    std::vector<JointTrajectoryPoint> points(1);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.4);
    points[0].positions = {1.0, 2.0, 3.0};
    sendActionGoal(points, 1.0, goal_options_);
  }
  // sample while B is still executing: the prefix count is reset by the hold installed afterwards
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "B was installed via the legacy path, so this test does not cover the blend";

  controller_hw_thread_.join();

  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result_a);
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
}

// A future-stamped goal is the headline case of the feature and no other action test covers it:
// with stamp > time the handoff offset runs through scaling_factor_ and the prefix carries old
// waypoints rather than only the bridge. Goal A needs two points so has_nontrivial_msg() holds and
// the blend actually fires, and its first waypoint sits inside the handoff window so it is spliced
// in. The exact prefix composition is left to the controller-level tests, where time is simulated;
// here it can shift with thread scheduling.
TEST_F(TestTrajectoryActions, blend_action_replaces_action_with_future_stamp)
{
  SetUpExecutor({rclcpp::Parameter("allow_trajectory_replacement", true)});

  // the goal stamp comes from the node clock, so update() must run on the same time source.
  // SetUpControllerHardware() drives it with RCL_STEADY_TIME, which would place the stamp decades
  // in the future and stall the handoff.
  setup_controller_hw_ = true;
  controller_hw_thread_ = std::thread(
    [&]()
    {
      auto clock = rclcpp::Clock(RCL_ROS_TIME);
      auto last_time = clock.now();
      const auto end_time = last_time + rclcpp::Duration::from_seconds(3.0);
      while (clock.now() < end_time)
      {
        const auto now_time = clock.now();
        traj_controller_->update(now_time, now_time - last_time);
        mirrorCommandToStateIfNotSeparate();
        last_time = now_time;
      }
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  rclcpp_action::ResultCode result_a = rclcpp_action::ResultCode::UNKNOWN;
  {
    std::vector<JointTrajectoryPoint> points(2);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.6);
    points[0].positions = {2.0, 3.0, 4.0};
    points[1].time_from_start = rclcpp::Duration::from_seconds(2.0);
    points[1].positions = {4.0, 5.0, 6.0};
    GoalOptions opts_a;
    opts_a.result_callback = [&result_a](const GoalHandle::WrappedResult & r)
    { result_a = r.code; };
    sendActionGoal(points, 1.0, opts_a);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  rclcpp_action::ResultCode result_b = rclcpp_action::ResultCode::UNKNOWN;
  {
    std::vector<JointTrajectoryPoint> points(1);
    points[0].time_from_start = rclcpp::Duration::from_seconds(0.4);
    points[0].positions = {7.0, 8.0, 9.0};
    control_msgs::action::FollowJointTrajectory_Goal goal_b;
    goal_b.goal_time_tolerance = rclcpp::Duration::from_seconds(1.0);
    goal_b.trajectory.joint_names = joint_names_;
    goal_b.trajectory.points = points;
    goal_b.trajectory.header.stamp =
      traj_controller_->get_node()->now() + rclcpp::Duration::from_seconds(1.0);
    GoalOptions opts_b;
    opts_b.result_callback = [&result_b](const GoalHandle::WrappedResult & r)
    { result_b = r.code; };
    action_client_->async_send_goal(goal_b, opts_b);
  }

  // sample while B is still executing: the prefix count is reset by the hold installed afterwards
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_GT(traj_controller_->get_blend_prefix_size(), 0u)
    << "the future-stamped goal took the legacy path, so this test does not cover the blend";

  controller_hw_thread_.join();

  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, result_a);
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, result_b);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_state_tolerances_fail)
{
  // set joint tolerance parameters
  const double state_tol = 0.0001;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint2.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint3.trajectory", state_tol)};

  // separate command from states -> immediate state tolerance fail
  bool separate_cmd_and_state_values = true;
  SetUpExecutor(params, separate_cmd_and_state_values);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point1.positions.resize(joint_names_.size());

    point1.positions = points_positions.at(0);
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(0.1);
    point2.positions.resize(joint_names_.size());

    point2.positions = points_positions.at(1);
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::PATH_TOLERANCE_VIOLATED,
    common_action_result_code_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the position (being the initial one)
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(INITIAL_POS_JOINTS);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_goal_tolerances_fail)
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

  // separate command from states -> goal won't never be reached
  bool separate_cmd_and_state_values = true;
  SetUpExecutor(params, separate_cmd_and_state_values);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal; one point only -> command is directly set to reach this goal (no interpolation)
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point.positions.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::GOAL_TOLERANCE_VIOLATED,
    common_action_result_code_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the position (being the initial one)
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(INITIAL_POS_JOINTS);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_no_time_from_start_state_tolerance_fail)
{
  // set joint tolerance parameters
  const double state_tol = 0.0001;
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint2.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint3.trajectory", state_tol)};

  // separate command from states -> goal won't never be reached
  bool separate_cmd_and_state_values = true;
  SetUpExecutor(params, separate_cmd_and_state_values);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point.positions.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::PATH_TOLERANCE_VIOLATED,
    common_action_result_code_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the position (being the initial one)
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(INITIAL_POS_JOINTS);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_cancel_hold_position)
{
  SetUpExecutor();
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    point.positions.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    points.push_back(point);

    control_msgs::action::FollowJointTrajectory_Goal goal_msg;
    goal_msg.goal_time_tolerance = rclcpp::Duration::from_seconds(2.0);
    goal_msg.trajectory.joint_names = joint_names_;
    goal_msg.trajectory.points = points;

    // send and wait for half a second before cancel
    gh_future = action_client_->async_send_goal(goal_msg, goal_options_);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const auto goal_handle = gh_future.get();
    action_client_->async_cancel_goal(goal_handle);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::CANCELED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

  std::vector<double> cancelled_position{
    pos_cmd_interfaces_[0]->get_optional().value(), pos_cmd_interfaces_[1]->get_optional().value(),
    pos_cmd_interfaces_[2]->get_optional().value()};

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position,
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(cancelled_position);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_cancel_decelerate_to_hold_position)
{
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", 10.0),
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};
  SetUpExecutor(params);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    point.positions.resize(joint_names_.size());
    point.velocities.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    // canceled trajectory should not end with these velocities
    point.velocities[0] = 4.0;
    point.velocities[1] = 5.0;
    point.velocities[2] = 6.0;
    points.push_back(point);

    control_msgs::action::FollowJointTrajectory_Goal goal_msg;
    goal_msg.goal_time_tolerance = rclcpp::Duration::from_seconds(2.0);
    goal_msg.trajectory.joint_names = joint_names_;
    goal_msg.trajectory.points = points;

    // send and wait for half a second before cancel
    gh_future = action_client_->async_send_goal(goal_msg, goal_options_);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const auto goal_handle = gh_future.get();
    action_client_->async_cancel_goal(goal_handle);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::CANCELED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

  // run update for long enough to allow the joints to come to a stop
  updateControllerAsync(rclcpp::Duration::from_seconds(0.5));
  std::vector<double> cancelled_position{
    pos_cmd_interfaces_[0]->get_optional().value(), pos_cmd_interfaces_[1]->get_optional().value(),
    pos_cmd_interfaces_[2]->get_optional().value()};

  if (traj_controller_->has_velocity_state_interface())
  {
    // we expect a non-trivial hold trajectory that ramps the velocity to zero
    expectCommandPoint(cancelled_position, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false);
  }
  else
  {
    // decelerate_to_hold_position requires velocity state so this should fall back to
    // set_hold_position i.e., active but trivial trajectory (one point only)
    expectCommandPoint(cancelled_position);
  }
}

TEST_P(TestTrajectoryActionsTestParameterized, test_cancel_decelerate_fallback)
{
  // parameter `constraints.jointX.max_deceleration_on_cancel` defaults to 0.0 which should
  // force the controller to fall back to set_hold_position
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.decelerate_on_cancel", true)};
  SetUpExecutor(params);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    point.positions.resize(joint_names_.size());
    point.velocities.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    // canceled trajectory should not end with these velocities
    point.velocities[0] = 4.0;
    point.velocities[1] = 5.0;
    point.velocities[2] = 6.0;
    points.push_back(point);

    control_msgs::action::FollowJointTrajectory_Goal goal_msg;
    goal_msg.goal_time_tolerance = rclcpp::Duration::from_seconds(2.0);
    goal_msg.trajectory.joint_names = joint_names_;
    goal_msg.trajectory.points = points;

    // send and wait for half a second before cancel
    gh_future = action_client_->async_send_goal(goal_msg, goal_options_);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const auto goal_handle = gh_future.get();
    action_client_->async_cancel_goal(goal_handle);
  }
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::CANCELED, common_resultcode_);
  EXPECT_EQ(
    control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL, common_action_result_code_);

  std::vector<double> cancelled_position{
    pos_cmd_interfaces_[0]->get_optional().value(), pos_cmd_interfaces_[1]->get_optional().value(),
    pos_cmd_interfaces_[2]->get_optional().value()};

  // We always expect a trivial trajectory because we fell back to set_hold_position
  // i.e., active but trivial trajectory (one point only)
  expectCommandPoint(cancelled_position);
}

TEST_P(TestTrajectoryActionsTestParameterized, test_cancel_holds_last_command_not_measured_state)
{
  if (
    std::find(command_interface_types_.begin(), command_interface_types_.end(), "position") ==
    command_interface_types_.end())
  {
    GTEST_SKIP() << "no position command interface in this parameterization";
  }

  SetUpExecutor({}, true);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    point.positions.resize(joint_names_.size());

    point.positions[0] = 4.0;
    point.positions[1] = 5.0;
    point.positions[2] = 6.0;
    points.push_back(point);

    control_msgs::action::FollowJointTrajectory_Goal goal_msg;
    goal_msg.goal_time_tolerance = rclcpp::Duration::from_seconds(2.0);
    goal_msg.trajectory.joint_names = joint_names_;
    goal_msg.trajectory.points = points;

    gh_future = action_client_->async_send_goal(goal_msg, goal_options_);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const auto goal_handle = gh_future.get();
    action_client_->async_cancel_goal(goal_handle);
  }
  controller_hw_thread_.join();

  EXPECT_EQ(rclcpp_action::ResultCode::CANCELED, common_resultcode_);

  for (size_t i = 0; i < 3; ++i)
  {
    const double commanded = pos_cmd_interfaces_[i]->get_optional().value();
    // the measured state never moved, so a measured-anchored hold would land exactly here
    EXPECT_GT(commanded, INITIAL_POS_JOINTS[i] + 0.1)
      << "joint " << i << " snapped back toward the measured state on cancel";
  }
}

TEST_F(TestTrajectoryActions, cancel_without_position_command_holds_measured_position)
{
  command_interface_types_ = {"velocity"};
  SetUpExecutor({}, true, 1.0);
  const auto goal_handle = SendGoalAndStartMoving();
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  ASSERT_EQ(
    std::future_status::ready,
    action_client_->async_cancel_goal(goal_handle).wait_for(std::chrono::seconds(1)));
  UpdateCycles(2);

  for (size_t i = 0; i < 3; ++i)
  {
    // the measured state never moved, so a hold there leaves no position error for the PID
    EXPECT_DOUBLE_EQ(0.0, vel_cmd_interfaces_[i]->get_optional().value()) << "joint " << i;
  }
}

TEST_F(TestTrajectoryActions, cancel_stop_starts_from_last_emitted_command)
{
  SetUpExecutor({}, true);
  const auto goal_handle = SendGoalAndStartMoving();
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  ASSERT_EQ(
    std::future_status::ready,
    action_client_->async_cancel_goal(goal_handle).wait_for(std::chrono::seconds(1)));
  const double command_at_cancel = pos_cmd_interfaces_[0]->get_optional().value();
  {
    // a contended trajectory buffer delays the stop by a cycle while the goal keeps commanding
    std::lock_guard lock(traj_controller_->get_new_trajectory_msg_mutex());
    std::async(std::launch::async, [this] { UpdateCycles(1); }).get();
  }
  std::vector<double> last_before_stop(3);
  for (size_t i = 0; i < 3; ++i)
  {
    last_before_stop[i] = pos_cmd_interfaces_[i]->get_optional().value();
  }
  ASSERT_GT(last_before_stop[0], command_at_cancel);

  UpdateCycles(1);

  for (size_t i = 0; i < 3; ++i)
  {
    EXPECT_DOUBLE_EQ(last_before_stop[i], pos_cmd_interfaces_[i]->get_optional().value())
      << "joint " << i;
  }
}

TEST_F(TestTrajectoryActions, cancel_stop_under_speed_scaling_decelerates_at_configured_rate)
{
  const double max_decel = 1.0;
  SetUpExecutor(
    {rclcpp::Parameter("constraints.joint1.max_deceleration_on_cancel", max_decel),
     rclcpp::Parameter("constraints.joint2.max_deceleration_on_cancel", max_decel),
     rclcpp::Parameter("constraints.joint3.max_deceleration_on_cancel", max_decel),
     rclcpp::Parameter("constraints.decelerate_on_cancel", true),
     rclcpp::Parameter("speed_scaling.initial_scaling_factor", 0.5)},
    true);
  const auto goal_handle = SendGoalAndStartMoving();
  ASSERT_TRUE(traj_controller_->has_nontrivial_traj());

  std::vector<double> commands;
  const auto record = [&]()
  {
    UpdateCycles(1);
    commands.push_back(pos_cmd_interfaces_[0]->get_optional().value());
  };
  record();
  record();
  ASSERT_EQ(
    std::future_status::ready,
    action_client_->async_cancel_goal(goal_handle).wait_for(std::chrono::seconds(1)));
  for (size_t k = 0; k < 80; ++k)
  {
    record();
  }

  const double dt = 0.01;
  double max_accel = 0.0;
  for (size_t k = 1; k + 1 < commands.size(); ++k)
  {
    max_accel = std::max(
      max_accel, std::abs(commands[k + 1] - 2.0 * commands[k] + commands[k - 1]) / (dt * dt));
  }
  EXPECT_LE(max_accel, max_decel + 1e-3);
  EXPECT_DOUBLE_EQ(commands[commands.size() - 2], commands.back()) << "the stop did not complete";
}

TEST_F(TestTrajectoryActions, goal_accepted_after_cancel_overrides_cancel_stop)
{
  SetUpExecutor();
  const auto cancelled_goal = SendGoalAndStartMoving();
  ASSERT_EQ(
    std::future_status::ready,
    action_client_->async_cancel_goal(cancelled_goal).wait_for(std::chrono::seconds(1)));

  SendGoalAndStartMoving();

  EXPECT_TRUE(traj_controller_->has_nontrivial_traj());
}

TEST_P(TestTrajectoryActionsTestParameterized, test_allow_nonzero_velocity_at_trajectory_end_true)
{
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("allow_nonzero_velocity_at_trajectory_end", true),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};
  SetUpExecutor(params);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal with nonzero last velocities
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point1.positions.resize(joint_names_.size());
    point1.velocities.resize(joint_names_.size());

    point1.positions[0] = 4.0;
    point1.positions[1] = 5.0;
    point1.positions[2] = 6.0;
    point1.velocities[0] = 4.0;
    point1.velocities[1] = 5.0;
    point1.velocities[2] = 6.0;
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(0.1);
    point2.positions.resize(joint_names_.size());
    point2.velocities.resize(joint_names_.size());

    point2.positions[0] = 7.0;
    point2.positions[1] = 8.0;
    point2.positions[2] = 9.0;
    point2.velocities[0] = 4.0;
    point2.velocities[1] = 5.0;
    point2.velocities[2] = 6.0;
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  // will be accepted despite nonzero last point
  EXPECT_TRUE(gh_future.get());
  if ((traj_controller_->has_effort_command_interface()) == false)
  {
    // can't succeed with effort cmd if
    EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
  }
}

TEST_P(TestTrajectoryActionsTestParameterized, test_allow_nonzero_velocity_at_trajectory_end_false)
{
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("allow_nonzero_velocity_at_trajectory_end", false),
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};
  SetUpExecutor(params);
  SetUpControllerHardware();

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal with nonzero last velocities
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point1.positions.resize(joint_names_.size());
    point1.velocities.resize(joint_names_.size());

    point1.positions[0] = 4.0;
    point1.positions[1] = 5.0;
    point1.positions[2] = 6.0;
    point1.velocities[0] = 4.0;
    point1.velocities[1] = 5.0;
    point1.velocities[2] = 6.0;
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(0.1);
    point2.positions.resize(joint_names_.size());
    point2.velocities.resize(joint_names_.size());

    point2.positions[0] = 7.0;
    point2.positions[1] = 8.0;
    point2.positions[2] = 9.0;
    point2.velocities[0] = 4.0;
    point2.velocities[1] = 5.0;
    point2.velocities[2] = 6.0;
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }
  controller_hw_thread_.join();

  EXPECT_FALSE(gh_future.get());

  // send goal with last velocity being zero
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point1;
    point1.time_from_start = rclcpp::Duration::from_seconds(0.0);
    point1.positions.resize(joint_names_.size());
    point1.velocities.resize(joint_names_.size());

    point1.positions[0] = 4.0;
    point1.positions[1] = 5.0;
    point1.positions[2] = 6.0;
    point1.velocities[0] = 4.0;
    point1.velocities[1] = 5.0;
    point1.velocities[2] = 6.0;
    points.push_back(point1);

    JointTrajectoryPoint point2;
    point2.time_from_start = rclcpp::Duration::from_seconds(0.1);
    point2.positions.resize(joint_names_.size());
    point2.velocities.resize(joint_names_.size());

    point2.positions[0] = 7.0;
    point2.positions[1] = 8.0;
    point2.positions[2] = 9.0;
    point2.velocities[0] = 0.0;
    point2.velocities[1] = 0.0;
    point2.velocities[2] = 0.0;
    points.push_back(point2);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }

  EXPECT_TRUE(gh_future.get());
}

TEST_P(TestTrajectoryActionsTestParameterized, deactivate_controller_aborts_action)
{
  // deactivate velocity tolerance
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.0)};
  SetUpExecutor(params, false, 1.0, 0.0);

  // We use our own hardware thread here, as we want to make sure the controller is deactivated
  auto controller_thread = std::thread(
    [&]()
    {
      // controller hardware cycle update loop
      auto clock = rclcpp::Clock(RCL_STEADY_TIME);
      auto now_time = clock.now();
      auto last_time = now_time;
      rclcpp::Duration wait = rclcpp::Duration::from_seconds(0.5);
      auto end_time = last_time + wait;
      while (now_time < end_time)
      {
        now_time = now_time + rclcpp::Duration::from_seconds(0.01);
        traj_controller_->update(now_time, now_time - last_time);
        last_time = now_time;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      RCLCPP_INFO(node_->get_logger(), "Controller hardware thread finished");
      EXPECT_TRUE(deactivate_succeeds(traj_controller_));
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    });

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<double> point_positions{1.0, 2.0, 3.0};
  {
    std::vector<JointTrajectoryPoint> points;
    JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(2.5);
    point.positions = point_positions;

    points.push_back(point);

    gh_future = sendActionGoal(points, 1.0, goal_options_);
  }

  controller_thread.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::ABORTED, common_resultcode_);

  auto state_ref = traj_controller_->get_state_reference();
  auto state = traj_controller_->get_state_feedback();

  // There will be no active trajectory upon deactivation, so we can't use the expectCommandPoint
  // method.
  if (traj_controller_->has_position_command_interface())
  {
    EXPECT_NEAR(
      state_ref.positions.at(0), pos_cmd_interfaces_[0]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      state_ref.positions.at(1), pos_cmd_interfaces_[1]->get_optional().value(), COMMON_THRESHOLD);
    EXPECT_NEAR(
      state_ref.positions.at(2), pos_cmd_interfaces_[2]->get_optional().value(), COMMON_THRESHOLD);
  }

  if (traj_controller_->has_velocity_command_interface())
  {
    EXPECT_EQ(0.0, vel_cmd_interfaces_[0]->get_optional().value());
    EXPECT_EQ(0.0, vel_cmd_interfaces_[1]->get_optional().value());
    EXPECT_EQ(0.0, vel_cmd_interfaces_[2]->get_optional().value());
  }

  if (traj_controller_->has_acceleration_command_interface())
  {
    EXPECT_EQ(0.0, acc_cmd_interfaces_[0]->get_optional().value());
    EXPECT_EQ(0.0, acc_cmd_interfaces_[1]->get_optional().value());
    EXPECT_EQ(0.0, acc_cmd_interfaces_[2]->get_optional().value());
  }

  if (traj_controller_->has_effort_command_interface())
  {
    EXPECT_EQ(0.0, eff_cmd_interfaces_[0]->get_optional().value());
    EXPECT_EQ(0.0, eff_cmd_interfaces_[1]->get_optional().value());
    EXPECT_EQ(0.0, eff_cmd_interfaces_[2]->get_optional().value());
  }
}

// position controllers
INSTANTIATE_TEST_SUITE_P(
  PositionTrajectoryControllersActions, TestTrajectoryActionsTestParameterized,
  ::testing::Values(
    std::make_tuple(std::vector<std::string>({"position"}), std::vector<std::string>({"position"})),
    std::make_tuple(
      std::vector<std::string>({"position"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// position_velocity controllers
INSTANTIATE_TEST_SUITE_P(
  PositionVelocityTrajectoryControllersActions, TestTrajectoryActionsTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}), std::vector<std::string>({"position"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}),
      std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"position", "velocity"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// only velocity controller
INSTANTIATE_TEST_SUITE_P(
  OnlyVelocityTrajectoryControllersAction, TestTrajectoryActionsTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"velocity"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"velocity"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// only effort controller
INSTANTIATE_TEST_SUITE_P(
  OnlyEffortTrajectoryControllers, TestTrajectoryActionsTestParameterized,
  ::testing::Values(
    std::make_tuple(
      std::vector<std::string>({"effort"}), std::vector<std::string>({"position", "velocity"})),
    std::make_tuple(
      std::vector<std::string>({"effort"}),
      std::vector<std::string>({"position", "velocity", "acceleration"}))));

// A goal belongs to the activation that accepted it. It used to stay without a result while the
// controller was inactive, and was then reported as reached although nothing had moved.
TEST_F(TestTrajectoryActions, goal_accepted_during_deactivation_is_aborted)
{
  SetUpExecutor({rclcpp::Parameter("constraints.joint1.goal", 0.01)});
  GoalHandle::SharedPtr goal_handle;
  {
    const LogHook hook("Accepted new action goal", [this]() { DeactivateTrajectoryController(); });
    goal_handle = SendOnePointGoal();
  }
  ASSERT_TRUE(goal_handle);
  const auto result = one_point_result_;
  EXPECT_EQ(result.wait_for(std::chrono::seconds(1)), std::future_status::ready);

  AssignInterfaces();
  ASSERT_TRUE(activate_succeeds(traj_controller_));
  UpdateCycles(100);
  EXPECT_EQ(GetCommandedPositions(), INITIAL_POS_JOINTS);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->error_code, FollowJointTrajectoryMsg::Result::INVALID_GOAL);

  // the next goal is executed
  goal_handle = SendOnePointGoal();
  ASSERT_TRUE(goal_handle);
  UpdateCycles(100);
  EXPECT_EQ(GetCommandedPositions(), one_point_goal_);
}

TEST_F(TestTrajectoryActions, goal_accepted_during_restart_is_aborted)
{
  SetUpExecutor();
  GoalHandle::SharedPtr goal_handle;
  {
    const LogHook hook(
      "Accepted new action goal",
      [this]()
      {
        DeactivateTrajectoryController();
        AssignInterfaces();
        EXPECT_TRUE(activate_succeeds(traj_controller_));
      });
    goal_handle = SendOnePointGoal();
  }
  ASSERT_TRUE(goal_handle);
  const auto result = one_point_result_;
  UpdateCycles(100);
  EXPECT_EQ(GetCommandedPositions(), INITIAL_POS_JOINTS);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(TestTrajectoryActions, goal_sent_before_deactivation_has_ended_is_rejected)
{
  SetUpExecutor();
  GoalHandle::SharedPtr goal_handle;
  bool sent = false;
  {
    // on_deactivate can't read the command of the first joint, and says so
    const std::scoped_lock lock(pos_cmd_interfaces_[0]->get_mutex());
    const LogHook hook(
      "Unable to retrieve joint position value",
      [&]()
      {
        goal_handle = SendOnePointGoal();
        sent = true;
      });
    DeactivateTrajectoryController();
  }
  EXPECT_TRUE(sent);
  EXPECT_FALSE(goal_handle);
}

TEST_P(TestTrajectoryActionsTestScalingFactor, test_scaling_execution_time_succeeds)
{
  double scaling_factor = GetParam();
  const double state_tol = 0.3;  // Since we use a common buffer for cmd and state in these tests,
  const double goal_tol = 1e-10;
  // the error will be whatever the command diff is.
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("open_loop_control", false),
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", scaling_factor),
    rclcpp::Parameter("constraints.joint1.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint2.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint3.trajectory", state_tol),
    rclcpp::Parameter("constraints.joint1.goal", goal_tol),
    rclcpp::Parameter("constraints.joint2.goal", goal_tol),
    rclcpp::Parameter("constraints.joint3.goal", goal_tol),
    // the test hw does not report velocity, so this constraint will not do anything
    rclcpp::Parameter("constraints.stopped_velocity_tolerance", 0.01),
  };
  SetUpExecutor({params}, false, 1.0, 0.0);
  SetUpControllerHardware();

  // defining points and times
  std::vector<double> points_times{0.1, 0.2};
  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};

  // add feedback
  goal_options_.feedback_callback =
    [&](
      rclcpp_action::ClientGoalHandle<FollowJointTrajectoryMsg>::SharedPtr,
      const std::shared_ptr<const FollowJointTrajectoryMsg::Feedback> feedback_msg)
  {
    size_t expected_index =
      get_index_from_time(rclcpp::Time(0, 0) + feedback_msg->desired.time_from_start, points_times);
    EXPECT_EQ(static_cast<int32_t>(expected_index), feedback_msg->index);

    auto time_diff_sec = [](const builtin_interfaces::msg::Duration & msg)
    { return static_cast<double>(msg.sec) + static_cast<double>(msg.nanosec) * 1e-9; };

    // Since we are summing up scaled periods, the scale of the period sum will not be the same
    // due to numerical errors.
    EXPECT_NEAR(
      time_diff_sec(feedback_msg->desired.time_from_start),
      time_diff_sec(feedback_msg->actual.time_from_start) * scaling_factor,
      1e-3 * time_diff_sec(feedback_msg->actual.time_from_start));
  };

  std::shared_future<typename GoalHandle::SharedPtr> gh_future;
  // send goal
  std::vector<JointTrajectoryPoint> points;
  JointTrajectoryPoint point1;
  point1.time_from_start = rclcpp::Duration::from_seconds(points_times.at(0));
  point1.positions.resize(joint_names_.size());

  point1.positions = points_positions.at(0);
  points.push_back(point1);

  JointTrajectoryPoint point2;
  point2.time_from_start = rclcpp::Duration::from_seconds(points_times.at(1));
  point2.positions.resize(joint_names_.size());

  point2.positions = points_positions.at(1);
  points.push_back(point2);

  gh_future = sendActionGoal(points, 0.1, goal_options_);
  controller_hw_thread_.join();

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);

  // run an update
  updateControllerAsync(rclcpp::Duration::from_seconds(0.01));

  // it should be holding the last position goal
  // i.e., active but trivial trajectory (one point only)
  // note: the action goal also is a trivial trajectory
  expectCommandPoint(points_positions[1]);

  // Run a second trajectory
  SetUpControllerHardware();
  gh_future = sendActionGoal(points, 1.0, goal_options_);
  std::cout << "Waiting for another trajectory to finish" << std::endl;
  controller_hw_thread_.join();
  std::cout << "trajectory_done" << std::endl;

  EXPECT_TRUE(gh_future.get());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, common_resultcode_);
}

TEST_P(TestTrajectoryActionsTestScalingFactor, test_scaling_sampling_is_correct)
{
  double scaling_factor = GetParam();
  std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("speed_scaling.initial_scaling_factor", scaling_factor),
    rclcpp::Parameter("constraints.joint1.goal", 1e-3),
    rclcpp::Parameter("constraints.joint2.goal", 1e-3),
    rclcpp::Parameter("constraints.joint3.goal", 1e-3),
    rclcpp::Parameter("constraints.goal_time", 0.1),
  };
  SetUpExecutor(params, true, 1.0, 0.0);
  // SetUpControllerHardware();

  std::vector<std::vector<double>> points_positions{{{4.0, 5.0, 6.0}}, {{7.0, 8.0, 9.0}}};
  std::vector<JointTrajectoryPoint> points;
  JointTrajectoryPoint point1;
  point1.time_from_start = rclcpp::Duration::from_seconds(0.1);
  point1.positions.resize(joint_names_.size());

  point1.positions = points_positions.at(0);
  points.push_back(point1);

  JointTrajectoryPoint point2;
  point2.time_from_start = rclcpp::Duration::from_seconds(0.2);
  point2.positions.resize(joint_names_.size());

  point2.positions = points_positions.at(1);
  points.push_back(point2);

  std::shared_future<typename GoalHandle::SharedPtr> gh_future =
    sendActionGoal(points, 1.0, goal_options_);
  // sometimes doesn't receive calls when we don't sleep
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  auto trajectory_msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
  trajectory_msg->joint_names = joint_names_;
  trajectory_msg->points = points;

  joint_trajectory_controller::Trajectory trajectory(trajectory_msg);

  auto clock = rclcpp::Clock(RCL_STEADY_TIME);
  rclcpp::Time sample_time = clock.now();
  rclcpp::Time scaled_sample_time = sample_time;
  const rclcpp::Duration controller_period =
    rclcpp::Duration::from_seconds(1.0 / traj_controller_->get_update_rate());

  trajectory_msgs::msg::JointTrajectoryPoint initial_pt;
  initial_pt.positions = INITIAL_POS_JOINTS;
  trajectory.set_point_before_trajectory_msg(sample_time, initial_pt, {false, false, false});

  const auto end_time = sample_time + points.back().time_from_start;

  // Stop earlier, as we will set the
  // final joint value once we reached the last segment. The assumption that the reference is the
  // same as the sampled scaled trajectory isn't true anymore
  while (scaled_sample_time + controller_period <= end_time)
  {
    traj_controller_->update(sample_time, controller_period);
    for (size_t i = 0; i < joint_state_pos_.size(); ++i)
    {
      joint_state_pos_[i] +=
        (pos_cmd_interfaces_[i]->get_optional().value() - joint_state_pos_[i]) * scaling_factor;
      std::ignore = pos_state_interfaces_[i]->set_value(joint_state_pos_[i]);
    }
    trajectory_msgs::msg::JointTrajectoryPoint sampled_point;
    joint_trajectory_controller::TrajectoryPointConstIter start_segment_itr, end_segment_itr;
    trajectory.sample(
      scaled_sample_time, joint_trajectory_controller::interpolation_methods::DEFAULT_INTERPOLATION,
      sampled_point, start_segment_itr, end_segment_itr);

    auto state_reference = traj_controller_->get_state_reference();

    EXPECT_EQ(sampled_point.positions, state_reference.positions);

    sample_time += controller_period;
    scaled_sample_time += controller_period * scaling_factor;
  }
}

INSTANTIATE_TEST_SUITE_P(
  ScaledJTCTests, TestTrajectoryActionsTestScalingFactor, ::testing::Values(0.25, 0.87, 1.0, 2.0));
