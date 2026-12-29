// Copyright 2025 ros2_control Development Team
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
//

#include "test_pid_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

class PidControllerDualInterfaceTest : public PidControllerFixture<TestablePidController>
{
public:
  void SetUp()
  {
    PidControllerFixture::SetUp();

    dof_names_ = {"joint1", "joint2"};

    // set up interfaces
    command_interface_ = "velocity";
    state_interfaces_ = {"position", "velocity"};
    dof_state_values_ = {
      get_joint1_state_position(), get_joint2_state_position(), get_joint1_state_velocity(),
      get_joint2_state_velocity()};
    dof_command_values_ = {0.0, 0.0};
  }

  double get_joint1_state_position() const { return 10.0; }
  double get_joint2_state_position() const { return 11.0; }
  double get_joint1_state_velocity() const { return 5.0; }
  double get_joint2_state_velocity() const { return 6.0; }

  double get_joint1_reference_position() const { return 15.0; }
  double get_joint2_reference_position() const { return 16.0; }
  double get_joint1_reference_velocity() const { return 6.0; }
  double get_joint2_reference_velocity() const { return 7.0; }
};

/**
 * @brief Test the feedforward gain with chained mode with two interfaces
 *  The second interface should be derivative of the first one
 */

TEST_F(PidControllerDualInterfaceTest, test_chained_feedforward_with_gain_dual_interface)
{
  SetUpController("test_pid_controller_with_feedforward_gain_dual_interface");
  ASSERT_TRUE(configure_succeeds(controller_));

  // check on interfaces & pid gain parameters
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].p, 0.5);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].i, 0.3);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].d, 0.4);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].feedforward_gain, 1.0);
  }

  ASSERT_EQ(controller_->params_.command_interface, command_interface_);
  EXPECT_THAT(
    controller_->params_.reference_and_state_interfaces,
    testing::ElementsAreArray(state_interfaces_));
  controller_->set_chained_mode(true);

  // activate controller
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // set up the reference interface,
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(
    get_joint1_reference_position()));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(
    get_joint2_reference_position()));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(
    get_joint1_reference_velocity()));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[3]->set_value(
    get_joint2_reference_velocity()));

  // run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check the commands
  const double joint1_expected_cmd = 8.90;
  const double joint2_expected_cmd = 9.90;
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), joint1_expected_cmd);
  ASSERT_EQ(controller_->command_interfaces_[1].get_optional().value(), joint2_expected_cmd);
}

TEST_F(PidControllerDualInterfaceTest, test_external_measured_states_empty_values_dot)
{
  // Do not loan hardware state interfaces, matching controller_manager when
  // state_interface_configuration() returns NONE.
  SetUpController("test_pid_controller_external_measured_states_dual_interface", false);

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(controller_->params_.use_external_measured_states);
  ASSERT_EQ(controller_->params_.reference_and_state_interfaces.size(), 2u);
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->state_interfaces_.empty());

  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(5.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[1]->set_value(6.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[2]->set_value(2.0));
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[3]->set_value(3.0));

  const auto node = controller_->get_node();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto measured_state_publisher = command_publisher_node_->create_publisher<ControllerCommandMsg>(
    "/test_pid_controller_external_measured_states_dual_interface/measured_state",
    rclcpp::SystemDefaultsQoS());

  auto publish_and_wait = [&](
                            const std::vector<double> & values,
                            const std::vector<double> & values_dot,
                            const auto & predicate)
  {
    ControllerCommandMsg msg;
    msg.dof_names = dof_names_;
    msg.values = values;
    msg.values_dot = values_dot;
    const auto until = node->get_clock()->now() + std::chrono::seconds(2);
    while (node->get_clock()->now() < until)
    {
      if (
        command_publisher_node_->count_subscribers(measured_state_publisher->get_topic_name()) > 0)
      {
        measured_state_publisher->publish(msg);
      }
      executor.spin_some();
      if (predicate(controller_->measured_state_.get()))
      {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  };

  // 1. Empty values_dot must be padded with NaN and fall back to error-only PID without OOB read.
  ASSERT_TRUE(
    publish_and_wait(
      {1.0, 2.0}, {},
      [](const ControllerCommandMsg & state)
      { return state.values == std::vector<double>({1.0, 2.0}); }));

  auto stored = controller_->measured_state_.get();
  ASSERT_EQ(stored.values_dot.size(), dof_names_.size());
  EXPECT_TRUE(
    std::all_of(
      stored.values_dot.begin(), stored.values_dot.end(), [](double v) { return std::isnan(v); }));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[0], 1.0);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[1], 2.0);
  EXPECT_TRUE(std::isnan(controller_->measured_state_values_[2]));
  EXPECT_TRUE(std::isnan(controller_->measured_state_values_[3]));
  EXPECT_TRUE(
    std::isnan(
      controller_->ordered_exported_state_interfaces_[2]->get_optional<double>().value_or(0.0)));
  EXPECT_TRUE(
    std::isnan(
      controller_->ordered_exported_state_interfaces_[3]->get_optional<double>().value_or(0.0)));

  // Error-only fallback: error = 4.0, error_dot = (4.0 - 0.0) / 0.01 = 400.0,
  // cmd = p * error + d * error_dot = 1.0 * 4.0 + 0.5 * 400.0 = 204.0.
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 204.0);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[1].get_optional().value(), 204.0);

  // 2. Valid finite values_dot uses the (error, error_dot) PID branch.
  ASSERT_TRUE(
    publish_and_wait(
      {1.0, 2.0}, {0.5, 1.0},
      [](const ControllerCommandMsg & state)
      { return state.values_dot == std::vector<double>({0.5, 1.0}); }));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[2], 0.5);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[3], 1.0);
  // joint1: 1.0 * 4.0 + 0.5 * (2.0 - 0.5) = 4.75
  // joint2: 1.0 * 4.0 + 0.5 * (3.0 - 1.0) = 5.0
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 4.75);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[1].get_optional().value(), 5.0);

  // 3. Non-empty wrong-length values_dot must still be rejected and preserve previous state.
  for (const auto & bad_values_dot :
       std::vector<std::vector<double>>{{9.0}, {9.0, 9.0, 9.0}})
  {
    ControllerCommandMsg invalid_msg;
    invalid_msg.dof_names = dof_names_;
    invalid_msg.values = {99.0, 99.0};
    invalid_msg.values_dot = bad_values_dot;
    for (int k = 0; k < 5; ++k)
    {
      measured_state_publisher->publish(invalid_msg);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    stored = controller_->measured_state_.get();
    EXPECT_EQ(stored.values, std::vector<double>({1.0, 2.0}));
    EXPECT_EQ(stored.values_dot, std::vector<double>({0.5, 1.0}));
  }

  // 4. Subsequent empty values_dot must overwrite prior finite derivatives with NaN.
  ASSERT_TRUE(
    publish_and_wait(
      {3.0, 4.0}, {},
      [](const ControllerCommandMsg & state)
      { return state.values == std::vector<double>({3.0, 4.0}); }));

  stored = controller_->measured_state_.get();
  ASSERT_EQ(stored.values_dot.size(), dof_names_.size());
  EXPECT_TRUE(
    std::all_of(
      stored.values_dot.begin(), stored.values_dot.end(), [](double v) { return std::isnan(v); }));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[0], 3.0);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[1], 4.0);
  EXPECT_TRUE(std::isnan(controller_->measured_state_values_[2]));
  EXPECT_TRUE(std::isnan(controller_->measured_state_values_[3]));
  // Error-only fallback: error = 2.0, prev_error = 4.0, error_dot = (2.0 - 4.0) / 0.01 = -200.0,
  // cmd = 1.0 * 2.0 + 0.5 * (-200.0) = -98.0.
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), -98.0);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[1].get_optional().value(), -98.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
