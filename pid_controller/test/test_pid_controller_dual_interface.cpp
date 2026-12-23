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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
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

  void activate_topic_mode()
  {
    SetUpController("test_pid_controller_with_feedforward_gain_dual_interface");
    ASSERT_TRUE(configure_succeeds(controller_));
    ASSERT_TRUE(activate_succeeds(controller_));
    ASSERT_FALSE(controller_->is_in_chained_mode());
  }

  void publish_named_reference(
    const std::vector<std::string> & names, const std::vector<double> & values,
    const std::vector<double> & values_dot)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(controller_->get_node()->get_node_base_interface());
    for (size_t attempt = 0;
      command_publisher_->get_subscription_count() == 0 && attempt < 100; ++attempt)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GT(command_publisher_->get_subscription_count(), 0u);

    ControllerCommandMsg msg;
    msg.dof_names = names;
    msg.values = values;
    msg.values_dot = values_dot;
    command_publisher_->publish(msg);
    controller_->wait_for_command(executor, std::chrono::milliseconds(100));
    ASSERT_EQ(
      controller_->update_reference_from_subscribers(
        rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }

  void activate_external_measured_state_mode()
  {
    SetUpController("test_pid_controller_external_measured_dual_interface");
    ASSERT_TRUE(configure_succeeds(controller_));
    ASSERT_TRUE(controller_->uses_external_measured_states());
    ASSERT_TRUE(activate_succeeds(controller_));
  }

  void publish_named_measured_state(
    const std::vector<std::string> & names, const std::vector<double> & values,
    const std::vector<double> & values_dot)
  {
    auto publisher = command_publisher_node_->create_publisher<ControllerCommandMsg>(
      "/test_pid_controller_external_measured_dual_interface/measured_state",
      rclcpp::SystemDefaultsQoS());
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(controller_->get_node()->get_node_base_interface());
    for (size_t attempt = 0; publisher->get_subscription_count() == 0 && attempt < 100; ++attempt)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GT(publisher->get_subscription_count(), 0u);

    ControllerCommandMsg msg;
    msg.dof_names = names;
    msg.values = values;
    msg.values_dot = values_dot;
    publisher->publish(msg);
    controller_->wait_for_command(executor, std::chrono::milliseconds(100));
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }
};

TEST_F(PidControllerDualInterfaceTest, topic_reference_configured_order_control)
{
  activate_topic_mode();
  publish_named_reference({"joint1", "joint2"}, {15.0, 16.0}, {6.0, 7.0});
  EXPECT_THAT(controller_->reference_values(), testing::ElementsAre(15.0, 16.0, 6.0, 7.0));
}

TEST_F(PidControllerDualInterfaceTest, topic_reference_permutation_preserves_name_value_mapping)
{
  activate_topic_mode();
  publish_named_reference({"joint2", "joint1"}, {16.0, 15.0}, {7.0, 6.0});
  EXPECT_THAT(controller_->reference_values(), testing::ElementsAre(15.0, 16.0, 6.0, 7.0));
}

TEST_F(PidControllerDualInterfaceTest, topic_reference_unknown_name_rejects_whole_message)
{
  activate_topic_mode();
  const auto before = controller_->reference_values();
  publish_named_reference({"joint1", "unknown"}, {15.0, 999.0}, {6.0, 999.0});
  EXPECT_THAT(controller_->reference_values(), testing::ElementsAreArray(before));
}

TEST_F(PidControllerDualInterfaceTest, topic_reference_duplicate_name_rejects_whole_message)
{
  activate_topic_mode();
  const auto before = controller_->reference_values();
  publish_named_reference({"joint1", "joint1"}, {15.0, 999.0}, {6.0, 999.0});
  EXPECT_THAT(controller_->reference_values(), testing::ElementsAreArray(before));
}

TEST_F(PidControllerDualInterfaceTest, ExternalMeasuredStatePreservesNameValueMapping)
{
  activate_external_measured_state_mode();
  publish_named_measured_state({"joint2", "joint1"}, {11.0, 10.0}, {6.0, 5.0});
  EXPECT_THAT(controller_->measured_state_values(), testing::ElementsAre(10.0, 11.0, 5.0, 6.0));
}

TEST_F(PidControllerDualInterfaceTest, ExternalMeasuredStateRejectsMissingName)
{
  activate_external_measured_state_mode();
  publish_named_measured_state({"joint1", "unknown"}, {10.0, 999.0}, {5.0, 999.0});
  for (const auto value : controller_->measured_state_values())
  {
    EXPECT_TRUE(std::isnan(value));
  }
}

TEST_F(PidControllerDualInterfaceTest, ExternalMeasuredStateAllowsMissingDerivativeValues)
{
  activate_external_measured_state_mode();
  publish_named_measured_state({"joint2", "joint1"}, {11.0, 10.0}, {});
  const auto state = controller_->measured_state_values();
  ASSERT_EQ(state.size(), 4u);
  EXPECT_DOUBLE_EQ(state[0], 10.0);
  EXPECT_DOUBLE_EQ(state[1], 11.0);
  EXPECT_TRUE(std::isnan(state[2]));
  EXPECT_TRUE(std::isnan(state[3]));
}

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

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
