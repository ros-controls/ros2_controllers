// Copyright 2025 ros2_control PMC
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

#include "test_chained_filter.hpp"

#include <gmock/gmock.h>

#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"

#include "chained_filter_controller/chained_filter.hpp"

using chained_filter_controller::ChainedFilter;
using testing::SizeIs;

using hardware_interface::LoanedStateInterface;

void ChainedFilterTest::SetUpTestCase() { /*rclcpp::init(0, nullptr);*/ }

void ChainedFilterTest::TearDownTestCase() { /*rclcpp::shutdown(); */ }

void ChainedFilterTest::SetUp()
{
  // initialize controller
  controller_ = std::make_unique<ChainedFilter>();

  joint_1_pos_ = std::make_shared<StateInterface>(joint_names_[0], HW_IF_POSITION);
  std::ignore = joint_1_pos_->set_value(joint_states_[0]);
}

void ChainedFilterTest::TearDown() { controller_.reset(nullptr); }

void ChainedFilterTest::SetUpController(
  const std::string node_name, const std::vector<rclcpp::Parameter> & parameters)
{
  auto node_options = controller_->define_custom_node_options();
  node_options.parameter_overrides(parameters);

  controller_interface::ControllerInterfaceParams params;
  params.controller_name = node_name;
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = node_options;
  const auto result = controller_->init(params);
  ASSERT_EQ(result, controller_interface::return_type::OK);

  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(joint_1_pos_);
  controller_->assign_interfaces({}, std::move(state_ifs));
  executor.add_node(controller_->get_node()->get_node_base_interface());
}

TEST_F(ChainedFilterTest, InitReturnsSuccess) { SetUpController(); }

TEST_F(ChainedFilterTest, InitFailureWithNoParams)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_chained_filter_no_params";
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();
  const auto result = controller_->init(params);
  EXPECT_EQ(result, controller_interface::return_type::ERROR);
}

TEST_F(ChainedFilterTest, ConfigureFailureWithWrongInterfaceSizes)
{
  SetUpController(
    "test_chained_filter",
    {rclcpp::Parameter("input_interfaces", std::vector<std::string>{"wheel_left/position"}),
     rclcpp::Parameter(
       "output_interfaces",
       std::vector<std::string>{"wheel_left/filtered_position", "extra_interface"})});

  ASSERT_FALSE(configure_succeeds(controller_));
}

TEST_F(ChainedFilterTest, ActivateReturnsSuccessWithoutError)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_FALSE(controller_->is_in_chained_mode())
    << "No controller is claiming the reference interfaces (it has none).";
}

TEST_F(ChainedFilterTest, state_interface_configuration_succeeds_when_wheels_are_specified)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, SizeIs(1u));
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(0u));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::NONE);

  auto state_if_exported_conf = controller_->export_state_interfaces();
  ASSERT_THAT(state_if_exported_conf, SizeIs(1u));
  EXPECT_EQ(
    state_if_exported_conf[0]->get_name(), "test_chained_filter/wheel_left/filtered_position");
  EXPECT_EQ(state_if_exported_conf[0]->get_interface_name(), "filtered_position");
  EXPECT_EQ(state_if_exported_conf[0]->get_prefix_name(), "test_chained_filter/wheel_left");
}

TEST_F(ChainedFilterTest, ConfigureCleanupConfigureSameInterfaces)
{
  SetUpController();

  const auto exported_names = [this]()
  {
    std::vector<std::string> names;
    for (const auto & itf : controller_->export_state_interfaces())
    {
      names.push_back(itf->get_name());
    }
    return names;
  };

  ASSERT_TRUE(configure_succeeds(controller_));
  const auto cmd_if_names = controller_->command_interface_configuration().names;
  const auto state_if_names = controller_->state_interface_configuration().names;
  const auto exported_if_names = exported_names();
  ASSERT_FALSE(state_if_names.empty());
  ASSERT_FALSE(exported_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(controller_->state_interface_configuration().names, state_if_names);
  EXPECT_EQ(exported_names(), exported_if_names);
}

TEST_F(ChainedFilterTest, UpdateFilter)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  // export_state_interfaces must be called to populate ordered_exported_state_interfaces_
  auto state_if_exported_conf = controller_->export_state_interfaces();
  ASSERT_THAT(state_if_exported_conf, SizeIs(1u));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update_and_write_commands(rclcpp::Time(), rclcpp::Duration::from_seconds(0.1)),
    controller_interface::return_type::OK);
  // input state interface should not change
  EXPECT_EQ(joint_1_pos_->get_optional().value(), joint_states_[0]);
  // output should be the same
  EXPECT_EQ(state_if_exported_conf[0]->get_optional().value(), joint_states_[0]);

  ASSERT_TRUE(joint_1_pos_->set_value(2.0));
  ASSERT_EQ(
    controller_->update_and_write_commands(rclcpp::Time(), rclcpp::Duration::from_seconds(0.1)),
    controller_interface::return_type::OK);
  // input and output should have changed
  EXPECT_EQ(joint_1_pos_->get_optional().value(), 2.0);
  EXPECT_EQ(state_if_exported_conf[0]->get_optional().value(), 1.55);
  ASSERT_EQ(
    controller_->update_and_write_commands(rclcpp::Time(), rclcpp::Duration::from_seconds(0.1)),
    controller_interface::return_type::OK);
  // output should have reached steady state (mean filter)
  EXPECT_EQ(state_if_exported_conf[0]->get_optional().value(), 2.0);
}

TEST_F(ChainedFilterTest, DeactivateSucceeds)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(ChainedFilterTest, CleanupSucceeds)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
}

TEST_F(ChainedFilterTest, ShutdownSucceeds)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(shutdown_succeeds(controller_));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
