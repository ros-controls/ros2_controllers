// Copyright (c) 2021, PickNik, Inc.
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
/// \authors: Jack Center, Denis Stogl

#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "gmock/gmock.h"

#include "test_multi_interface_forward_command_controller.hpp"

#include "forward_command_controller/multi_interface_forward_command_controller.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

using hardware_interface::LoanedCommandInterface;
using testing::IsEmpty;
using testing::SizeIs;

void MultiInterfaceForwardCommandControllerTest::SetUpTestCase() { rclcpp::init(0, nullptr); }

void MultiInterfaceForwardCommandControllerTest::TearDownTestCase() { rclcpp::shutdown(); }

void MultiInterfaceForwardCommandControllerTest::SetUp()
{
  // initialize controller
  controller_ = std::make_unique<FriendMultiInterfaceForwardCommandController>();

  joint_1_pos_cmd_ = std::make_shared<CommandInterface>(joint_name_, HW_IF_POSITION);
  std::ignore = joint_1_pos_cmd_->set_value(pos_cmd_);
  joint_1_vel_cmd_ = std::make_shared<CommandInterface>(joint_name_, HW_IF_VELOCITY);
  std::ignore = joint_1_vel_cmd_->set_value(vel_cmd_);
  joint_1_eff_cmd_ = std::make_shared<CommandInterface>(joint_name_, HW_IF_EFFORT);
  std::ignore = joint_1_eff_cmd_->set_value(eff_cmd_);
}

void MultiInterfaceForwardCommandControllerTest::TearDown() { controller_.reset(nullptr); }

void MultiInterfaceForwardCommandControllerTest::SetUpController(bool set_params_and_activate)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "multi_interface_forward_command_controller";
  params.robot_description = "";
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();
  const auto result = controller_->init(params);
  ASSERT_EQ(result, controller_interface::return_type::OK);

  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(joint_1_pos_cmd_, nullptr);
  command_ifs.emplace_back(joint_1_vel_cmd_, nullptr);
  command_ifs.emplace_back(joint_1_eff_cmd_, nullptr);
  controller_->assign_interfaces(std::move(command_ifs), {});
  executor.add_node(controller_->get_node()->get_node_base_interface());

  if (set_params_and_activate)
  {
    SetParametersAndActivateController();
  }
}

void MultiInterfaceForwardCommandControllerTest::SetParametersAndActivateController()
{
  controller_->get_node()->set_parameter({"joint", "joint1"});
  controller_->get_node()->set_parameter(
    {"interface_names", std::vector<std::string>{"position", "velocity", "effort"}});

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(MultiInterfaceForwardCommandControllerTest, JointsParameterNotSet)
{
  SetUpController();
  controller_->get_node()->set_parameter({"interface_names", std::vector<std::string>()});

  // configure failed, 'joint' parameter not set
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, InterfaceParameterNotSet)
{
  SetUpController();
  controller_->get_node()->set_parameter({"joint", ""});

  // configure failed, 'interface_names' parameter not set
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, JointsParameterIsEmpty)
{
  SetUpController();

  controller_->get_node()->set_parameter({"joint", ""});
  controller_->get_node()->set_parameter({"interface_names", std::vector<std::string>()});

  // configure failed, 'joint' is empty
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, InterfaceParameterEmpty)
{
  SetUpController();
  controller_->get_node()->set_parameter({"joint", "joint1"});
  controller_->get_node()->set_parameter({"interface_names", std::vector<std::string>()});

  // configure failed, 'interface_name' is empty
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, ConfigureParamsSuccess)
{
  SetUpController();

  controller_->get_node()->set_parameter({"joint", "joint1"});
  controller_->get_node()->set_parameter(
    {"interface_names", std::vector<std::string>{"position", "velocity", "effort"}});

  ASSERT_TRUE(configure_succeeds(controller_));

  // check interface configuration
  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(3lu));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, IsEmpty());
}

<<<<<<< HEAD
TEST_F(MultiInterfaceForwardCommandControllerTest, ActivateWithWrongJointsNamesFails)
{
  SetUpController();

  controller_->get_node()->set_parameter({"joint", "joint2"});
  controller_->get_node()->set_parameter(
    {"interface_names", std::vector<std::string>{"position", "velocity", "effort"}});

  // activate failed, 'joint2' is not a valid joint name for the hardware
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, ActivateWithWrongInterfaceNameFails)
{
  SetUpController();

  controller_->get_node()->set_parameter({"joint", "joint1"});
  controller_->get_node()->set_parameter(
    {"interface_names", std::vector<std::string>{"position", "velocity", "acceleration"}});

  // activate failed, 'acceleration' is not a registered interface for `joint1`
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
=======
TEST_F(MultiInterfaceForwardCommandControllerTest, ConfigureCleanupConfigureSameInterfaces)
{
  SetUpController(
    false, {rclcpp::Parameter("joint", "joint1"),
            rclcpp::Parameter(
              "interface_names", std::vector<std::string>{"position", "velocity", "effort"})});

  ASSERT_TRUE(configure_succeeds(controller_));
  const auto cmd_if_names = controller_->command_interface_configuration().names;
  ASSERT_THAT(cmd_if_names, SizeIs(3lu));

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->command_interface_configuration().names, cmd_if_names);
>>>>>>> f68c20d ([MultiInterfaceForwardCommandController] Clear command interfaces on configure (#2839))
}

TEST_F(MultiInterfaceForwardCommandControllerTest, ActivateSuccess)
{
  SetUpController(true);

  // check joint commands are the default ones
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 1.1);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 2.1);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 3.1);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, CommandSuccessTest)
{
  SetUpController(true);

  // send command
  forward_command_controller::CmdType command;
  command.data = {10.0, 20.0, 30.0};
  controller_->rt_command_.set(command);

  // update successful, command received
  ASSERT_EQ(
    controller_->update(rclcpp::Time(100000000), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check command in handle was set
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 10.0);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 20.0);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 30.0);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, NoCommandCheckTest)
{
  SetUpController(true);

  // update successful, no command received yet
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check joint commands are still the default ones
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 1.1);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 2.1);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 3.1);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, WrongCommandCheckTest)
{
  SetUpController(true);

  // send command with wrong number of joints
  forward_command_controller::CmdType command;
  command.data = {10.0, 20.0};
  controller_->rt_command_.set(command);

  // update failed, command size does not match number of joints
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::ERROR);

  // check joint commands are still the default ones
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 1.1);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 2.1);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 3.1);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, CommandCallbackTest)
{
  SetUpController(true);

  // send a new command
  rclcpp::Node test_node("test_node");
  auto command_pub = test_node.create_publisher<std_msgs::msg::Float64MultiArray>(
    std::string(controller_->get_node()->get_name()) + "/commands", rclcpp::SystemDefaultsQoS());
  std_msgs::msg::Float64MultiArray command_msg;
  command_msg.data = {10.0, 20.0, 30.0};
  command_pub->publish(command_msg);

  // wait for command message to be passed
  const auto timeout = std::chrono::milliseconds{10};
  const auto until = controller_->get_node()->get_clock()->now() + timeout;
  while (controller_->get_node()->get_clock()->now() < until)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::microseconds(10));
  }

  // update successful
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check command in handle was set
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 10.0);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 20.0);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 30.0);
}

TEST_F(MultiInterfaceForwardCommandControllerTest, ActivateDeactivateCommandsResetSuccess)
{
  SetUpController(true);

  // check interface configuration
  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(3lu));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, IsEmpty());
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::NONE);

  // send command
  forward_command_controller::CmdType command;
  command.data = {10.0, 20.0, 30.0};
  controller_->rt_command_.set(command);

  // update successful, command received
  ASSERT_EQ(
    controller_->update(rclcpp::Time(100000000), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check command in handle was set
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 10.0);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 20.0);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 30.0);

  ASSERT_TRUE(deactivate_succeeds(controller_));

  // check interface configuration
  cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_THAT(cmd_if_conf.names, SizeIs(3lu));
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  state_if_conf = controller_->state_interface_configuration();
  ASSERT_THAT(state_if_conf.names, IsEmpty());
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::NONE);

  // command ptr should be reset after deactivation - same check as in `update`
  auto cmd = controller_->rt_command_.get();
  ASSERT_THAT(
    cmd.data,
    ::testing::Each(::testing::NanSensitiveDoubleEq(std::numeric_limits<double>::quiet_NaN())));

  // Controller is inactive but let's put some data into buffer (simulate callback when inactive)
  command.data = {5.5, 6.6, 7.7};
  controller_->rt_command_.set(command);

  // command ptr should be available and message should be there - same check as in `update`
  cmd = controller_->rt_command_.get();
  ASSERT_THAT(
    cmd.data,
    ::testing::Each(
      ::testing::Not(::testing::NanSensitiveDoubleEq(std::numeric_limits<double>::quiet_NaN()))));

  // Now activate again
  ASSERT_TRUE(activate_succeeds(controller_));

  // command ptr should be reset after activation - same check as in `update`
  cmd = controller_->rt_command_.get();
  ASSERT_THAT(
    cmd.data,
    ::testing::Each(::testing::NanSensitiveDoubleEq(std::numeric_limits<double>::quiet_NaN())));

  // update successful
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // values should not change
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 10.0);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 20.0);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 30.0);

  // set commands again
  controller_->rt_command_.set(command);

  // update successful
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check command in handle was set
  ASSERT_EQ(joint_1_pos_cmd_->get_optional().value(), 5.5);
  ASSERT_EQ(joint_1_vel_cmd_->get_optional().value(), 6.6);
  ASSERT_EQ(joint_1_eff_cmd_->get_optional().value(), 7.7);
}
