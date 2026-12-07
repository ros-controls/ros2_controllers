// Copyright (c) 2025, b»robotized by Stogl Robotics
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

#ifndef GPIO_TOOL_CONTROLLER__TEST_GPIO_TOOL_CONTROLLER_HPP_
#define GPIO_TOOL_CONTROLLER__TEST_GPIO_TOOL_CONTROLLER_HPP_

#include <gmock/gmock.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/executor.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include "control_msgs/msg/gpio_tool_transition.hpp"
#include "controller_interface/controller_interface_params.hpp"
#include "gpio_controllers/gpio_tool_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace
{
constexpr auto NODE_SUCCESS = controller_interface::CallbackReturn::SUCCESS;
constexpr auto NODE_ERROR = controller_interface::CallbackReturn::ERROR;
constexpr auto NODE_FAILURE = controller_interface::CallbackReturn::FAILURE;
using GPIOToolTransition = control_msgs::msg::GPIOToolTransition;
using gpio_tool_controller::ToolAction;
}  // namespace

// subclassing and friending so we can access member variables
class TestableGpioToolController : public gpio_tool_controller::GpioToolController
{
  FRIEND_TEST(GpioToolControllerTest, AllParamsSetSuccess);
  FRIEND_TEST(GpioToolControllerTest, AllParamNotSetFailure);

public:
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override
  {
    auto ret = gpio_tool_controller::GpioToolController::on_configure(previous_state);
    return ret;
  }

  // --- State machine control helpers ---

  void start_disengaging()
  {
    set_tool_state(ToolAction::DISENGAGING, GPIOToolTransition::SET_BEFORE_COMMAND);
    transition_time_updated_.store(false);
  }

  void start_engaging()
  {
    set_tool_state(ToolAction::ENGAGING, GPIOToolTransition::SET_BEFORE_COMMAND);
    transition_time_updated_.store(false);
  }

  void start_reconfiguring(const std::string & config_name)
  {
    target_configuration_.set(config_name);
    set_tool_state(ToolAction::RECONFIGURING, GPIOToolTransition::SET_BEFORE_COMMAND);
    transition_time_updated_.store(false);
  }

  // --- State machine introspection helpers ---

  ToolAction get_current_action() const { return tool_action(); }

  uint8_t get_current_transition() const { return tool_transition(); }

  std::string get_current_state() const { return current_state_.get(); }

  std::string get_current_configuration() const { return current_configuration_.get(); }

  // --- Service / action request helpers (expose protected methods for testing) ---

  EngagingSrvType::Response call_process_tool_action_request(
    const ToolAction & action, const std::string & name)
  {
    return process_tool_action_request(action, name);
  }

  EngagingSrvType::Response call_process_reconfigure_request(const std::string & config_name)
  {
    return process_reconfigure_request(config_name);
  }

  // --- State forcing helpers for CANCELING / HALTED tests ---

  void force_canceling() { set_tool_state(ToolAction::CANCELING, tool_transition()); }

  void force_halted() { set_tool_state(tool_action(), GPIOToolTransition::HALTED); }

  void trigger_reset_halted() { reset_halted_.store(true); }

  // --- Raw packed (action, transition) access, for testing compare-and-swap ---

  uint16_t get_packed_state() const { return tool_state_.load(); }

  void set_state(ToolAction action, uint8_t transition) { set_tool_state(action, transition); }

  // Moves the pair from `expected` to (new_action, new_transition) via compare_exchange.
  bool try_advance(uint16_t & expected, ToolAction new_action, uint8_t new_transition)
  {
    const uint16_t desired =
      static_cast<uint16_t>((static_cast<uint16_t>(new_action) << 8) | new_transition);
    return tool_state_.compare_exchange_strong(expected, desired);
  }

  // --- Steps of one update() cycle, for testing requests that arrive during update() ---

  void start_update_cycle() { cycle_state_ = tool_state_.load(); }

  void call_check_tool_state(const rclcpp::Time & time) { check_tool_state(time); }

  // --- Inspection helpers ---

  const std::vector<double> & get_joint_states_values() const { return joint_states_values_; }

  const std::vector<std::string> & get_joint_state_names() const { return joint_state_msg_.name; }

  const DynInterfaceMsg & get_interface_msg() const { return interface_msg_; }

  bool has_action_server() const { return engaging_action_server_ != nullptr; }
  bool has_config_action_server() const { return config_action_server_ != nullptr; }
  bool has_disengaged_service() const { return disengaged_service_ != nullptr; }
  bool has_engaged_service() const { return engaged_service_ != nullptr; }
  bool has_reconfigure_service() const { return reconfigure_tool_service_ != nullptr; }
  bool has_reset_service() const { return reset_service_ != nullptr; }
};

// We are using template class here for easier reuse of Fixture in specializations of controllers
template <typename CtrlType>
class GpioToolControllerFixture : public ::testing::Test
{
public:
  static void SetUpTestCase() {}

  void SetUp()
  {
    // initialize controller
    controller_ = std::make_unique<CtrlType>();
  }

  static void TearDownTestCase() {}

  void TearDown() { controller_.reset(nullptr); }

public:
  void SetUpController(
    const std::string controller_name = "test_gpio_tool_controller",
    const std::vector<rclcpp::Parameter> & parameters = {})
  {
    RCLCPP_INFO(rclcpp::get_logger("GpioToolControllerTest"), "initializing controller");
    auto node_options = controller_->define_custom_node_options();
    node_options.parameter_overrides(parameters);

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = controller_name;
    params.node_options = node_options;

    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);
    RCLCPP_INFO(rclcpp::get_logger("GpioToolControllerTest"), "initialized successfully");
  }

  // Drives the real LifecycleNode state machine, like the controller_manager does.
  // Every test configures, cleans up and configures again, like an unload/load in the controller
  // manager. The second configure must give the same data as the first one.
  controller_interface::CallbackReturn ConfigureController()
  {
    if (controller_->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      return controller_interface::CallbackReturn::FAILURE;
    }
    const auto first = ConfiguredData();
    ExpectNoDuplicates(first);

    if (
      controller_->get_node()->cleanup().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
    {
      ADD_FAILURE() << "Cleanup of the controller failed.";
      return controller_interface::CallbackReturn::FAILURE;
    }
    if (controller_->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      ADD_FAILURE() << "Second configure after cleanup failed.";
      return controller_interface::CallbackReturn::FAILURE;
    }
    const auto second = ConfiguredData();
    ExpectNoDuplicates(second);
    EXPECT_EQ(first, second);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  // Sorted names that on_configure() fills: command and state interfaces, published joint names,
  // and interface names of the dynamic_interfaces message.
  std::vector<std::vector<std::string>> ConfiguredData() const
  {
    std::vector<std::vector<std::string>> data = {
      controller_->command_interface_configuration().names,
      controller_->state_interface_configuration().names, controller_->get_joint_state_names(),
      controller_->get_interface_msg().commands.interface_names,
      controller_->get_interface_msg().states.interface_names};
    // The order of the interfaces is not defined, the published joint order is.
    for (size_t i = 0; i < data.size(); ++i)
    {
      if (i != 2)
      {
        std::sort(data[i].begin(), data[i].end());
      }
    }
    return data;
  }

  static void ExpectNoDuplicates(const std::vector<std::vector<std::string>> & data)
  {
    for (auto names : data)
    {
      std::sort(names.begin(), names.end());
      EXPECT_EQ(std::adjacent_find(names.begin(), names.end()), names.end())
        << "Duplicated name after configure.";
    }
  }

  controller_interface::CallbackReturn CleanupController()
  {
    return controller_->get_node()->cleanup().id() ==
               lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED
             ? controller_interface::CallbackReturn::SUCCESS
             : controller_interface::CallbackReturn::FAILURE;
  }

  controller_interface::CallbackReturn ActivateController()
  {
    auto cb_return = controller_interface::CallbackReturn::ERROR;
    controller_->get_node()->activate(cb_return);
    return cb_return;
  }

  controller_interface::CallbackReturn DeactivateController()
  {
    auto cb_return = controller_interface::CallbackReturn::ERROR;
    controller_->get_node()->deactivate(cb_return);
    return cb_return;
  }

  void setup_parameters()
  {
    controller_->get_node()->set_parameter({"use_action", true});
    controller_->get_node()->set_parameter({"timeout", 5.0});
    controller_->get_node()->set_parameter({"tolerance", 0.00001});
    controller_->get_node()->set_parameter(
      {"engaged_joints", std::vector<std::string>{"gripper_clamp_jaw"}});

    // Disengaged state
    controller_->get_node()->set_parameter({"disengaged.name", std::string("open")});
    controller_->get_node()->set_parameter({"disengaged.joint_states", std::vector<double>{0.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_before_command.interfaces",
       std::vector<std::string>{"Release_Break_valve", "Release_Something"}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_before_command.values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_before_state.interfaces", std::vector<std::string>{"Break_Engaged"}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_before_state.values", std::vector<double>{0.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.command.interfaces", std::vector<std::string>{"Open_valve", "Close_valve"}});
    controller_->get_node()->set_parameter(
      {"disengaged.command.values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.state.interfaces", std::vector<std::string>{"Opened_signal", "Closed_signal"}});
    controller_->get_node()->set_parameter(
      {"disengaged.state.values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_after_command.interfaces",
       std::vector<std::string>{"Release_Break_valve", "Release_Something"}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_after_command.values", std::vector<double>{0.0, 1.0}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_after_state.interfaces", std::vector<std::string>{"Break_Engaged"}});
    controller_->get_node()->set_parameter(
      {"disengaged.set_after_state.values", std::vector<double>{1.0}});

    // Possible engaged states
    controller_->get_node()->set_parameter(
      {"possible_engaged_states", std::vector<std::string>{"close_empty", "close_full"}});

    // Engaged state
    controller_->get_node()->set_parameter(
      {"engaged.set_before_command.interfaces",
       std::vector<std::string>{"Release_Break_valve", "Release_Something"}});
    controller_->get_node()->set_parameter(
      {"engaged.set_before_command.values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"engaged.set_before_state.interfaces", std::vector<std::string>{"Break_Engaged"}});
    controller_->get_node()->set_parameter(
      {"engaged.set_before_state.values", std::vector<double>{0.0}});
    controller_->get_node()->set_parameter(
      {"engaged.command.interfaces", std::vector<std::string>{"Close_valve", "Open_valve"}});
    controller_->get_node()->set_parameter(
      {"engaged.command.values", std::vector<double>{1.0, 0.0}});

    // Engaged states: close_empty
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.joint_states", std::vector<double>{0.16}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.interfaces",
       std::vector<std::string>{"Closed_signal", "Part_Grasped_signal"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.set_after_command_interfaces",
       std::vector<std::string>{"Release_Something", "Release_Break_valve"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.set_after_command_values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.set_after_state_interfaces",
       std::vector<std::string>{"Break_Engaged"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_empty.set_after_state_values", std::vector<double>{1.0}});

    // Engaged states: close_full
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.joint_states", std::vector<double>{0.08}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.interfaces",
       std::vector<std::string>{"Closed_signal", "Part_Grasped_signal"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.values", std::vector<double>{0.0, 1.0}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.set_after_command_interfaces",
       std::vector<std::string>{"Release_Something", "Release_Break_valve"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.set_after_command_values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.set_after_state_interfaces",
       std::vector<std::string>{"Break_Engaged"}});
    controller_->get_node()->set_parameter(
      {"engaged.states.close_full.set_after_state_values", std::vector<double>{1.0}});

    // Configurations (disabled in base setup)
    controller_->get_node()->set_parameter({"configurations", std::vector<std::string>{}});
    controller_->get_node()->set_parameter({"configuration_joints", std::vector<std::string>{}});

    // Tool specific sensors
    controller_->get_node()->set_parameter({"tool_specific_sensors", std::vector<std::string>{}});
  }

  // Extended setup that enables reconfiguration with narrow/wide object configs
  void setup_parameters_with_config()
  {
    setup_parameters();
    controller_->get_node()->set_parameter(
      {"configurations", std::vector<std::string>{"narrow_objects", "wide_objects"}});
    controller_->get_node()->set_parameter(
      {"configuration_joints", std::vector<std::string>{"gripper_distance_joint"}});

    controller_->get_node()->set_parameter(
      {"configuration_setup.narrow_objects.joint_states", std::vector<double>{0.1}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.narrow_objects.command_interfaces",
       std::vector<std::string>{"Narrow_Configuration_Cmd", "Wide_Configuration_Cmd"}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.narrow_objects.command_values", std::vector<double>{1.0, 0.0}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.narrow_objects.state_interfaces",
       std::vector<std::string>{"Narrow_Configuration_Signal", "Wide_Configuration_Signal"}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.narrow_objects.state_values", std::vector<double>{1.0, 0.0}});

    controller_->get_node()->set_parameter(
      {"configuration_setup.wide_objects.joint_states", std::vector<double>{0.2}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.wide_objects.command_interfaces",
       std::vector<std::string>{"Narrow_Configuration_Cmd", "Wide_Configuration_Cmd"}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.wide_objects.command_values", std::vector<double>{0.0, 1.0}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.wide_objects.state_interfaces",
       std::vector<std::string>{"Narrow_Configuration_Signal", "Wide_Configuration_Signal"}});
    controller_->get_node()->set_parameter(
      {"configuration_setup.wide_objects.state_values", std::vector<double>{0.0, 1.0}});
  }

  // Query the controller for its interface names (post-configure) and assign mock interfaces.
  // The controller uses index-based access, so interfaces must be given in the same order
  // as command_interface_configuration() / state_interface_configuration() return them.
  void SetupInterfaces()
  {
    auto cmd_cfg = controller_->command_interface_configuration();
    auto state_cfg = controller_->state_interface_configuration();

    // A new configure gives new interfaces: start from empty lists.
    cmd_iface_ptrs_.clear();
    state_iface_ptrs_.clear();
    cmd_name_to_index_.clear();
    state_name_to_index_.clear();

    for (size_t i = 0; i < cmd_cfg.names.size(); ++i)
    {
      cmd_name_to_index_[cmd_cfg.names[i]] = i;
    }
    for (size_t i = 0; i < state_cfg.names.size(); ++i)
    {
      state_name_to_index_[state_cfg.names[i]] = i;
    }

    std::vector<hardware_interface::LoanedCommandInterface> cmd_loaned;
    std::vector<hardware_interface::LoanedStateInterface> state_loaned;

    for (const auto & name : cmd_cfg.names)
    {
      cmd_iface_ptrs_.push_back(
        std::make_shared<hardware_interface::CommandInterface>(make_description(name)));
      std::ignore = cmd_iface_ptrs_.back()->set_value(0.0);
      cmd_loaned.emplace_back(cmd_iface_ptrs_.back(), nullptr);
    }
    for (const auto & name : state_cfg.names)
    {
      state_iface_ptrs_.push_back(
        std::make_shared<hardware_interface::StateInterface>(make_description(name)));
      std::ignore = state_iface_ptrs_.back()->set_value(0.0);
      state_loaned.emplace_back(state_iface_ptrs_.back(), nullptr);
    }

    controller_->assign_interfaces(std::move(cmd_loaned), std::move(state_loaned));
  }

  // Splits "prefix/interface" into the description of a double interface.
  static hardware_interface::InterfaceDescription make_description(const std::string & name)
  {
    const auto slash = name.rfind('/');
    hardware_interface::InterfaceInfo info;
    info.name = (slash == std::string::npos) ? name : name.substr(slash + 1);
    info.data_type = "double";
    return hardware_interface::InterfaceDescription(
      (slash == std::string::npos) ? "" : name.substr(0, slash), info);
  }

  // Set the state interface values that identify a known tool state so that on_activate()
  // can determine the current state without going to CANCELING.
  void SetInitialHardwareState(const std::string & state_name)
  {
    // Reset everything to zero first
    for (const auto & state_iface : state_iface_ptrs_)
    {
      std::ignore = state_iface->set_value(0.0);
    }

    if (state_name == "open")
    {
      SetStateValue("Opened_signal", 1.0);
      // Closed_signal stays 0.0, Break_Engaged stays 0.0
    }
    else if (state_name == "close_empty")
    {
      SetStateValue("Closed_signal", 1.0);
      // Part_Grasped_signal stays 0.0
    }
    else if (state_name == "close_full")
    {
      // Closed_signal stays 0.0
      SetStateValue("Part_Grasped_signal", 1.0);
    }
    else if (state_name == "narrow_objects")
    {
      // For config-enabled fixture
      SetStateValue("Opened_signal", 1.0);
      SetStateValue("Narrow_Configuration_Signal", 1.0);
    }
    else if (state_name == "wide_objects")
    {
      SetStateValue("Opened_signal", 1.0);
      SetStateValue("Wide_Configuration_Signal", 1.0);
    }
  }

  // --- Value access helpers ---

  double GetCmdValue(const std::string & name) const
  {
    return cmd_iface_ptrs_.at(cmd_name_to_index_.at(name))->get_optional<double>().value();
  }

  void SetStateValue(const std::string & name, double value)
  {
    std::ignore = state_iface_ptrs_.at(state_name_to_index_.at(name))->set_value(value);
  }

  double GetStateValue(const std::string & name) const
  {
    return state_iface_ptrs_.at(state_name_to_index_.at(name))->get_optional<double>().value();
  }

  controller_interface::return_type UpdateController(double time_seconds = 0.0)
  {
    return controller_->update(
      rclcpp::Time(static_cast<int64_t>(time_seconds * 1e9), RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(0.01));
  }

public:
  const std::vector<std::string> possible_engaged_states = {"close_empty", "close_full"};

  // Test related parameters
  std::unique_ptr<TestableGpioToolController> controller_;

  // Mock interfaces – must outlive both the loaned interfaces and all update() calls
  std::unordered_map<std::string, size_t> cmd_name_to_index_;
  std::unordered_map<std::string, size_t> state_name_to_index_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_iface_ptrs_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_iface_ptrs_;
};

class GpioToolControllerTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerOpenTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerCloseTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerRequestTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerReconfigureTest
: public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerLifecycleTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerCancelingTest : public GpioToolControllerFixture<TestableGpioToolController>
{
};

class GpioToolControllerServiceModeTest
: public GpioToolControllerFixture<TestableGpioToolController>
{
};

#endif  // GPIO_TOOL_CONTROLLER__TEST_GPIO_TOOL_CONTROLLER_HPP_
