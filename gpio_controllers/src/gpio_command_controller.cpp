// Copyright 2022 ICUBE Laboratory, University of Strasbourg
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

#include "gpio_controllers/gpio_command_controller.hpp"

#include <algorithm>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/component_parser.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"

namespace
{  // utility
template <typename T>
void print_interface(const rclcpp::Logger & logger, const T & command_interfaces)
{
  for (const auto & [interface_name, value] : command_interfaces)
  {
    RCLCPP_ERROR(logger, "Got %s", interface_name.c_str());
  }
}

// called from RT control loop
void reset_controller_reference_msg(
  gpio_controllers::CmdType & msg, const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  msg.header.stamp = node->now();
  msg.interface_groups.clear();
  msg.interface_values.clear();
}

std::vector<hardware_interface::ComponentInfo> extract_gpios_from_hardware_info(
  const std::vector<hardware_interface::HardwareInfo> & hardware_infos)
{
  std::vector<hardware_interface::ComponentInfo> result;
  for (const auto & hardware_info : hardware_infos)
  {
    std::copy(
      hardware_info.gpios.begin(), hardware_info.gpios.end(), std::back_insert_iterator(result));
  }
  return result;
}

void merge_gpio_commands(
  gpio_controllers::CmdType & current_cmd, const gpio_controllers::CmdType & new_cmd)
{
  current_cmd.header = new_cmd.header;
  for (std::size_t new_group_idx = 0; new_group_idx < new_cmd.interface_groups.size();
       ++new_group_idx)
  {
    const auto & group_name = new_cmd.interface_groups[new_group_idx];
    const auto & new_interface_values = new_cmd.interface_values[new_group_idx];

    auto group_it = std::find(
      current_cmd.interface_groups.begin(), current_cmd.interface_groups.end(), group_name);

    if (group_it == current_cmd.interface_groups.end())
    {
      current_cmd.interface_groups.push_back(group_name);
      current_cmd.interface_values.push_back(new_interface_values);
    }
    else
    {
      auto group_idx = std::distance(current_cmd.interface_groups.begin(), group_it);
      auto & current_interface_values = current_cmd.interface_values[group_idx];

      for (std::size_t new_iface_idx = 0;
           new_iface_idx < new_interface_values.interface_names.size(); ++new_iface_idx)
      {
        const auto & iface_name = new_interface_values.interface_names[new_iface_idx];
        const auto iface_val = new_interface_values.values[new_iface_idx];

        auto iface_it = std::find(
          current_interface_values.interface_names.begin(),
          current_interface_values.interface_names.end(), iface_name);

        if (iface_it == current_interface_values.interface_names.end())
        {
          current_interface_values.interface_names.push_back(iface_name);
          current_interface_values.values.push_back(iface_val);
        }
        else
        {
          auto iface_idx =
            std::distance(current_interface_values.interface_names.begin(), iface_it);
          current_interface_values.values[iface_idx] = iface_val;
        }
      }
    }
  }
}
}  // namespace

namespace gpio_controllers
{

GpioCommandController::GpioCommandController() : controller_interface::ControllerInterface() {}

CallbackReturn GpioCommandController::on_init()
try
{
  param_listener_ = std::make_shared<gpio_command_controller_parameters::ParamListener>(get_node());
  params_ = param_listener_->get_params();
  return CallbackReturn::SUCCESS;
}
catch (const std::exception & e)
{
  fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
  return CallbackReturn::ERROR;
}

bool GpioCommandController::validate_gpio_commands(const CmdType & new_cmd) const
{
  if (new_cmd.interface_groups.size() != new_cmd.interface_values.size())
  {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *(get_node()->get_clock()), 1000,
      "Ignoring command message: interface_groups size (%zu) does not match interface_values "
      "size (%zu).",
      new_cmd.interface_groups.size(), new_cmd.interface_values.size());
    return false;
  }

  for (std::size_t group_idx = 0; group_idx < new_cmd.interface_groups.size(); ++group_idx)
  {
    const auto & group_name = new_cmd.interface_groups[group_idx];
    const auto & iv = new_cmd.interface_values[group_idx];

    if (iv.interface_names.size() != iv.values.size())
    {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *(get_node()->get_clock()), 1000,
        "Ignoring command message: for group '%s', interface_names size (%zu) does not match "
        "values size (%zu).",
        group_name.c_str(), iv.interface_names.size(), iv.values.size());
      return false;
    }

    if (
      params_.command_interfaces.gpios_map.find(group_name) ==
      params_.command_interfaces.gpios_map.cend())
    {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *(get_node()->get_clock()), 1000,
        "Ignoring command message: unknown GPIO command group '%s'.", group_name.c_str());
      return false;
    }

    for (const auto & iface_name : iv.interface_names)
    {
      const std::string full_name = group_name + '/' + iface_name;
      if (
        std::find(command_interface_types_.cbegin(), command_interface_types_.cend(), full_name) ==
        command_interface_types_.cend())
      {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *(get_node()->get_clock()), 1000,
          "Ignoring command message: unknown command interface '%s'.", full_name.c_str());
        return false;
      }
    }
  }

  return true;
}

CallbackReturn GpioCommandController::on_configure(const rclcpp_lifecycle::State &)
try
{
  if (!update_dynamic_map_parameters())
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  store_command_interface_types();
  store_state_interface_types();

  if (command_interface_types_.empty() && state_interface_types_.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "No command or state interfaces are configured");
    return CallbackReturn::ERROR;
  }

  if (!command_interface_types_.empty())
  {
    gpios_command_subscriber_ = get_node()->create_subscription<CmdType>(
      "~/commands", rclcpp::SystemDefaultsQoS(),
      [this](const CmdType::ConstSharedPtr msg)
      {
        if (!validate_gpio_commands(*msg))
        {
          return;
        }
        rt_command_.set([msg](CmdType & current_cmd) { merge_gpio_commands(current_cmd, *msg); });
      });
  }

  gpio_state_publisher_ =
    get_node()->create_publisher<StateType>("~/gpio_states", rclcpp::SystemDefaultsQoS());

  realtime_gpio_state_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<StateType>>(gpio_state_publisher_);
  RCLCPP_INFO(get_node()->get_logger(), "configure successful");
  return CallbackReturn::SUCCESS;
}
catch (const std::exception & e)
{
  fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
  return CallbackReturn::ERROR;
}

controller_interface::InterfaceConfiguration
GpioCommandController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  command_interfaces_config.names = command_interface_types_;

  return command_interfaces_config;
}

controller_interface::InterfaceConfiguration GpioCommandController::state_interface_configuration()
  const
{
  controller_interface::InterfaceConfiguration state_interfaces_config;
  state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_interfaces_config.names = state_interface_types_;

  return state_interfaces_config;
}

CallbackReturn GpioCommandController::on_activate(const rclcpp_lifecycle::State &)
{
  command_interfaces_map_ =
    create_map_of_references_to_interfaces(command_interface_types_, command_interfaces_);
  state_interfaces_map_ =
    create_map_of_references_to_interfaces(state_interface_types_, state_interfaces_);
  if (
    !check_if_configured_interfaces_matches_received(
      command_interface_types_, command_interfaces_map_) ||
    !check_if_configured_interfaces_matches_received(state_interface_types_, state_interfaces_map_))
  {
    return CallbackReturn::ERROR;
  }

  initialize_gpio_state_msg();
  // Set default value in command
  reset_controller_reference_msg(gpio_commands_, get_node());
  rt_command_.try_set(gpio_commands_);
  RCLCPP_INFO(get_node()->get_logger(), "activate successful");
  return CallbackReturn::SUCCESS;
}

CallbackReturn GpioCommandController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Set default value in command
  reset_controller_reference_msg(gpio_commands_, get_node());
  rt_command_.try_set(gpio_commands_);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type GpioCommandController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  update_gpios_states();
  return update_gpios_commands();
}

bool GpioCommandController::update_dynamic_map_parameters()
{
  auto logger = get_node()->get_logger();
  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();
  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();
  return true;
}

void GpioCommandController::store_command_interface_types()
{
  command_interface_types_.clear();
  for (const auto & [gpio_name, interfaces] : params_.command_interfaces.gpios_map)
  {
    std::transform(
      interfaces.interfaces.cbegin(), interfaces.interfaces.cend(),
      std::back_inserter(command_interface_types_),
      [&](const auto & interface_name) { return gpio_name + "/" + interface_name; });
  }
}

bool GpioCommandController::should_broadcast_all_interfaces_of_configured_gpios() const
{
  auto are_interfaces_empty = [](const auto & interfaces)
  { return interfaces.second.interfaces.empty(); };
  return std::all_of(
    params_.state_interfaces.gpios_map.cbegin(), params_.state_interfaces.gpios_map.cend(),
    are_interfaces_empty);
}

std::vector<hardware_interface::ComponentInfo> GpioCommandController::get_gpios_from_urdf() const
try
{
  return extract_gpios_from_hardware_info(
    hardware_interface::parse_control_resources_from_urdf(get_robot_description()));
}
catch (const std::exception & e)
{
  fprintf(stderr, "Exception thrown during extracting gpios info from urdf %s \n", e.what());
  return {};
}

void GpioCommandController::set_all_state_interfaces_of_configured_gpios()
{
  const auto gpios{get_gpios_from_urdf()};
  for (const auto & gpio_name : params_.gpios)
  {
    for (const auto & gpio : gpios)
    {
      if (gpio_name == gpio.name)
      {
        std::transform(
          gpio.state_interfaces.begin(), gpio.state_interfaces.end(),
          std::back_insert_iterator(state_interface_types_),
          [&gpio_name](const auto & interface_name)
          { return gpio_name + '/' + interface_name.name; });
      }
    }
  }
}

void GpioCommandController::store_state_interface_types()
{
  state_interface_types_.clear();
  if (should_broadcast_all_interfaces_of_configured_gpios())
  {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "State interfaces are not configured. All available interfaces of configured GPIOs will be "
      "broadcasted.");
    set_all_state_interfaces_of_configured_gpios();
    return;
  }

  for (const auto & [gpio_name, interfaces] : params_.state_interfaces.gpios_map)
  {
    std::transform(
      interfaces.interfaces.cbegin(), interfaces.interfaces.cend(),
      std::back_inserter(state_interface_types_),
      [&](const auto & interface_name) { return gpio_name + "/" + interface_name; });
  }
}

void GpioCommandController::initialize_gpio_state_msg()
{
  gpio_state_msg_.header.stamp = get_node()->now();
  gpio_state_msg_.interface_groups.resize(params_.gpios.size());
  gpio_state_msg_.interface_values.resize(params_.gpios.size());

  for (std::size_t gpio_index = 0; gpio_index < params_.gpios.size(); ++gpio_index)
  {
    const auto gpio_name = params_.gpios[gpio_index];
    gpio_state_msg_.interface_groups[gpio_index] = gpio_name;
    gpio_state_msg_.interface_values[gpio_index].interface_names =
      get_gpios_state_interfaces_names(gpio_name);
    gpio_state_msg_.interface_values[gpio_index].values = std::vector<double>(
      gpio_state_msg_.interface_values[gpio_index].interface_names.size(),
      std::numeric_limits<double>::quiet_NaN());
  }
}

InterfacesNames GpioCommandController::get_gpios_state_interfaces_names(
  const std::string & gpio_name) const
{
  InterfacesNames result;
  for (const auto & interface_name : state_interface_types_)
  {
    const auto it = state_interfaces_map_.find(interface_name);
    if (it != state_interfaces_map_.cend() && it->second.get().get_prefix_name() == gpio_name)
    {
      result.emplace_back(it->second.get().get_interface_name());
    }
  }
  return result;
}

template <typename T>
std::unordered_map<std::string, std::reference_wrapper<T>>
GpioCommandController::create_map_of_references_to_interfaces(
  const InterfacesNames & interfaces_from_params, std::vector<T> & configured_interfaces)
{
  std::unordered_map<std::string, std::reference_wrapper<T>> map;
  for (const auto & interface_name : interfaces_from_params)
  {
    auto interface = std::find_if(
      configured_interfaces.begin(), configured_interfaces.end(),
      [&](const auto & configured_interface)
      {
        const auto full_name_interface_name = configured_interface.get_name();
        return full_name_interface_name == interface_name;
      });
    if (interface != configured_interfaces.end())
    {
      map.emplace(interface_name, std::ref(*interface));
    }
  }
  return map;
}

template <typename T>
bool GpioCommandController::check_if_configured_interfaces_matches_received(
  const InterfacesNames & interfaces_from_params, const T & configured_interfaces)
{
  if (!(configured_interfaces.size() == interfaces_from_params.size()))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Expected %zu interfaces, got %zu", interfaces_from_params.size(),
      configured_interfaces.size());
    for (const auto & interface : interfaces_from_params)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected %s", interface.c_str());
    }
    print_interface(get_node()->get_logger(), configured_interfaces);
    return false;
  }
  return true;
}

controller_interface::return_type GpioCommandController::update_gpios_commands()
{
  auto gpio_commands_op = rt_command_.try_get();
  if (gpio_commands_op.has_value())
  {
    gpio_commands_ = gpio_commands_op.value();
  }
  if (gpio_commands_.interface_groups.empty() || gpio_commands_.interface_values.empty())
  {
    // no command received yet
    return controller_interface::return_type::OK;
  }

  for (std::size_t gpio_index = 0; gpio_index < gpio_commands_.interface_groups.size();
       ++gpio_index)
  {
    const auto & gpio_name = gpio_commands_.interface_groups[gpio_index];
    if (
      gpio_commands_.interface_values[gpio_index].values.size() !=
      gpio_commands_.interface_values[gpio_index].interface_names.size())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "For gpio %s interfaces_names do not match values",
        gpio_name.c_str());
      return controller_interface::return_type::ERROR;
    }
    for (std::size_t command_interface_index = 0;
         command_interface_index < gpio_commands_.interface_values[gpio_index].values.size();
         ++command_interface_index)
    {
      apply_command(gpio_commands_, gpio_index, command_interface_index);
    }
  }
  return controller_interface::return_type::OK;
}

void GpioCommandController::apply_command(
  const CmdType & gpio_commands, std::size_t gpio_index, std::size_t command_interface_index) const
{
  const auto full_command_interface_name =
    gpio_commands.interface_groups[gpio_index] + '/' +
    gpio_commands.interface_values[gpio_index].interface_names[command_interface_index];

  const auto & command_value =
    gpio_commands.interface_values[gpio_index].values[command_interface_index];

  try
  {
    if (!command_interfaces_map_.at(full_command_interface_name).get().set_value(command_value))
    {
      RCLCPP_WARN(
        get_node()->get_logger(), "Unable to set the command for interface '%s' with value '%f'.",
        full_command_interface_name.c_str(), command_value);
    }
  }
  catch (const std::exception & e)
  {
    fprintf(
      stderr, "Exception thrown during applying command stage of %s with message: %s \n",
      full_command_interface_name.c_str(), e.what());
  }
}

void GpioCommandController::update_gpios_states()
{
  if (!realtime_gpio_state_publisher_)
  {
    return;
  }

  gpio_state_msg_.header.stamp = get_node()->now();
  for (std::size_t gpio_index = 0; gpio_index < gpio_state_msg_.interface_groups.size();
       ++gpio_index)
  {
    for (std::size_t interface_index = 0;
         interface_index < gpio_state_msg_.interface_values[gpio_index].interface_names.size();
         ++interface_index)
    {
      apply_state_value(gpio_state_msg_, gpio_index, interface_index);
    }
  }
  realtime_gpio_state_publisher_->try_publish(gpio_state_msg_);
}

void GpioCommandController::apply_state_value(
  StateType & state_msg, std::size_t gpio_index, std::size_t interface_index) const
{
  const auto interface_name =
    state_msg.interface_groups[gpio_index] + '/' +
    state_msg.interface_values[gpio_index].interface_names[interface_index];
  try
  {
    auto state_msg_interface_value_op =
      state_interfaces_map_.at(interface_name).get().get_optional();

    if (!state_msg_interface_value_op.has_value())
    {
      RCLCPP_DEBUG(
        get_node()->get_logger(), "Unable to retrieve the data from state: %s \n",
        interface_name.c_str());
    }
    else
    {
      state_msg.interface_values[gpio_index].values[interface_index] =
        state_msg_interface_value_op.value();
    }
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during reading state of: %s \n", interface_name.c_str());
  }
}

}  // namespace gpio_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  gpio_controllers::GpioCommandController, controller_interface::ControllerInterface)
