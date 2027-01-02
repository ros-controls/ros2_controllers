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
//
// Authors: Daniel Azanov, Dr. Denis
//

#include "test_pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/version.h"

class PidControllerTest : public PidControllerFixture<TestablePidController>
{
};

TEST_F(PidControllerTest, all_parameters_set_configure_success)
{
  SetUpController();

  ASSERT_TRUE(controller_->params_.dof_names.empty());
  ASSERT_TRUE(controller_->params_.reference_and_state_dof_names.empty());
  ASSERT_TRUE(controller_->params_.command_interface.empty());
  ASSERT_TRUE(controller_->params_.reference_and_state_interfaces.empty());
  ASSERT_FALSE(controller_->params_.use_external_measured_states);

  ASSERT_TRUE(configure_succeeds(controller_));

  ASSERT_THAT(controller_->params_.dof_names, testing::ElementsAreArray(dof_names_));
  ASSERT_TRUE(controller_->params_.reference_and_state_dof_names.empty());
  ASSERT_THAT(controller_->reference_and_state_dof_names_, testing::ElementsAreArray(dof_names_));
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].p, 1.0);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].i, 2.0);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].d, 3.0);
    ASSERT_FALSE(controller_->params_.gains.dof_names_map[dof_name].antiwindup);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].u_clamp_max, 5.0);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].u_clamp_min, -5.0);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].feedforward_gain, 0.0);
  }
  ASSERT_EQ(controller_->params_.command_interface, command_interface_);
  EXPECT_THAT(
    controller_->params_.reference_and_state_interfaces,
    testing::ElementsAreArray(state_interfaces_));
  ASSERT_FALSE(controller_->params_.use_external_measured_states);
}

TEST_F(PidControllerTest, check_exported_interfaces)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto cmd_if_conf = controller_->command_interface_configuration();
  ASSERT_EQ(cmd_if_conf.names.size(), dof_command_values_.size());
  for (size_t i = 0; i < cmd_if_conf.names.size(); ++i)
  {
    EXPECT_EQ(cmd_if_conf.names[i], dof_names_[i] + "/" + command_interface_);
  }
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_if_conf = controller_->state_interface_configuration();
  ASSERT_EQ(state_if_conf.names.size(), dof_state_values_.size());
  size_t si_index = 0;
  for (const auto & interface : state_interfaces_)
  {
    for (const auto & dof_name : dof_names_)
    {
      EXPECT_EQ(state_if_conf.names[si_index], dof_name + "/" + interface);
      ++si_index;
    }
  }
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  // check ref itfs
  auto ref_if_conf = controller_->export_reference_interfaces();
  ASSERT_EQ(ref_if_conf.size(), dof_state_values_.size());
  size_t ri_index = 0;
  for (const auto & interface : state_interfaces_)
  {
    for (const auto & dof_name : dof_names_)
    {
      const std::string ref_itf_name =
        std::string(controller_->get_node()->get_name()) + "/" + dof_name + "/" + interface;
      EXPECT_EQ(ref_if_conf[ri_index]->get_name(), ref_itf_name);
      EXPECT_EQ(
        ref_if_conf[ri_index]->get_prefix_name(),
        std::string(controller_->get_node()->get_name()) + "/" + dof_name);
      EXPECT_EQ(ref_if_conf[ri_index]->get_interface_name(), interface);
      ++ri_index;
    }
  }

  // check exported state interfaces
  auto state_ifs = controller_->export_state_interfaces();
  ASSERT_EQ(state_ifs.size(), dof_state_values_.size());
  size_t s_index = 0;
  for (const auto & interface : state_interfaces_)
  {
    for (const auto & dof_name : dof_names_)
    {
      const std::string state_itf_name =
        std::string(controller_->get_node()->get_name()) + "/" + dof_name + "/" + interface;
      EXPECT_EQ(state_ifs[s_index]->get_name(), state_itf_name);
      EXPECT_EQ(
        state_ifs[s_index]->get_prefix_name(),
        std::string(controller_->get_node()->get_name()) + "/" + dof_name);
      EXPECT_EQ(state_ifs[s_index]->get_interface_name(), interface);
      ++s_index;
    }
  }
}

TEST_F(PidControllerTest, configure_cleanup_configure_same_interfaces)
{
  SetUpController();

  const auto exported_names = [this]()
  {
    std::vector<std::string> names;
    for (const auto & itf : controller_->export_reference_interfaces())
    {
      names.push_back(itf->get_name());
    }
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
  ASSERT_FALSE(cmd_if_names.empty());
  ASSERT_FALSE(state_if_names.empty());
  ASSERT_FALSE(exported_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(controller_->state_interface_configuration().names, state_if_names);
  EXPECT_EQ(exported_names(), exported_if_names);
}

TEST_F(PidControllerTest, activate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // check that the message is reset
  auto msg = controller_->input_ref_.get();
  EXPECT_EQ(msg.values.size(), dof_names_.size());
  for (const auto & cmd : msg.values)
  {
    EXPECT_TRUE(std::isnan(cmd));
  }
  EXPECT_EQ(msg.values_dot.size(), dof_names_.size());
  for (const auto & cmd : msg.values_dot)
  {
    EXPECT_TRUE(std::isnan(cmd));
  }

  // With set_current_state_as_first_setpoint=true (default), reference interfaces are initialized
  // to the current state values on activation
  EXPECT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());
  for (auto i = 0u; i < dof_state_values_.size(); i++)
  {
    EXPECT_EQ(
      controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value_or(
        std::numeric_limits<double>::quiet_NaN()),
      dof_state_values_[i]);
  }
}

TEST_F(PidControllerTest, update_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(PidControllerTest, deactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(PidControllerTest, reset_commands_at_deactivation)
{
  SetUpController("test_pid_controller_reset_commands_at_deactivation");

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(controller_->params_.reset_commands_at_deactivation);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), dof_command_values_[0]);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  EXPECT_EQ(controller_->command_interfaces_[0].get_optional().value(), 0.0);
}

TEST_F(PidControllerTest, do_not_reset_commands_at_deactivation)
{
  SetUpController("test_pid_controller_do_not_reset_commands_at_deactivation");

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_FALSE(controller_->params_.reset_commands_at_deactivation);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), dof_command_values_[0]);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  EXPECT_EQ(controller_->command_interfaces_[0].get_optional().value(), dof_command_values_[0]);
}

TEST_F(PidControllerTest, reactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  // With set_current_state_as_first_setpoint=true (default), reference interfaces are set to
  // current state values (dof_state_values_[0] = 1.1) on each activation
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->ordered_exported_reference_interfaces_[0]->get_optional<double>().value_or(
      std::numeric_limits<double>::quiet_NaN()),
    dof_state_values_[0]);
  ASSERT_TRUE(std::isnan(controller_->measured_state_values_[0]));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), 101.101);
  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_EQ(
    controller_->ordered_exported_reference_interfaces_[0]->get_optional<double>().value_or(
      std::numeric_limits<double>::quiet_NaN()),
    dof_state_values_[0]);
  ASSERT_TRUE(std::isnan(controller_->measured_state_values_[0]));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), 101.101);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->ordered_exported_reference_interfaces_[0]->get_optional<double>().value_or(
      std::numeric_limits<double>::quiet_NaN()),
    dof_state_values_[0]);
  ASSERT_TRUE(std::isnan(controller_->measured_state_values_[0]));
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), 101.101);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(PidControllerTest, test_feedforward_mode_service)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  // initially set to OFF
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // should stay false
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // set to true
  ASSERT_NO_THROW(call_service(true, executor));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);

  // set back to false
  ASSERT_NO_THROW(call_service(false, executor));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
}

TEST_F(PidControllerTest, test_feedforward_mode_parameter)
{
  SetUpController();

  // Check updating mode during on_configure

  // initially set to OFF
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // Reconfigure after setting parameter to true
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_TRUE(controller_->get_node()->set_parameter({"enable_feedforward", true}).successful);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);
  ASSERT_TRUE(cleanup_succeeds(controller_));
  EXPECT_TRUE(controller_->get_node()->set_parameter({"enable_feedforward", false}).successful);

  // initially set to ON
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // Check updating mode during update_and_write_commands
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // Switch to ON
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
  EXPECT_TRUE(controller_->get_node()->set_parameter({"enable_feedforward", true}).successful);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);

  // Switch to OFF
  EXPECT_TRUE(controller_->get_node()->set_parameter({"enable_feedforward", false}).successful);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
}

/**
 * @brief Check the update logic in non chained mode with feedforward OFF
 *
 */

TEST_F(PidControllerTest, test_update_logic_feedforward_off)
{
  SetUpController("test_pid_controller_unlimited");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());
  EXPECT_TRUE(std::isnan(controller_->input_ref_.get().values[0]));
  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isfinite(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  controller_->set_reference(dof_command_values_);

  for (size_t i = 0; i < dof_command_values_.size(); ++i)
  {
    EXPECT_FALSE(std::isnan(controller_->input_ref_.get().values[i]));
    EXPECT_EQ(controller_->input_ref_.get().values[i], dof_command_values_[i]);
    EXPECT_TRUE(
      std::isfinite(
        controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value_or(
          std::numeric_limits<double>::quiet_NaN())));
  }

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_.size(),
    dof_names_.size() * state_interfaces_.size());
  EXPECT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());
  for (size_t i = 0; i < dof_command_values_.size(); ++i)
  {
    EXPECT_TRUE(std::isnan(controller_->input_ref_.get().values[i]));
  }
  // check the command value
  // ref = 101.101, state = 1.1, ds = 0.01
  // error = ref - state = 100.001, error_dot = error/ds = 10000.1,
  // p_term = 100.001 * 1, i_term = 0.0 at first update call, d_term = error/ds = 10000.1 * 3
  // feedforward ON, feedforward_gain = 0
  // -> cmd = p_term + i_term + d_term + feedforward_gain * ref = 30100.3 + 0 * 101.101 = 30102.3
  const double expected_command_value = 30100.301000;

  double actual_value =
    std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
  EXPECT_NEAR(actual_value, expected_command_value, 1e-5);
}

/**
 * @brief Check the update logic in non chained mode with feedforward ON and feedforward gain is 0
 *
 */

TEST_F(PidControllerTest, test_update_logic_feedforward_on_with_zero_feedforward_gain)
{
  SetUpController("test_pid_controller_unlimited");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());
  EXPECT_TRUE(std::isnan(controller_->input_ref_.get().values[0]));
  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    EXPECT_TRUE(
      std::isfinite(
        interface->get_optional<double>().value_or(std::numeric_limits<double>::quiet_NaN())));
  }

  controller_->set_reference(dof_command_values_);

  controller_->get_node()->set_parameter(rclcpp::Parameter("enable_feedforward", true));
  controller_->feedforward_mode_enabled_.writeFromNonRT(true);
  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);

  for (size_t i = 0; i < dof_command_values_.size(); ++i)
  {
    EXPECT_FALSE(std::isnan(controller_->input_ref_.get().values[i]));
    EXPECT_EQ(controller_->input_ref_.get().values[i], dof_command_values_[i]);
    EXPECT_TRUE(
      std::isfinite(
        controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value_or(
          std::numeric_limits<double>::quiet_NaN())));
  }

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);
  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_.size(),
    dof_names_.size() * state_interfaces_.size());
  EXPECT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());
  for (size_t i = 0; i < dof_command_values_.size(); ++i)
  {
    EXPECT_TRUE(std::isnan(controller_->input_ref_.get().values[i]));

    // check the command value:
    // ref = 101.101, state = 1.1, ds = 0.01
    // error = ref - state = 100.001, error_dot = error/ds = 10000.1,
    // p_term = 100.001 * 1, i_term = 0.0 at first update call, d_term = error/ds = 10000.1 * 3
    // feedforward ON, feedforward_gain = 0
    // -> cmd = p_term + i_term + d_term + feedforward_gain * ref = 30100.3 + 0 * 101.101 = 30102.3
    const double expected_command_value = 30100.301000;

    double actual_value =
      std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
    EXPECT_NEAR(actual_value, expected_command_value, 1e-5);
  }
}

/**
 * @brief Check the update logic when chain mode is on.
 *  in chain mode, update_reference_from_subscribers is not called from update method, and the
 * reference value is used for calculation
 */

TEST_F(PidControllerTest, test_update_logic_chainable_not_use_subscriber_update)
{
  SetUpController("test_pid_controller_unlimited");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  // set chain mode to true
  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());
  // feedforward mode is off as default, use this for convenience
  EXPECT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // update reference interface which will be used for calculation
  const double ref_interface_value = 5.0;
  ASSERT_TRUE(
    controller_->ordered_exported_reference_interfaces_[0]->set_value(ref_interface_value));

  // publish a command message which should be ignored as chain mode is on
  publish_commands({10.0}, {0.0});
  controller_->wait_for_commands(executor);

  // check the reference interface is not updated as chain mode is on
  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_[0]->get_optional<double>().value(),
    ref_interface_value);

  // run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(controller_->is_in_chained_mode());

  EXPECT_EQ(
    controller_->ordered_exported_reference_interfaces_.size(),
    dof_names_.size() * state_interfaces_.size());
  EXPECT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());

  // check the command value
  // ref = 5.0, state = 1.1, ds = 0.01, p_gain = 1.0, i_gain = 2.0, d_gain = 3.0
  // error = ref - state =  5.0 - 1.1 = 3.9, error_dot = error/ds = 3.9/0.01 = 390.0,
  // p_term = error * p_gain = 3.9 * 1.0 = 3.9,
  // i_term = zero at first update
  // d_term = error_dot * d_gain = 390.0 * 3.0 = 1170.0
  // feedforward OFF -> cmd = p_term + i_term + d_term = 3.9 + 0.078 + 1170.0 = 1173.978
  const double expected_command_value = 1173.9;

  EXPECT_EQ(controller_->command_interfaces_[0].get_optional().value(), expected_command_value);
}

/**
 * @brief check default calculation with angle_wraparound turned off
 */
TEST_F(PidControllerTest, test_update_logic_angle_wraparound_off)
{
  SetUpController("test_pid_controller_unlimited");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->params_.gains.dof_names_map[dof_names_[0]].angle_wraparound);

  // write reference interface so that the values would be wrapped
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(10.0));

  // run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check the result of the commands - the values are not wrapped
  // ref = 10.0, state = 1.1, ds = 0.01, p_gain = 1.0, i_gain = 2.0, d_gain = 3.0
  // error = ref - state =  10.0 - 1.1 = 8.9, error_dot = error/ds = 8.9/0.01 = 890.0,
  // p_term = error * p_gain = 8.9 * 1.0 = 8.9,
  // i_term = zero at first update
  // d_term = error_dot * d_gain = 890.0 * 3.0 = 2670.0
  // feedforward OFF -> cmd = p_term + i_term + d_term = 8.9 + 0.0 + 2670.0 = 2678.9
  const double expected_command_value = 2678.9;
  EXPECT_NEAR(
    controller_->command_interfaces_[0].get_optional().value(), expected_command_value, 1e-5);
}

/**
 * @brief check default calculation with angle_wraparound turned off
 */
TEST_F(PidControllerTest, test_update_logic_angle_wraparound_on)
{
  SetUpController("test_pid_controller_angle_wraparound_on");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(true);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // Check on wraparound is on
  ASSERT_TRUE(controller_->params_.gains.dof_names_map[dof_names_[0]].angle_wraparound);

  // Write reference interface with values that would wrap, state is 1.1
  ASSERT_TRUE(controller_->ordered_exported_reference_interfaces_[0]->set_value(10.0));

  // Run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // Check the command value with wrapped error
  // ref = 10.0, state = 1.1, ds = 0.01, p_gain = 1.0, i_gain = 2.0, d_gain = 3.0
  // error = ref - state =  wrap(10.0 - 1.1) = 8.9-2*pi = 2.616814, error_dot = error/ds
  // = 2.6168/0.01 = 261.6814, p_term = error * p_gain = 2.6168 * 1.0 = 2.6168, i_term = zero at
  // first update d_term = error_dot * d_gain = 261.6814 * 3.0 = 785.0444079 feedforward OFF -> cmd
  // = p_term + i_term + d_term = 2.616814, + 0.0 + 785.0444079 = 787.6612219
  const double expected_command_value = 787.6612219;
  EXPECT_NEAR(
    controller_->command_interfaces_[0].get_optional().value(), expected_command_value, 1e-5);
}

TEST_F(PidControllerTest, subscribe_and_get_messages_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);

  ASSERT_EQ(msg.dof_states.size(), dof_names_.size());
  for (size_t i = 0; i < dof_names_.size(); ++i)
  {
    ASSERT_EQ(msg.dof_states[i].name, dof_names_[i]);
    EXPECT_TRUE(std::isfinite(msg.dof_states[i].reference));
    ASSERT_EQ(msg.dof_states[i].output, controller_->command_interfaces_[i].get_optional().value());
  }
}

TEST_F(PidControllerTest, reference_callback_stores_valid_references)
{
  SetUpController();
  ASSERT_TRUE(configure_succeeds(controller_));
  const auto n = dof_names_.size();
  const auto get_stored = [&]() { return controller_->input_ref_.try_get().value(); };

  // named reference: stored with the configured names, values_dot padded with NaN
  auto named = std::make_shared<ControllerCommandMsg>();
  named->dof_names = dof_names_;
  named->values.assign(n, 1.5);
  controller_->reference_callback(named);
  auto stored = get_stored();
  EXPECT_EQ(stored.dof_names, dof_names_);
  EXPECT_EQ(stored.values, named->values);
  ASSERT_EQ(stored.values_dot.size(), n);
  EXPECT_TRUE(
    std::all_of(
      stored.values_dot.begin(), stored.values_dot.end(), [](double v) { return std::isnan(v); }));

  // named reference with too many derivatives: values_dot is truncated to the number of DoFs
  auto oversized = std::make_shared<ControllerCommandMsg>();
  oversized->dof_names = dof_names_;
  oversized->values.assign(n, 4.5);
  oversized->values_dot.assign(n + 2, 0.25);
  controller_->reference_callback(oversized);
  stored = get_stored();
  EXPECT_EQ(stored.dof_names, dof_names_);
  EXPECT_EQ(stored.values, oversized->values);
  EXPECT_EQ(stored.values_dot, std::vector<double>(n, 0.25));

  // reference without names: the configured names are filled in
  auto unnamed = std::make_shared<ControllerCommandMsg>();
  unnamed->values.assign(n, 2.5);
  unnamed->values_dot.assign(n, 0.5);
  controller_->reference_callback(unnamed);
  stored = get_stored();
  EXPECT_EQ(stored.dof_names, dof_names_);
  EXPECT_EQ(stored.values, unnamed->values);
  EXPECT_EQ(stored.values_dot, unnamed->values_dot);

  // reference without names and derivatives: values_dot is padded with NaN as well, because the
  // update loop reads one derivative per DoF when two reference interfaces are configured
  auto unnamed_no_dot = std::make_shared<ControllerCommandMsg>();
  unnamed_no_dot->values.assign(n, 2.5);
  controller_->reference_callback(unnamed_no_dot);
  stored = get_stored();
  EXPECT_EQ(stored.dof_names, dof_names_);
  EXPECT_EQ(stored.values, unnamed_no_dot->values);
  ASSERT_EQ(stored.values_dot.size(), n);
  EXPECT_TRUE(
    std::all_of(
      stored.values_dot.begin(), stored.values_dot.end(), [](double v) { return std::isnan(v); }));

  // wrong size: rejected, previous reference is kept
  auto invalid = std::make_shared<ControllerCommandMsg>();
  invalid->values.assign(n + 1, 3.5);
  controller_->reference_callback(invalid);
  EXPECT_EQ(get_stored().values, unnamed->values);
}

TEST_F(PidControllerTest, receive_message_and_publish_updated_status)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);

  ASSERT_EQ(msg.dof_states.size(), dof_names_.size());
  for (size_t i = 0; i < dof_names_.size(); ++i)
  {
    ASSERT_EQ(msg.dof_states[i].name, dof_names_[i]);
    EXPECT_TRUE(std::isfinite(msg.dof_states[i].reference));
    ASSERT_EQ(msg.dof_states[i].output, controller_->command_interfaces_[i].get_optional().value());
  }

  for (size_t i = 0; i < controller_->ordered_exported_reference_interfaces_.size(); ++i)
  {
    EXPECT_TRUE(
      std::isfinite(
        controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value_or(
          std::numeric_limits<double>::quiet_NaN())));
  }

  publish_commands();
  controller_->wait_for_commands(executor);

  for (size_t i = 0; i < controller_->ordered_exported_reference_interfaces_.size(); ++i)
  {
    EXPECT_TRUE(
      std::isfinite(
        controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value_or(
          std::numeric_limits<double>::quiet_NaN())));
  }

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  for (size_t i = 0; i < controller_->ordered_exported_reference_interfaces_.size(); ++i)
  {
    ASSERT_EQ(
      controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>().value(), 0.45);
  }

  subscribe_and_get_messages(msg);

  ASSERT_EQ(msg.dof_states.size(), dof_names_.size());
  for (size_t i = 0; i < dof_names_.size(); ++i)
  {
    ASSERT_EQ(msg.dof_states[i].name, dof_names_[i]);
    ASSERT_EQ(msg.dof_states[i].reference, 0.45);
    ASSERT_NE(msg.dof_states[i].output, dof_command_values_[i]);
  }
}

/**
 * @brief check chained pid controller with feedforward and gain as non-zero, single interface
 */
TEST_F(PidControllerTest, test_update_chained_feedforward_with_gain)
{
  // state interface value is 1.1 as defined in test fixture
  // with p gain 0.5, the command value should be 0.5 * (5.0 - 1.1) = 1.95
  // with feedforward gain 1.0, the command value should be 1.95 + 1.0 * 5.0 = 6.95
  const double target_value = 5.0;
  const double expected_command_value = 6.95;

  SetUpController("test_pid_controller_with_feedforward_gain");
  controller_->get_node()->set_parameter(rclcpp::Parameter("enable_feedforward", true));
  ASSERT_TRUE(configure_succeeds(controller_));

  // check on interfaces & pid gain parameters
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].p, 0.5);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].feedforward_gain, 1.0);
  }
  ASSERT_EQ(controller_->params_.command_interface, command_interface_);
  EXPECT_THAT(
    controller_->params_.reference_and_state_interfaces,
    testing::ElementsAreArray(state_interfaces_));
  ASSERT_FALSE(controller_->params_.use_external_measured_states);

  // setup executor
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  controller_->set_chained_mode(true);

  // activate controller
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // turn on feedforward
  controller_->feedforward_mode_enabled_.writeFromNonRT(true);
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), true);

  // send a message to update reference interface
  controller_->set_reference({target_value});
  ASSERT_EQ(
    controller_->update_reference_from_subscribers(
      rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check on result from update
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), expected_command_value);
}

/**
 * @brief check chained pid controller with feedforward OFF and gain as non-zero, single interface
 */
TEST_F(PidControllerTest, test_update_chained_feedforward_off_with_gain)
{
  // state interface value is 1.1 as defined in test fixture
  // given target value 5.0
  // with p gain 0.5, the command value should be 0.5 * (5.0 - 1.1) = 1.95
  // with feedforward off, the command value should be still 1.95 even though feedforward gain
  // is 1.0
  const double target_value = 5.0;
  const double expected_command_value = 1.95;

  SetUpController("test_pid_controller_with_feedforward_gain");
  ASSERT_TRUE(configure_succeeds(controller_));

  // check on interfaces & pid gain parameters
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].p, 0.5);
    ASSERT_EQ(controller_->params_.gains.dof_names_map[dof_name].feedforward_gain, 1.0);
  }
  ASSERT_EQ(controller_->params_.command_interface, command_interface_);
  EXPECT_THAT(
    controller_->params_.reference_and_state_interfaces,
    testing::ElementsAreArray(state_interfaces_));
  ASSERT_FALSE(controller_->params_.use_external_measured_states);

  // setup executor
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  controller_->set_chained_mode(true);

  // activate controller
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->is_in_chained_mode());

  // feedforward by default is OFF
  ASSERT_EQ(*(controller_->feedforward_mode_enabled_.readFromRT()), false);

  // send a message to update reference interface
  controller_->set_reference({target_value});
  ASSERT_EQ(
    controller_->update_reference_from_subscribers(
      rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // run update
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check on result from update
  ASSERT_EQ(controller_->command_interfaces_[0].get_optional().value(), expected_command_value);
}

/**
 * @brief Test if retention of the integral state is deactivated
 *
 */

TEST_F(PidControllerTest, test_save_i_term_off)
{
  SetUpController("test_save_i_term_off");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  controller_->set_chained_mode(false);
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_FALSE(controller_->params_.gains.dof_names_map[dof_name].save_i_term);
  }
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  controller_->set_reference(dof_command_values_);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check the command value
  // error = ref - state = 100.001, error_dot = error/ds = 10000.1,
  // p_term = 100.001 * 1, i_term = zero at first update, d_term = error/ds = 10000.1 * 3
  // feedforward OFF -> cmd = p_term + i_term + d_term = 30100.301
  const double expected_command_value = 30100.3010;

  double actual_value =
    std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
  EXPECT_NEAR(actual_value, expected_command_value, 1e-5);

  // deactivate the controller and set command=state
  ASSERT_TRUE(deactivate_succeeds(controller_));
  controller_->set_reference(dof_state_values_);

  // reactivate the controller, the integral term should NOT be saved
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  actual_value = std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
  EXPECT_NEAR(actual_value, 0.0, 1e-5);
}

/**
 * @brief Test if retention of the integral state is working
 *
 */

TEST_F(PidControllerTest, test_save_i_term_on)
{
  SetUpController("test_save_i_term_on");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  for (const auto & dof_name : dof_names_)
  {
    ASSERT_TRUE(controller_->params_.gains.dof_names_map[dof_name].save_i_term);
  }
  controller_->set_chained_mode(false);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_FALSE(controller_->is_in_chained_mode());

  controller_->set_reference(dof_command_values_);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // check the command value
  // error = ref - state = 100.001, error_dot = error/ds = 10000.1,
  // p_term = 100.001 * 1, i_term = zero at first update, d_term = error/ds = 10000.1 * 3
  // feedforward OFF -> cmd = p_term + i_term + d_term = 30102.301
  const double expected_command_value = 30100.3010;

  double actual_value =
    std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
  EXPECT_NEAR(actual_value, expected_command_value, 1e-5);

  // deactivate the controller and set command=state
  ASSERT_TRUE(deactivate_succeeds(controller_));
  controller_->set_reference(dof_state_values_);

  // reactivate the controller, the integral term should be saved
  ASSERT_TRUE(activate_succeeds(controller_));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  actual_value = std::round(controller_->command_interfaces_[0].get_optional().value() * 1e5) / 1e5;
  EXPECT_NEAR(actual_value, 2.00002, 1e-5);  // i_term from above
}

/**
 * @brief Test that reference interfaces are initialized to current state on activation when
 * set_current_state_as_first_setpoint is true (default).
 */
TEST_F(PidControllerTest, test_activate_set_current_state_as_first_setpoint_true)
{
  SetUpController();  // uses test_pid_controller: set_current_state_as_first_setpoint defaults to
                      // true

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(controller_->params_.set_current_state_as_first_setpoint);

  ASSERT_TRUE(activate_succeeds(controller_));

  // reference interfaces must be initialized to the current state values (dof_state_values_)
  ASSERT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());
  for (size_t i = 0; i < controller_->ordered_exported_reference_interfaces_.size(); ++i)
  {
    const auto val = controller_->ordered_exported_reference_interfaces_[i]->get_optional<double>();
    ASSERT_TRUE(val.has_value());
    EXPECT_EQ(val.value(), dof_state_values_[i]);
  }
}

/**
 * @brief Test that reference interfaces remain NaN on activation when
 * set_current_state_as_first_setpoint is false.
 */
TEST_F(PidControllerTest, test_activate_set_current_state_as_first_setpoint_false)
{
  SetUpController("test_pid_controller_no_first_setpoint");

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_FALSE(controller_->params_.set_current_state_as_first_setpoint);

  ASSERT_TRUE(activate_succeeds(controller_));

  // reference interfaces must remain NaN since set_current_state_as_first_setpoint is false
  ASSERT_EQ(controller_->ordered_exported_reference_interfaces_.size(), dof_state_values_.size());
  for (const auto & interface : controller_->ordered_exported_reference_interfaces_)
  {
    const auto val = interface->get_optional<double>();
    EXPECT_TRUE(!val.has_value() || std::isnan(val.value()));
  }
}

TEST_F(PidControllerTest, test_use_external_measured_states_false_is_read_only)
{
  SetUpController();

  const auto node = controller_->get_node();
  EXPECT_TRUE(node->describe_parameter("use_external_measured_states").read_only);

  const auto expect_read_only = [&](const char * stage)
  {
    SCOPED_TRACE(stage);
    const auto result =
      node->set_parameter(rclcpp::Parameter("use_external_measured_states", true));
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(node->get_parameter("use_external_measured_states").as_bool());
  };

  expect_read_only("before_configure");

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_FALSE(controller_->params_.use_external_measured_states);
  EXPECT_EQ(
    controller_->state_interface_configuration().type,
    controller_interface::interface_configuration_type::INDIVIDUAL);
  expect_read_only("after_configure");

  ASSERT_TRUE(activate_succeeds(controller_));
  controller_->set_reference({5.0});
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 5.0);

  // Attempting to toggle while active must be rejected so feedback stays finite and commands
  // continue updating instead of leaving the previous command stranded.
  expect_read_only("while_active");
  ASSERT_TRUE(state_itfs_[0]->set_value(5.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_FALSE(controller_->params_.use_external_measured_states);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[0], 5.0);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), -5.0);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  expect_read_only("after_deactivate");
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  expect_read_only("after_cleanup");
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_FALSE(controller_->params_.use_external_measured_states);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(PidControllerTest, test_use_external_measured_states_true_is_read_only)
{
#if RCLCPP_VERSION_MAJOR < 21
  // Overrides are auto-declared without the read_only descriptor, see define_custom_node_options()
  GTEST_SKIP() << "read_only is not applied to parameter overrides in this rclcpp version";
#endif

  // Do not loan hardware state interfaces, matching controller_manager when
  // state_interface_configuration() returns NONE.
  SetUpController("test_pid_controller_external_measured_states", false);

  const auto node = controller_->get_node();
  EXPECT_TRUE(node->describe_parameter("use_external_measured_states").read_only);

  const auto expect_read_only = [&](const char * stage)
  {
    SCOPED_TRACE(stage);
    const auto result =
      node->set_parameter(rclcpp::Parameter("use_external_measured_states", false));
    EXPECT_FALSE(result.successful);
    EXPECT_TRUE(node->get_parameter("use_external_measured_states").as_bool());
  };

  expect_read_only("before_configure");

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(controller_->params_.use_external_measured_states);
  EXPECT_EQ(
    controller_->state_interface_configuration().type,
    controller_interface::interface_configuration_type::NONE);
  expect_read_only("after_configure");

  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(controller_->state_interfaces_.empty());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto measured_state_publisher = command_publisher_node_->create_publisher<ControllerCommandMsg>(
    "/test_pid_controller_external_measured_states/measured_state", rclcpp::SystemDefaultsQoS());

  auto publish_and_wait_measured_state = [&](double value)
  {
    ControllerCommandMsg msg;
    msg.dof_names = dof_names_;
    msg.values = {value};
    const auto until = node->get_clock()->now() + std::chrono::seconds(2);
    while (node->get_clock()->now() < until)
    {
      if (
        command_publisher_node_->count_subscribers(measured_state_publisher->get_topic_name()) > 0)
      {
        measured_state_publisher->publish(msg);
      }
      executor.spin_some();
      const auto current = controller_->measured_state_.get();
      if (!current.values.empty() && current.values[0] == value)
      {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  };

  controller_->set_reference({5.0});
  ASSERT_TRUE(publish_and_wait_measured_state(1.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[0], 1.0);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 4.0);

  // Attempting to toggle to false while active must be rejected; otherwise update() would
  // dereference the empty state_interfaces_ vector.
  expect_read_only("while_active");
  ASSERT_TRUE(publish_and_wait_measured_state(5.0));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  EXPECT_TRUE(controller_->params_.use_external_measured_states);
  EXPECT_DOUBLE_EQ(controller_->measured_state_values_[0], 5.0);
  EXPECT_DOUBLE_EQ(controller_->command_interfaces_[0].get_optional().value(), 0.0);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  expect_read_only("after_deactivate");
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  ASSERT_TRUE(cleanup_succeeds(controller_));
  expect_read_only("after_cleanup");
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_TRUE(controller_->params_.use_external_measured_states);
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
