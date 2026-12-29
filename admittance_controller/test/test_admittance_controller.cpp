// Copyright (c) 2021, Stogl Robotics Consulting UG (haftungsbeschränkt)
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
/// \author: Denis Stogl

#include "test_admittance_controller.hpp"

#include <limits>
#include <memory>
#include <string>
#include <vector>

// Test on_init returns ERROR when a required parameter is missing
TEST_P(AdmittanceControllerTestParameterizedMissingParameters, one_init_parameter_is_missing)
{
  ASSERT_EQ(SetUpController(GetParam()), controller_interface::return_type::ERROR);
}

INSTANTIATE_TEST_SUITE_P(
  MissingMandatoryParameterDuringInit, AdmittanceControllerTestParameterizedMissingParameters,
  ::testing::Values(
    "admittance.mass", "admittance.selected_axes", "admittance.stiffness", "command_interfaces",
    "control.frame.id", "fixed_world_frame.frame.id", "ft_sensor.frame.id", "ft_sensor.name",
    "gravity_compensation.CoG.pos", "gravity_compensation.frame.id", "joints", "kinematics.base",
    "kinematics.plugin_name", "kinematics.plugin_package", "kinematics.tip", "state_interfaces"));

INSTANTIATE_TEST_SUITE_P(
  InvalidParameterDuringConfiguration, AdmittanceControllerTestParameterizedInvalidParameters,
  ::testing::Values(
    // wrong length COG
    std::make_tuple(
      std::string("gravity_compensation.CoG.pos"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3, 4})),
    // wrong length stiffness
    std::make_tuple(
      std::string("admittance.stiffness"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // negative stiffness
    std::make_tuple(
      std::string("admittance.stiffness"),
      rclcpp::ParameterValue(std::vector<double>() = {-1, -2, 3, 4, 5, 6})),
    // wrong length mass
    std::make_tuple(
      std::string("admittance.mass"), rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // negative mass
    std::make_tuple(
      std::string("admittance.mass"),
      rclcpp::ParameterValue(std::vector<double>() = {-1, -2, 3, 4, 5, 6})),
    // wrong length damping ratio
    std::make_tuple(
      std::string("admittance.damping_ratio"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // wrong length selected axes
    std::make_tuple(
      std::string("admittance.selected_axes"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // invalid robot description.
    std::make_tuple(
      std::string("robot_description"), rclcpp::ParameterValue(std::string() = "bad_robot"))));

// Test on_init returns ERROR when a parameter is invalid
TEST_P(AdmittanceControllerTestParameterizedInvalidParameters, invalid_parameters)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::ERROR);
}

TEST_F(AdmittanceControllerTest, all_parameters_set_configure_success)
{
  auto result = SetUpController();

  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_TRUE(configure_succeeds(controller_));

  ASSERT_TRUE(!controller_->admittance_->parameters_.joints.empty());
  ASSERT_TRUE(controller_->admittance_->parameters_.joints.size() == joint_names_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.joints.begin(),
      controller_->admittance_->parameters_.joints.end(), joint_names_.begin(),
      joint_names_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters_.command_interfaces.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.command_interfaces.size() ==
    command_interface_types_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.command_interfaces.begin(),
      controller_->admittance_->parameters_.command_interfaces.end(),
      command_interface_types_.begin(), command_interface_types_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters_.state_interfaces.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.state_interfaces.size() == state_interface_types_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.state_interfaces.begin(),
      controller_->admittance_->parameters_.state_interfaces.end(), state_interface_types_.begin(),
      state_interface_types_.end()));

  ASSERT_EQ(controller_->admittance_->parameters_.ft_sensor.name, ft_sensor_name_);
  ASSERT_EQ(controller_->admittance_->parameters_.kinematics.base, ik_base_frame_);
  ASSERT_EQ(controller_->admittance_->parameters_.ft_sensor.frame.id, sensor_frame_);

  ASSERT_TRUE(!controller_->admittance_->parameters_.admittance.selected_axes.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.admittance.selected_axes.size() ==
    admittance_selected_axes_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.admittance.selected_axes.begin(),
      controller_->admittance_->parameters_.admittance.selected_axes.end(),
      admittance_selected_axes_.begin(), admittance_selected_axes_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters_.admittance.mass.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.admittance.mass.size() == admittance_mass_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.admittance.mass.begin(),
      controller_->admittance_->parameters_.admittance.mass.end(), admittance_mass_.begin(),
      admittance_mass_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters_.admittance.damping_ratio.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.admittance.damping_ratio.size() ==
    admittance_damping_ratio_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.admittance.damping_ratio.begin(),
      controller_->admittance_->parameters_.admittance.damping_ratio.end(),
      admittance_damping_ratio_.begin(), admittance_damping_ratio_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters_.admittance.stiffness.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters_.admittance.stiffness.size() ==
    admittance_stiffness_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters_.admittance.stiffness.begin(),
      controller_->admittance_->parameters_.admittance.stiffness.end(),
      admittance_stiffness_.begin(), admittance_stiffness_.end()));
}

TEST_F(AdmittanceControllerTest, check_interfaces)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));

  auto command_interfaces = controller_->command_interface_configuration();
  ASSERT_EQ(command_interfaces.names.size(), joint_command_values_.size());
  EXPECT_EQ(
    command_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  ASSERT_EQ(
    controller_->command_interfaces_.size(), command_interface_types_.size() * joint_names_.size());

  auto state_interfaces = controller_->state_interface_configuration();
  ASSERT_EQ(state_interfaces.names.size(), joint_state_values_.size() + fts_state_values_.size());
  EXPECT_EQ(state_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  ASSERT_EQ(
    controller_->state_interfaces_.size(),
    state_interface_types_.size() * joint_names_.size() + fts_state_values_.size());

  const auto reference_interfaces = controller_->ordered_exported_reference_interfaces_;
  ASSERT_EQ(reference_interfaces.size(), 2 * joint_names_.size());
  for (auto i = 0ul; i < joint_names_.size(); i++)
  {
    const std::string ref_itf_prefix_name =
      std::string(controller_->get_node()->get_name()) + "/" + joint_names_[i];
    EXPECT_EQ(reference_interfaces[i]->get_prefix_name(), ref_itf_prefix_name);
    EXPECT_EQ(
      reference_interfaces[i]->get_name(),
      ref_itf_prefix_name + "/" + hardware_interface::HW_IF_POSITION);
    EXPECT_EQ(reference_interfaces[i]->get_interface_name(), hardware_interface::HW_IF_POSITION);
    EXPECT_EQ(
      reference_interfaces[i + joint_names_.size()]->get_prefix_name(), ref_itf_prefix_name);
    EXPECT_EQ(
      reference_interfaces[i + joint_names_.size()]->get_name(),
      ref_itf_prefix_name + "/" + hardware_interface::HW_IF_VELOCITY);
    EXPECT_EQ(
      reference_interfaces[i + joint_names_.size()]->get_interface_name(),
      hardware_interface::HW_IF_VELOCITY);
  }
}

TEST_F(AdmittanceControllerTest, configure_cleanup_configure_same_interfaces)
{
  SetUpController();

  const auto reference_interface_names = [this]()
  {
    std::vector<std::string> names;
    for (const auto & itf : controller_->export_reference_interfaces())
    {
      names.push_back(itf->get_name());
    }
    return names;
  };

  ASSERT_TRUE(configure_succeeds(controller_));
  const auto cmd_if_names = controller_->command_interface_configuration().names;
  const auto state_if_names = controller_->state_interface_configuration().names;
  const auto ref_if_names = reference_interface_names();
  ASSERT_FALSE(cmd_if_names.empty());
  ASSERT_FALSE(state_if_names.empty());
  ASSERT_FALSE(ref_if_names.empty());

  ASSERT_TRUE(cleanup_succeeds(controller_));
  ASSERT_TRUE(configure_succeeds(controller_));
  EXPECT_EQ(controller_->command_interface_configuration().names, cmd_if_names);
  EXPECT_EQ(controller_->state_interface_configuration().names, state_if_names);
  EXPECT_EQ(reference_interface_names(), ref_if_names);
}

TEST_F(AdmittanceControllerTest, activate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_EQ(
    controller_->command_interfaces_.size(), command_interface_types_.size() * joint_names_.size());
  ASSERT_TRUE(activate_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, missing_pos_state_interface)
{
  auto overrides = {rclcpp::Parameter("state_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_FALSE(configure_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, only_vel_command_interface)
{
  command_interface_types_ = {"velocity"};
  auto overrides = {rclcpp::Parameter("command_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(
    controller_->update_and_write_commands(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(AdmittanceControllerTest, only_pos_reference_interface)
{
  auto overrides = {
    rclcpp::Parameter("chainable_command_interfaces", std::vector<std::string>{"position"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_TRUE(configure_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, only_vel_reference_interface)
{
  auto overrides = {
    rclcpp::Parameter("chainable_command_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_TRUE(configure_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, invalid_reference_interface)
{
  auto overrides = {rclcpp::Parameter(
    "chainable_command_interfaces", std::vector<std::string>{"invalid_interface"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_FALSE(configure_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, update_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(AdmittanceControllerTest, inactive_reference_is_not_replayed_after_activation)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));

  auto wrench_publisher = command_publisher_node_->create_publisher<ControllerCommandWrenchMsg>(
    "/test_admittance_controller/wrench_reference", rclcpp::SystemDefaultsQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  for (size_t i = 0; i < 100 && (joint_command_publisher_->get_subscription_count() == 0 ||
                                 wrench_publisher->get_subscription_count() == 0);
       ++i)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(joint_command_publisher_->get_subscription_count(), 0u);
  ASSERT_GT(wrench_publisher->get_subscription_count(), 0u);

  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (size_t i = 0; i < joint_state_values_.size(); ++i)
  {
    point.positions.push_back(joint_state_values_[i] + 0.05 * static_cast<double>(i + 1));
  }
  point.velocities.assign(joint_state_values_.size(), 0.0);
  ControllerCommandWrenchMsg wrench;
  wrench.wrench.force.x = 7.0;
  joint_command_publisher_->publish(point);
  wrench_publisher->publish(wrench);
  controller_->wait_for_commands(executor, std::chrono::milliseconds(100));

  // check before activation, which clears the buffers and would hide an accepted message
  const auto buffered_joint_command = controller_->input_joint_command_.try_get();
  ASSERT_TRUE(buffered_joint_command.has_value());
  EXPECT_TRUE(buffered_joint_command->positions.empty());
  const auto buffered_wrench_command = controller_->input_wrench_command_.try_get();
  ASSERT_TRUE(buffered_wrench_command.has_value());
  EXPECT_DOUBLE_EQ(buffered_wrench_command->wrench.force.x, 0.0);

  ASSERT_TRUE(activate_succeeds(controller_));
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (size_t i = 0; i < command_itfs_.size(); ++i)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), joint_state_values_[i], COMMON_THRESHOLD);
  }
}

TEST_F(AdmittanceControllerTest, reactivation_clears_last_joint_and_wrench_references)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  auto wrench_publisher = command_publisher_node_->create_publisher<ControllerCommandWrenchMsg>(
    "/test_admittance_controller/wrench_reference", rclcpp::SystemDefaultsQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  for (size_t i = 0; i < 100 && (joint_command_publisher_->get_subscription_count() == 0 ||
                                 wrench_publisher->get_subscription_count() == 0);
       ++i)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(joint_command_publisher_->get_subscription_count(), 0u);
  ASSERT_GT(wrench_publisher->get_subscription_count(), 0u);

  ControllerCommandJointMsg joint;
  joint.positions.assign(joint_state_values_.size(), 1.0);
  joint.velocities.assign(joint_state_values_.size(), 0.0);
  ControllerCommandWrenchMsg wrench;
  wrench.wrench.force.x = 7.0;
  joint_command_publisher_->publish(joint);
  wrench_publisher->publish(wrench);
  controller_->wait_for_commands(executor, std::chrono::milliseconds(100));
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->joint_command_msg_.positions, joint.positions);
  ASSERT_DOUBLE_EQ(controller_->wrench_command_msg_.wrench.force.x, 7.0);

  ASSERT_TRUE(deactivate_succeeds(controller_));
  command_itfs_.clear();
  state_itfs_.clear();
  assign_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_TRUE(controller_->joint_command_msg_.positions.empty());
  EXPECT_TRUE(controller_->joint_command_msg_.velocities.empty());
  EXPECT_DOUBLE_EQ(controller_->wrench_command_msg_.wrench.force.x, 0.0);
}

TEST_F(AdmittanceControllerTest, acceleration_only_command_interface_does_not_crash)
{
  command_interface_types_ = {"acceleration"};
  const std::vector<rclcpp::Parameter> overrides = {
    rclcpp::Parameter("command_interfaces", command_interface_types_),
    rclcpp::Parameter("state_interfaces", state_interface_types_),
    rclcpp::Parameter("admittance.selected_axes", std::vector<bool>(6, false)),
    rclcpp::Parameter("admittance.stiffness", std::vector<double>(6, 0.0)),
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0)};

  ASSERT_EQ(
    SetUpController("test_admittance_controller", overrides),
    controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  // invalidate the commands to detect missing writes
  for (const auto & interface : command_itfs_)
  {
    ASSERT_TRUE(interface->set_value(std::numeric_limits<double>::quiet_NaN()));
  }
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  for (const auto & interface : command_itfs_)
  {
    EXPECT_DOUBLE_EQ(interface->get_optional().value(), 0.0);
  }
}

TEST_F(AdmittanceControllerTest, permuted_interfaces_route_by_name)
{
  command_interface_types_ = {"position", "velocity"};
  state_interface_types_ = {"position", "velocity", "acceleration"};
  const std::vector<std::string> permuted_command_interfaces = {"velocity", "position"};
  const std::vector<std::string> permuted_state_interfaces = {
    "position", "acceleration", "velocity"};
  const std::vector<rclcpp::Parameter> overrides = {
    rclcpp::Parameter("command_interfaces", permuted_command_interfaces),
    rclcpp::Parameter("state_interfaces", permuted_state_interfaces),
    rclcpp::Parameter("admittance.selected_axes", std::vector<bool>(6, false)),
    rclcpp::Parameter("admittance.stiffness", std::vector<double>(6, 0.0)),
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0)};
  ASSERT_EQ(
    SetUpController("test_admittance_controller", overrides),
    controller_interface::return_type::OK);
  ASSERT_TRUE(configure_succeeds(controller_));
  const auto command_names = controller_->command_interface_configuration().names;
  const auto state_names = controller_->state_interface_configuration().names;
  ASSERT_EQ(command_names.size(), command_itfs_.size());
  ASSERT_EQ(state_names.size(), state_itfs_.size());
  for (size_t i = 0; i < command_names.size(); ++i)
  {
    EXPECT_EQ(command_names[i], command_itfs_[i]->get_name());
  }
  for (size_t i = 0; i < state_names.size(); ++i)
  {
    EXPECT_EQ(state_names[i], state_itfs_[i]->get_name());
  }
  ASSERT_TRUE(activate_succeeds(controller_));
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(controller_->joint_state_.positions[i], joint_state_values_[i]);
    EXPECT_DOUBLE_EQ(controller_->joint_state_.velocities[i], 0.1 * joint_state_values_[i]);
    EXPECT_DOUBLE_EQ(controller_->joint_state_.accelerations[i], 0.01 * joint_state_values_[i]);
  }

  // invalidate the commands to detect missing writes
  for (const auto & interface : command_itfs_)
  {
    ASSERT_TRUE(interface->set_value(std::numeric_limits<double>::quiet_NaN()));
  }
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  ASSERT_EQ(command_itfs_.size(), 2 * joint_names_.size());
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(command_itfs_[i]->get_optional().value(), joint_state_values_[i], COMMON_THRESHOLD);
    EXPECT_NEAR(
      command_itfs_[joint_names_.size() + i]->get_optional().value(), 0.1 * joint_state_values_[i],
      COMMON_THRESHOLD);
  }
}

TEST_F(AdmittanceControllerTest, deactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
}

TEST_F(AdmittanceControllerTest, reactivate_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  ASSERT_TRUE(deactivate_succeeds(controller_));
  assign_interfaces();
  ASSERT_TRUE(activate_succeeds(controller_));
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(AdmittanceControllerTest, publish_status_success)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);

  //   // Check that wrench command are all zero since not used
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);
  //   ASSERT_EQ(msg.wrench_base.wrench.force.x, 0.0);
  //   ASSERT_EQ(msg.wrench_base.wrench.force.y, 0.0);
  //   ASSERT_TRUE(msg.wrench_base.wrench.force.z > 0.15);
  //   ASSERT_TRUE(msg.wrench_base.wrench.torque.x != 0.0);
  //   ASSERT_TRUE(msg.wrench_base.wrench.torque.y != 0.0);
  //   ASSERT_EQ(msg.wrench_base.wrench.torque.z, 0.0);

  //   // Check joint command message
  //   for (auto i = 0ul; i < joint_names_.size(); i++)
  //   {
  //     ASSERT_EQ(joint_names_[i], msg.joint_state.name[i]);
  //     ASSERT_FALSE(std::isnan(msg.joint_state.position[i]));
  //     ASSERT_FALSE(std::isnan(msg.joint_state.velocity[i]));
  //     ASSERT_FALSE(std::isnan(msg.joint_state.effort[i]));
  //   }
}

TEST_F(AdmittanceControllerTest, receive_message_and_publish_updated_status)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // After first update state, commanded position should be near the start state
  for (auto i = 0ul; i < joint_state_values_.size(); i++)
  {
    ASSERT_NEAR(
      joint_state_values_[i], controller_->command_interfaces_[i].get_optional().value(),
      COMMON_THRESHOLD);
  }

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);

  publish_commands();
  controller_->wait_for_commands(executor);

  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NEAR(
    controller_->command_interfaces_[0].get_optional().value(), joint_state_values_[0],
    COMMON_THRESHOLD);

  subscribe_and_get_messages(msg);
}

TEST_F(AdmittanceControllerTest, check_frame_ids_in_controller_state)
{
  SetUpController();

  ASSERT_TRUE(configure_succeeds(controller_));
  ASSERT_TRUE(activate_succeeds(controller_));

  broadcast_tfs();  // force torque sensor

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  const auto & msg = controller_->admittance_->get_controller_state();

  // Ensure correct frame IDs
  ASSERT_EQ(
    msg.ref_trans_base_ft.header.frame_id, controller_->admittance_->parameters_.kinematics.base);
  ASSERT_EQ(
    msg.ref_trans_base_ft.child_frame_id, controller_->admittance_->parameters_.ft_sensor.frame.id);
  ASSERT_EQ(
    msg.admittance_position.header.frame_id, controller_->admittance_->parameters_.kinematics.base);
  ASSERT_EQ(msg.admittance_position.child_frame_id, "admittance_offset");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

// Add test, wrong interfaces
