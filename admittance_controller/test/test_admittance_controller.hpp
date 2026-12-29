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

#ifndef TEST_ADMITTANCE_CONTROLLER_HPP_
#define TEST_ADMITTANCE_CONTROLLER_HPP_

#include <gmock/gmock.h>

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "admittance_controller/admittance_controller.hpp"
#include "control_msgs/msg/admittance_controller_state.hpp"
#include "controller_interface/test_utils.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "ros2_control_test_assets/test_asset_6d_robot_description.hpp"
#include "semantic_components/force_torque_sensor.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

// TODO(anyone): replace the state and command message types
using ControllerCommandWrenchMsg = geometry_msgs::msg::WrenchStamped;
using ControllerCommandPoseMsg = geometry_msgs::msg::PoseStamped;
using ControllerCommandJointMsg = trajectory_msgs::msg::JointTrajectoryPoint;
using ControllerStateMsg = control_msgs::msg::AdmittanceControllerState;

using controller_interface::activate_succeeds;
using controller_interface::cleanup_succeeds;
using controller_interface::configure_succeeds;
using controller_interface::deactivate_succeeds;

namespace
{
const double COMMON_THRESHOLD = 0.001;
}  // namespace

// subclassing and friending so we can access member variables
class TestableAdmittanceController : public admittance_controller::AdmittanceController
{
  FRIEND_TEST(AdmittanceControllerTest, joint_names_parameter_not_set);
  FRIEND_TEST(AdmittanceControllerTest, interface_parameter_not_set);
  FRIEND_TEST(AdmittanceControllerTest, all_parameters_set_configure_success);
  FRIEND_TEST(AdmittanceControllerTest, check_interfaces);
  FRIEND_TEST(AdmittanceControllerTest, activate_success);
  FRIEND_TEST(AdmittanceControllerTest, permuted_interfaces_route_by_name);
  FRIEND_TEST(AdmittanceControllerTest, receive_message_and_publish_updated_status);
  FRIEND_TEST(AdmittanceControllerTest, check_frame_ids_in_controller_state);

public:
  CallbackReturn on_init() override
  {
    get_node()->declare_parameter("robot_description", rclcpp::ParameterType::PARAMETER_STRING);
    get_node()->set_parameter({"robot_description", robot_description_});

    return admittance_controller::AdmittanceController::on_init();
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override
  {
    return admittance_controller::AdmittanceController::on_configure(previous_state);
  }

  /**
   * @brief wait_for_commands blocks until a new ControllerCommandMsg is received.
   * Requires that the executor is not spinned elsewhere between the
   *  message publication and the call to this function.
   */
  void wait_for_commands(
    rclcpp::Executor & executor,
    const std::chrono::milliseconds & timeout = std::chrono::milliseconds{500})
  {
    auto until = get_node()->get_clock()->now() + timeout;
    while (get_node()->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
  }

  std::string robot_description_ = ros2_control_test_assets::valid_6d_robot_urdf;
};

class AdmittanceControllerTest : public ::testing::Test
{
public:
  static void SetUpTestCase() {}

  void SetUp()
  {
    // initialize controller
    controller_ = std::make_unique<TestableAdmittanceController>();

    command_publisher_node_ = std::make_shared<rclcpp::Node>("command_publisher");
    force_command_publisher_ =
      command_publisher_node_->create_publisher<ControllerCommandWrenchMsg>(
        "/test_admittance_controller/force_references", rclcpp::SystemDefaultsQoS());
    // pose_command_publisher_ =command_publisher_node_->create_publisher<ControllerCommandPoseMsg>(
    //    "/test_admittance_controller/pose_commands", rclcpp::SystemDefaultsQoS());
    joint_command_publisher_ = command_publisher_node_->create_publisher<ControllerCommandJointMsg>(
      "/test_admittance_controller/joint_references", rclcpp::SystemDefaultsQoS());

    test_subscription_node_ = std::make_shared<rclcpp::Node>("test_subscription_node");
    test_broadcaster_node_ = std::make_shared<rclcpp::Node>("test_broadcaster_node");
  }

  static void TearDownTestCase()
  {
    //    rclcpp::shutdown();
  }

  void TearDown() { controller_.reset(nullptr); }

protected:
  controller_interface::return_type SetUpController(
    const std::string & controller_name, const std::vector<rclcpp::Parameter> & parameter_overrides)
  {
    auto options = rclcpp::NodeOptions()
                     .allow_undeclared_parameters(false)
                     .parameter_overrides(parameter_overrides)
                     .automatically_declare_parameters_from_overrides(false);
    return SetUpControllerCommon(controller_name, options);
  }

  controller_interface::return_type SetUpController(
    const std::string & controller_name = "test_admittance_controller")
  {
    auto options = rclcpp::NodeOptions()
                     .allow_undeclared_parameters(false)
                     .automatically_declare_parameters_from_overrides(false);
    return SetUpControllerCommon(controller_name, options);
  }

  controller_interface::return_type SetUpControllerCommon(
    const std::string & controller_name, const rclcpp::NodeOptions & options)
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = controller_name;
    // Extract robot_description from parameter overrides
    auto it = std::find_if(
      options.parameter_overrides().begin(), options.parameter_overrides().end(),
      [](const rclcpp::Parameter & p) { return p.get_name() == "robot_description"; });

    if (it != options.parameter_overrides().end())
    {
      controller_->robot_description_ = it->as_string();
    }
    params.robot_description = controller_->robot_description_;
    params.update_rate = 0;
    params.node_namespace = "";
    params.node_options = options;
    auto result = controller_->init(params);

    controller_->export_reference_interfaces();
    assign_interfaces();

    return result;
  }

  void assign_interfaces()
  {
<<<<<<< HEAD
    std::vector<hardware_interface::LoanedCommandInterface> command_ifs;
    command_itfs_.reserve(joint_command_values_.size());
    command_ifs.reserve(joint_command_values_.size());
=======
    std::vector<hardware_interface::LoanedCommandInterface> loaned_command_ifs;
    const size_t num_command_ifs = joint_names_.size() * command_interface_types_.size();
    command_itfs_.reserve(num_command_ifs);
    loaned_command_ifs.reserve(num_command_ifs);
>>>>>>> 273dfc9 (Use configured Admittance interface order (#2677))

    for (const auto & type : command_interface_types_)
    {
<<<<<<< HEAD
      auto command_itf = std::make_shared<hardware_interface::CommandInterface>(
        joint_names_[i], command_interface_types_[0]);
      std::ignore = command_itf->set_value(joint_command_values_[i]);
      command_itfs_.emplace_back(command_itf);
      command_ifs.emplace_back(command_itfs_.back(), nullptr);
=======
      for (size_t i = 0; i < joint_names_.size(); ++i)
      {
        auto command_itf =
          std::make_shared<hardware_interface::CommandInterface>(joint_names_[i], type);
        std::ignore = command_itf->set_value(joint_command_values_[i]);
        command_itfs_.emplace_back(command_itf);
        loaned_command_ifs.emplace_back(command_itfs_.back(), nullptr);
      }
>>>>>>> 273dfc9 (Use configured Admittance interface order (#2677))
    }

    auto sc_fts = semantic_components::ForceTorqueSensor(ft_sensor_name_);
    const auto fts_state_names = sc_fts.get_state_interface_names();
    std::vector<hardware_interface::LoanedStateInterface> state_ifs;

    const size_t num_state_ifs =
      joint_names_.size() * state_interface_types_.size() + fts_state_names.size();
    state_itfs_.reserve(num_state_ifs);
    state_ifs.reserve(num_state_ifs);

    for (const auto & type : state_interface_types_)
    {
<<<<<<< HEAD
      auto state_itf = std::make_shared<hardware_interface::StateInterface>(
        joint_names_[i], state_interface_types_[0]);
      std::ignore = state_itf->set_value(joint_state_values_[i]);
      state_itfs_.emplace_back(state_itf);
      state_ifs.emplace_back(state_itfs_.back(), nullptr);
=======
      for (size_t i = 0; i < joint_names_.size(); ++i)
      {
        auto state_itf =
          std::make_shared<hardware_interface::StateInterface>(joint_names_[i], type);
        // distinct values per type, to detect mixed-up interfaces
        const double scale = type == "position" ? 1.0 : (type == "velocity" ? 0.1 : 0.01);
        std::ignore = state_itf->set_value(scale * joint_state_values_[i]);
        state_itfs_.emplace_back(state_itf);
        loaned_state_ifs.emplace_back(state_itfs_.back(), nullptr);
      }
>>>>>>> 273dfc9 (Use configured Admittance interface order (#2677))
    }

    const std::vector<std::string> fts_itf_names = {"force.x",  "force.y",  "force.z",
                                                    "torque.x", "torque.y", "torque.z"};

    for (auto i = 0u; i < fts_state_names.size(); ++i)
    {
      auto fts_state_itf =
        std::make_shared<hardware_interface::StateInterface>(ft_sensor_name_, fts_itf_names[i]);
      std::ignore = fts_state_itf->set_value(fts_state_values_[i]);
      state_itfs_.emplace_back(fts_state_itf);
      state_ifs.emplace_back(state_itfs_.back(), nullptr);
    }

    controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
  }

  void broadcast_tfs()
  {
    tf2_ros::TransformBroadcaster br(test_broadcaster_node_);
    geometry_msgs::msg::TransformStamped transform_stamped;

    transform_stamped.header.stamp = test_broadcaster_node_->now();
    transform_stamped.header.frame_id = fixed_world_frame_;
    transform_stamped.transform.translation.x = 1.3;
    transform_stamped.transform.translation.y = 0.5;
    transform_stamped.transform.translation.z = 0.5;
    transform_stamped.transform.rotation.x = 0;
    transform_stamped.transform.rotation.y = 0;
    transform_stamped.transform.rotation.z = 0;
    transform_stamped.transform.rotation.w = 1;

    transform_stamped.child_frame_id = ik_base_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.child_frame_id = ik_tip_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.header.frame_id = ik_tip_frame_;
    transform_stamped.transform.translation.x = 0;
    transform_stamped.transform.translation.y = 0;
    transform_stamped.transform.translation.z = 0;
    transform_stamped.transform.rotation.x = 0;
    transform_stamped.transform.rotation.y = 0;
    transform_stamped.transform.rotation.z = 0;
    transform_stamped.transform.rotation.w = 1;

    transform_stamped.child_frame_id = control_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.transform.translation.z = 0.05;
    transform_stamped.child_frame_id = sensor_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.transform.translation.z = 0.2;
    transform_stamped.child_frame_id = endeffector_frame_;
    br.sendTransform(transform_stamped);
  }

  void subscribe_and_get_messages(ControllerStateMsg & msg)
  {
    // create a new subscriber
    ControllerStateMsg::ConstSharedPtr received_msg;
    auto subs_callback = [&](const ControllerStateMsg::ConstSharedPtr cb_msg)
    { received_msg = cb_msg; };
    auto subscription = test_subscription_node_->create_subscription<ControllerStateMsg>(
      "/test_admittance_controller/status", 10, subs_callback);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(test_subscription_node_->get_node_base_interface());

    // call update to publish the test value
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);

    // wait for message to be passed
    const auto timeout = std::chrono::milliseconds{5};
    const auto until = test_subscription_node_->get_clock()->now() + timeout;
    while (!received_msg && test_subscription_node_->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }

    ASSERT_TRUE(received_msg);

    // take message from subscription
    msg = *received_msg;
  }

  void publish_commands()
  {
    auto wait_for_topic = [&](const auto topic_name)
    {
      size_t wait_count = 0;
      while (command_publisher_node_->count_subscribers(topic_name) == 0)
      {
        if (wait_count >= 5)
        {
          auto error_msg =
            std::string("publishing to ") + topic_name + " but no node subscribes to it";
          throw std::runtime_error(error_msg);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        ++wait_count;
      }
    };

    // TODO(destogl): comment in when using unified mode
    //     if (controller_->admittance_->unified_mode_) {
    //       wait_for_topic(force_command_publisher_->get_topic_name());
    //     }

    //    wait_for_topic(pose_command_publisher_->get_topic_name());

    ControllerCommandWrenchMsg force_msg;
    force_msg.header.frame_id = sensor_frame_;
    force_msg.wrench.force.x = 0.1;
    force_msg.wrench.force.y = 0.2;
    force_msg.wrench.force.z = 0.3;
    force_msg.wrench.torque.x = 3.1;
    force_msg.wrench.torque.y = 3.2;
    force_msg.wrench.torque.z = 3.3;

    ControllerCommandPoseMsg pose_msg;
    pose_msg.header.frame_id = endeffector_frame_;
    pose_msg.pose.position.x = 0.1;
    pose_msg.pose.position.y = 0.2;
    pose_msg.pose.position.z = 0.3;
    pose_msg.pose.orientation.x = 0;
    pose_msg.pose.orientation.y = 0;
    pose_msg.pose.orientation.z = 0;
    pose_msg.pose.orientation.w = 1;

    // TODO(destogl): comment in when using unified mode
    //     if (controller_->admittance_->unified_mode_) {
    //       force_command_publisher_->publish(force_msg);
    //     }
    //    pose_command_publisher_->publish(pose_msg);

    wait_for_topic(joint_command_publisher_->get_topic_name());

    ControllerCommandJointMsg joint_msg;
    //    joint_msg.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint trajectory_point;
    auto num_joints = joint_names_.size();
    trajectory_point.positions.reserve(num_joints);
    trajectory_point.velocities.resize(num_joints, 0.0);
    for (auto index = 0u; index < num_joints; ++index)
    {
      trajectory_point.positions.emplace_back(joint_state_values_[index]);
    }
    joint_msg = trajectory_point;

    joint_command_publisher_->publish(joint_msg);
  }

protected:
  // TODO(anyone): adjust the members as needed

  // Controller-related parameters
  const std::vector<std::string> joint_names_ = {"joint1", "joint2", "joint3",
                                                 "joint4", "joint5", "joint6"};
  std::vector<std::string> command_interface_types_ = {"position"};
  std::vector<std::string> state_interface_types_ = {"position"};
  const std::string ft_sensor_name_ = "ft_sensor_name";

  const std::string ik_base_frame_ = "base_link";
  const std::string ik_tip_frame_ = "tool0";
  const std::string control_frame_ = "tool0";
  const std::string endeffector_frame_ = "endeffector_frame";
  const std::string fixed_world_frame_ = "fixed_world_frame";
  const std::string sensor_frame_ = "link_6";

  const std::array<bool, 6> admittance_selected_axes_ = {{true, true, true, true, true, true}};
  const std::array<double, 6> admittance_mass_ = {{5.5, 6.6, 7.7, 8.8, 9.9, 10.10}};
  const std::array<double, 6> admittance_damping_ratio_ = {
    {2.828427, 2.828427, 2.828427, 2.828427, 2.828427, 2.828427}};
  const std::array<double, 6> admittance_stiffness_ = {{214.1, 214.2, 214.3, 214.4, 214.5, 214.6}};

  const std::array<double, 6> joint_command_values_ = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  const std::array<double, 6> joint_state_values_ = {{1.1, 2.2, 3.3, 4.4, 5.5, 6.6}};
  const std::array<double, 6> fts_state_values_ = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  std::vector<hardware_interface::StateInterface::SharedPtr> state_itfs_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_itfs_;

  // Test related parameters
  std::unique_ptr<TestableAdmittanceController> controller_;
  rclcpp::Node::SharedPtr command_publisher_node_;
  rclcpp::Publisher<ControllerCommandWrenchMsg>::SharedPtr force_command_publisher_;
  //  rclcpp::Publisher<ControllerCommandPoseMsg>::SharedPtr pose_command_publisher_;
  rclcpp::Publisher<ControllerCommandJointMsg>::SharedPtr joint_command_publisher_;
  rclcpp::Node::SharedPtr test_subscription_node_;
  rclcpp::Node::SharedPtr test_broadcaster_node_;
};

// From the tutorial: https://www.sandordargo.com/blog/2019/04/24/parameterized-testing-with-gtest
class AdmittanceControllerTestParameterizedMissingParameters
: public AdmittanceControllerTest,
  public ::testing::WithParamInterface<std::string>
{
public:
  virtual void SetUp()
  {
    AdmittanceControllerTest::SetUp();
    auto node = std::make_shared<rclcpp::Node>("test_admittance_controller");
    overrides_ = node->get_node_parameters_interface()->get_parameter_overrides();
  }

  static void TearDownTestCase() { AdmittanceControllerTest::TearDownTestCase(); }

protected:
  controller_interface::return_type SetUpController(const std::string & remove_name)
  {
    std::vector<rclcpp::Parameter> parameter_overrides;
    for (const auto & override : overrides_)
    {
      if (override.first != remove_name)
      {
        rclcpp::Parameter param(override.first, override.second);
        parameter_overrides.push_back(param);
      }
    }

    return AdmittanceControllerTest::SetUpController(
      "test_admittance_controller_no_overrides", parameter_overrides);
  }

  std::map<std::string, rclcpp::ParameterValue> overrides_;
};

// From the tutorial: https://www.sandordargo.com/blog/2019/04/24/parameterized-testing-with-gtest
class AdmittanceControllerTestParameterizedInvalidParameters
: public AdmittanceControllerTest,
  public ::testing::WithParamInterface<std::tuple<std::string, rclcpp::ParameterValue>>
{
public:
  virtual void SetUp() { AdmittanceControllerTest::SetUp(); }

  static void TearDownTestCase() { AdmittanceControllerTest::TearDownTestCase(); }

protected:
  controller_interface::return_type SetUpController()
  {
    auto param_name = std::get<0>(GetParam());
    auto param_value = std::get<1>(GetParam());
    std::vector<rclcpp::Parameter> parameter_overrides;
    rclcpp::Parameter param(param_name, param_value);
    parameter_overrides.push_back(param);
    return AdmittanceControllerTest::SetUpController(
      "test_admittance_controller", parameter_overrides);
  }
};

#endif  // TEST_ADMITTANCE_CONTROLLER_HPP_
