// Copyright (C) 2025 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//         http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Authors: Julia Jia

#define _USE_MATH_DEFINES

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <memory>

#include "admittance_controller/admittance_rule.hpp"
#include "kinematics_interface/kinematics_interface.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"

namespace admittance_controller
{
namespace test
{

// Type aliases for Eigen types to avoid comma issues in MOCK_METHOD
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Jacobian6xN = Eigen::Matrix<double, 6, Eigen::Dynamic>;
using JacobianNx6 = Eigen::Matrix<double, Eigen::Dynamic, 6>;

// Mock kinematics interface for testing admittance rule without real robot kinematics
// Uses identity transformations to isolate mass matrix transformation logic
class MockKinematicsInterface : public kinematics_interface::KinematicsInterface
{
public:
  MOCK_METHOD(
    bool, initialize,
    (const std::string &, std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface>,
     const std::string &),
    (override));
  MOCK_METHOD(
    bool, calculate_link_transform,
    (const Eigen::VectorXd &, const std::string &, Eigen::Isometry3d &), (override));
  MOCK_METHOD(
    bool, convert_cartesian_deltas_to_joint_deltas,
    (const Eigen::VectorXd &, const Vector6d &, const std::string &, Eigen::VectorXd &),
    (override));
  MOCK_METHOD(
    bool, convert_joint_deltas_to_cartesian_deltas,
    (const Eigen::VectorXd &, const Eigen::VectorXd &, const std::string &, Vector6d &),
    (override));
  MOCK_METHOD(
    bool, calculate_jacobian, (const Eigen::VectorXd &, const std::string &, Jacobian6xN &),
    (override));
  MOCK_METHOD(
    bool, calculate_jacobian_inverse, (const Eigen::VectorXd &, const std::string &, JacobianNx6 &),
    (override));
  MOCK_METHOD(
    bool, calculate_frame_difference, (Vector7d &, Vector7d &, double, Vector6d &), (override));
};

// Testable AdmittanceRule exposes protected members for direct testing
class TestableAdmittanceRule : public AdmittanceRule
{
public:
  explicit TestableAdmittanceRule(
    const std::shared_ptr<admittance_controller::ParamListener> & parameter_handler)
  : AdmittanceRule(parameter_handler)
  {
  }

  // Expose protected members for testing
  using AdmittanceRule::calculate_admittance_rule;
  using AdmittanceRule::kinematics_;
  using AdmittanceRule::parameters_;
};

class MassMatrixTransformationTest : public ::testing::Test
{
protected:
  static void SetUpTestCase()
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestCase()
  {
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    // Initialize node with required parameters for admittance controller
    createNodeWithParameters();

    // Create admittance rule with mock kinematics
    param_listener_ = std::make_shared<admittance_controller::ParamListener>(node_);
    admittance_rule_ = std::make_unique<TestableAdmittanceRule>(param_listener_);

    // Inject mock kinematics interface
    auto mock_kinematics = std::make_unique<MockKinematicsInterface>();
    mock_kinematics_ptr_ = mock_kinematics.get();
    admittance_rule_->kinematics_ = std::move(mock_kinematics);
  }

private:
  // Creates ROS node and declares all required parameters
  void createNodeWithParameters()
  {
    std::vector<rclcpp::Parameter> params = {
      {"joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}},
      {"command_interfaces", std::vector<std::string>{"position"}},
      {"state_interfaces", std::vector<std::string>{"position", "velocity"}},
      {"chainable_command_interfaces", std::vector<std::string>{"position", "velocity"}},
      {"admittance.mass", std::vector<double>{1.0, 1.0, 1.0, 0.05, 0.05, 0.05}},
      {"admittance.stiffness", std::vector<double>{50.0, 50.0, 50.0, 1.0, 1.0, 1.0}},
      {"admittance.damping_ratio", std::vector<double>{0.7, 0.7, 0.7, 0.7, 0.7, 0.7}},
      {"admittance.selected_axes", std::vector<bool>{true, true, true, true, true, true}},
      {"admittance.joint_damping", 5.0},
      {"kinematics.plugin_name", std::string("kinematics_interface_kdl/KinematicsInterfaceKDL")},
      {"kinematics.plugin_package", std::string("kinematics_interface")},
      {"kinematics.base", std::string("base_link")},
      {"kinematics.tip", std::string("tool0")},
      {"ft_sensor.name", std::string("ft_sensor")},
      {"ft_sensor.frame.id", std::string("link_6")},
      {"ft_sensor.filter_coefficient", 0.05},
      {"control.frame.id", std::string("tool0")},
      {"fixed_world_frame.frame.id", std::string("base_link")},
      {"gravity_compensation.frame.id", std::string("tool0")},
      {"gravity_compensation.CoG.pos", std::vector<double>{0.0, 0.0, 0.0}},
      {"gravity_compensation.CoG.force", 0.0}};

    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    node_ = std::make_shared<rclcpp::Node>("test_node", options);

    // Ensure all parameters are properly declared
    for (const auto & param : params)
    {
      if (!node_->has_parameter(param.get_name()))
      {
        node_->declare_parameter(param.get_name(), param.get_parameter_value());
      }
    }
  }

protected:
  // Configure mock kinematics with a deterministic link transform.
  void setupMockKinematics(const Eigen::Isometry3d & link_transform = Eigen::Isometry3d::Identity())
  {
    EXPECT_CALL(
      *mock_kinematics_ptr_, calculate_link_transform(::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [link_transform](
            const Eigen::VectorXd &, const std::string &, Eigen::Isometry3d & transform) -> bool
          {
            transform = link_transform;
            return true;
          }));

    // Use identity Jacobian: cartesian deltas = joint deltas
    // This allows mass matrix effects to propagate directly to joint space
    EXPECT_CALL(
      *mock_kinematics_ptr_, convert_cartesian_deltas_to_joint_deltas(
                               ::testing::_, ::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [](
            const Eigen::VectorXd &, const Vector6d & cartesian_deltas, const std::string &,
            Eigen::VectorXd & joint_deltas) -> bool
          {
            joint_deltas = cartesian_deltas;
            return true;
          }));

    // Mock inverse kinematics: convert joint space back to Cartesian space
    // Used by admittance rule to update admittance_velocity from joint_vel
    EXPECT_CALL(
      *mock_kinematics_ptr_, convert_joint_deltas_to_cartesian_deltas(
                               ::testing::_, ::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [](
            const Eigen::VectorXd &, const Eigen::VectorXd & joint_deltas, const std::string &,
            Vector6d & cartesian_deltas) -> bool
          {
            cartesian_deltas = joint_deltas;
            return true;
          }));
  }

  // Create admittance state with specified parameters
  AdmittanceState createAdmittanceState(
    const Eigen::Matrix3d & rot_base_control, const Vector6d & mass, const Vector6d & stiffness,
    const Vector6d & damping, const Vector6d & wrench_base)
  {
    AdmittanceState state(6);
    state.rot_base_control = rot_base_control;
    state.mass = mass;

    // Calculate inverse mass for admittance dynamics
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      state.mass_inv[i] = 1.0 / state.mass[i];
    }

    state.stiffness = stiffness;
    state.damping = damping;
    state.selected_axes = Vector6d::Ones();  // All axes active
    state.current_joint_pos = Eigen::VectorXd::Zero(6);
    state.joint_pos = Eigen::VectorXd::Zero(6);
    state.joint_vel = Eigen::VectorXd::Zero(6);
    state.joint_acc = Eigen::VectorXd::Zero(6);
    state.admittance_velocity = Vector6d::Zero();
    state.admittance_acceleration = Vector6d::Zero();
    state.wrench_base = wrench_base;
    state.ref_trans_base_ft = Eigen::Isometry3d::Identity();
    state.ft_sensor_frame = "link_6";

    return state;
  }

  // Get rotation matrix that maps control z-axis to base x-axis
  // This tests that mass in control frame correctly affects motion in base frame
  Eigen::Matrix3d getControlFrameRotation()
  {
    // 90 degree rotation around Y axis: control z -> base x
    return Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
  }

  // Helper to create standard parameters for tests
  Vector6d createTranslationalParameters(double x, double y, double z)
  {
    Vector6d params;
    params << x, y, z, DEFAULT_ROT_VALUE, DEFAULT_ROT_VALUE, DEFAULT_ROT_VALUE;
    return params;
  }

  // Test parameters - organized by domain
  static constexpr double DEFAULT_DT = 0.01;  // Time step for integration

  // Translational dynamics
  static constexpr double DEFAULT_MASS = 1.0;
  static constexpr double HIGH_MASS = 100.0;
  static constexpr double DEFAULT_STIFFNESS = 50.0;
  static constexpr double DEFAULT_DAMPING = 10.0;
  static constexpr double DEFAULT_FORCE = 5.0;

  // Rotational dynamics (typically smaller values)
  static constexpr double DEFAULT_ROT_VALUE = 0.1;  // Generic rotational parameter
  static constexpr double DEFAULT_ROT_MASS = 0.05;
  static constexpr double DEFAULT_ROT_STIFFNESS = 1.0;
  static constexpr double DEFAULT_ROT_DAMPING = 0.1;

  // Test fixture members
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<admittance_controller::ParamListener> param_listener_;
  std::unique_ptr<TestableAdmittanceRule> admittance_rule_;
  MockKinematicsInterface * mock_kinematics_ptr_;
};

// Verify that calculate_admittance_rule succeeds with rotated control frame
// and produces motion when force is applied
// cppcheck-suppress syntaxError
// To suppress the warning reported by cppcheck for complex macro expansion
TEST_F(MassMatrixTransformationTest, mass_matrix_transformation_consistency)
{
  // Setup: Control frame rotated so control z-axis aligns with base x-axis
  Eigen::Matrix3d rot_base_control = getControlFrameRotation();

  // High mass in control z-direction (which maps to base x-direction)
  Vector6d mass = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS);
  Vector6d stiffness =
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS);
  Vector6d damping =
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING);

  // Force applied in base x-direction
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;

  AdmittanceState state = createAdmittanceState(rot_base_control, mass, stiffness, damping, wrench);
  setupMockKinematics();

  // Execute
  bool success = admittance_rule_->calculate_admittance_rule(state, DEFAULT_DT);

  // Verify
  EXPECT_TRUE(success) << "calculate_admittance_rule should succeed with rotated control frame";
  EXPECT_GT(state.joint_pos.norm(), 0.0) << "Should produce motion when force is applied";
}

TEST(AdmittanceStateTest, initializes_admittance_position_to_identity)
{
  const AdmittanceState state(6);

  EXPECT_TRUE(state.admittance_position.matrix().isApprox(Eigen::Isometry3d::Identity().matrix()));
}

TEST_F(MassMatrixTransformationTest, updates_admittance_position_from_relative_transform)
{
  Eigen::Isometry3d reference_transform = Eigen::Isometry3d::Identity();
  reference_transform.translation() = Eigen::Vector3d(-0.4, 0.5, 0.2);
  reference_transform.linear() =
    Eigen::AngleAxisd(-M_PI / 6.0, Eigen::Vector3d::UnitY()).toRotationMatrix();

  Eigen::Isometry3d desired_transform = Eigen::Isometry3d::Identity();
  desired_transform.translation() = Eigen::Vector3d(0.1, -0.2, 0.3);
  desired_transform.linear() =
    Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d expected_relative_transform = Eigen::Isometry3d::Identity();
  expected_relative_transform.translation() =
    desired_transform.translation() - reference_transform.translation();
  expected_relative_transform.linear() =
    desired_transform.rotation() * reference_transform.rotation().transpose();

  const Vector6d mass = Vector6d::Ones();
  const Vector6d stiffness = Vector6d::Zero();
  const Vector6d damping = Vector6d::Zero();
  const Vector6d wrench = Vector6d::Zero();

  AdmittanceState state =
    createAdmittanceState(Eigen::Matrix3d::Identity(), mass, stiffness, damping, wrench);
  state.ref_trans_base_ft = reference_transform;

  // Use a sentinel to verify that calculate_admittance_rule updates the field.
  state.admittance_position = Eigen::Isometry3d::Identity();
  state.admittance_position.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);

  setupMockKinematics(desired_transform);

  ASSERT_TRUE(admittance_rule_->calculate_admittance_rule(state, DEFAULT_DT));
  EXPECT_TRUE(state.admittance_position.matrix().isApprox(expected_relative_transform.matrix()));
}

// Verify that higher mass in control frame results in less motion
// Physics expectation: F = ma, so higher mass -> lower acceleration -> less motion
TEST_F(MassMatrixTransformationTest, mass_affects_motion_in_rotated_frame)
{
  // Setup: Control frame rotated so control z-axis aligns with base x-axis
  Eigen::Matrix3d rot_base_control = getControlFrameRotation();

  Vector6d stiffness =
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS);
  Vector6d damping =
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING);

  // Force applied in base x-direction
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;

  // Case 1: Low mass in control z-direction
  Vector6d mass_low = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS);
  AdmittanceState state_low =
    createAdmittanceState(rot_base_control, mass_low, stiffness, damping, wrench);

  // Case 2: High mass in control z-direction
  Vector6d mass_high = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS);
  AdmittanceState state_high =
    createAdmittanceState(rot_base_control, mass_high, stiffness, damping, wrench);

  setupMockKinematics();

  // Execute
  bool success_low = admittance_rule_->calculate_admittance_rule(state_low, DEFAULT_DT);
  bool success_high = admittance_rule_->calculate_admittance_rule(state_high, DEFAULT_DT);

  // Verify both succeed
  EXPECT_TRUE(success_low) << "Low mass case should succeed";
  EXPECT_TRUE(success_high) << "High mass case should succeed";

  // Verify physics: higher mass -> less motion
  double motion_low = state_low.joint_pos.norm();
  double motion_high = state_high.joint_pos.norm();

  EXPECT_GT(motion_low, motion_high) << "Higher mass should result in smaller motion (F=ma)";
}

// Verify mass matrix transformation from control frame to base frame
// Test scenario: With control frame rotated (control z -> base x), varying the mass
// in control z should affect the response to force applied in base x direction
TEST_F(MassMatrixTransformationTest, mass_transformation_affects_base_frame_response)
{
  // Setup: Control frame rotated 90° around Y-axis
  // This means control z-axis is aligned with base x-axis
  Eigen::Matrix3d rot_base_control = getControlFrameRotation();

  Vector6d stiffness =
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS);
  Vector6d damping =
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING);

  // Force applied in base x-direction
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;

  setupMockKinematics();

  // Case 1: Low mass in control z (which is aligned with base x)
  Vector6d mass_low = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS);
  AdmittanceState state_low =
    createAdmittanceState(rot_base_control, mass_low, stiffness, damping, wrench);
  bool success_low = admittance_rule_->calculate_admittance_rule(state_low, DEFAULT_DT);
  EXPECT_TRUE(success_low) << "Low mass case should succeed";

  // Case 2: High mass in control z (which is aligned with base x)
  Vector6d mass_high = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS);
  AdmittanceState state_high =
    createAdmittanceState(rot_base_control, mass_high, stiffness, damping, wrench);
  bool success_high = admittance_rule_->calculate_admittance_rule(state_high, DEFAULT_DT);
  EXPECT_TRUE(success_high) << "High mass case should succeed";

  // Verify the transformation is working correctly
  double motion_low = state_low.joint_pos.norm();
  double motion_high = state_high.joint_pos.norm();

  // Key assertion: Mass in control z affects motion when force is in base x
  // This proves the mass matrix is correctly transformed from control to base frame
  EXPECT_GT(motion_low, motion_high)
    << "Mass in control z should affect response to force in base x, "
    << "demonstrating correct mass matrix transformation";

  // Sanity checks: both cases should produce non-zero motion
  EXPECT_GT(motion_low, 0.0) << "Low mass should produce measurable motion";
  EXPECT_GT(motion_high, 0.0) << "High mass should still produce some motion";
}

class GravityCompensationTiltedFrameTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  static Eigen::Matrix3d rpyToRotation(double roll, double pitch, double yaw)
  {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
  }

  void createRule(
    const double cog_force, const std::vector<double> & cog_pos = {0.0, 0.0, 0.0},
    const double filter_coeff = 1.0)
  {
    std::vector<rclcpp::Parameter> params = {
      {"joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}},
      {"command_interfaces", std::vector<std::string>{"position"}},
      {"state_interfaces", std::vector<std::string>{"position", "velocity"}},
      {"chainable_command_interfaces", std::vector<std::string>{"position", "velocity"}},
      {"admittance.mass", std::vector<double>{1.0, 1.0, 1.0, 0.05, 0.05, 0.05}},
      {"admittance.stiffness", std::vector<double>{50.0, 50.0, 50.0, 1.0, 1.0, 1.0}},
      {"admittance.damping_ratio", std::vector<double>{0.7, 0.7, 0.7, 0.7, 0.7, 0.7}},
      {"admittance.selected_axes", std::vector<bool>{true, true, true, true, true, true}},
      {"admittance.joint_damping", 5.0},
      {"kinematics.plugin_name", std::string("kinematics_interface_kdl/KinematicsInterfaceKDL")},
      {"kinematics.plugin_package", std::string("kinematics_interface")},
      {"kinematics.base", std::string("base_link")},
      {"kinematics.tip", std::string("tool0")},
      {"ft_sensor.name", std::string("ft_sensor")},
      {"ft_sensor.frame.id", std::string("ft_sensor_frame")},
      {"ft_sensor.filter_coefficient", filter_coeff},
      {"control.frame.id", std::string("tool0")},
      {"fixed_world_frame.frame.id", std::string("world")},
      {"gravity_compensation.frame.id", std::string("cog_frame")},
      {"gravity_compensation.CoG.pos", cog_pos},
      {"gravity_compensation.CoG.force", cog_force}};

    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    node_ = std::make_shared<rclcpp::Node>("test_gravity_comp_node", options);

    param_listener_ = std::make_shared<admittance_controller::ParamListener>(node_);
    admittance_rule_ = std::make_unique<TestableAdmittanceRule>(param_listener_);

    auto mock_kinematics = std::make_unique<MockKinematicsInterface>();
    mock_kinematics_ptr_ = mock_kinematics.get();
    admittance_rule_->kinematics_ = std::move(mock_kinematics);
  }

  void setupFrameTransforms(
    const Eigen::Matrix3d & rot_world_base,
    const Eigen::Matrix3d & rot_base_ft = Eigen::Matrix3d::Identity(),
    const Eigen::Matrix3d & rot_base_cog = Eigen::Matrix3d::Identity(),
    const Eigen::Matrix3d & rot_base_control = Eigen::Matrix3d::Identity())
  {
    // calculate_link_transform returns T_base_link (maps link vectors to kinematics.base).
    // For fixed_world_frame, T_base_world has rotation R_base_world = R_world_base^T.
    const Eigen::Matrix3d rot_base_world = rot_world_base.transpose();

    EXPECT_CALL(
      *mock_kinematics_ptr_, calculate_link_transform(::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [rot_base_world, rot_base_ft, rot_base_cog, rot_base_control](
            const Eigen::VectorXd &, const std::string & link_name,
            Eigen::Isometry3d & transform) -> bool
          {
            transform.setIdentity();
            if (link_name == "world")
            {
              transform.linear() = rot_base_world;
            }
            else if (link_name == "ft_sensor_frame")
            {
              transform.linear() = rot_base_ft;
            }
            else if (link_name == "cog_frame")
            {
              transform.linear() = rot_base_cog;
            }
            else if (link_name == "tool0")
            {
              transform.linear() = rot_base_control;
            }
            return true;
          }));

    EXPECT_CALL(
      *mock_kinematics_ptr_, convert_cartesian_deltas_to_joint_deltas(
                               ::testing::_, ::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [](
            const Eigen::VectorXd &, const Vector6d & cartesian_deltas, const std::string &,
            Eigen::VectorXd & joint_deltas) -> bool
          {
            joint_deltas = cartesian_deltas;
            return true;
          }));

    EXPECT_CALL(
      *mock_kinematics_ptr_, convert_joint_deltas_to_cartesian_deltas(
                               ::testing::_, ::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(
        ::testing::Invoke(
          [](
            const Eigen::VectorXd &, const Eigen::VectorXd & joint_deltas, const std::string &,
            Vector6d & cartesian_deltas) -> bool
          {
            cartesian_deltas = joint_deltas;
            return true;
          }));
  }

  static trajectory_msgs::msg::JointTrajectoryPoint makeZeroJointState()
  {
    trajectory_msgs::msg::JointTrajectoryPoint state;
    state.positions.assign(6, 0.0);
    state.velocities.assign(6, 0.0);
    state.accelerations.assign(6, 0.0);
    return state;
  }

  static geometry_msgs::msg::Wrench makeWrench(
    const Eigen::Vector3d & force, const Eigen::Vector3d & torque)
  {
    geometry_msgs::msg::Wrench wrench;
    wrench.force.x = force.x();
    wrench.force.y = force.y();
    wrench.force.z = force.z();
    wrench.torque.x = torque.x();
    wrench.torque.y = torque.y();
    wrench.torque.z = torque.z();
    return wrench;
  }

  static constexpr double TOL = 1e-9;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<admittance_controller::ParamListener> param_listener_;
  std::unique_ptr<TestableAdmittanceRule> admittance_rule_;
  MockKinematicsInterface * mock_kinematics_ptr_;
};

// Issue #2891: Base rolled 90 deg relative to fixed_world_frame (e.g., wall-mounted robot).
// A sensor measuring exactly the 10 N tool weight must cancel to 0 N (not double to -20 N).
TEST_F(GravityCompensationTiltedFrameTest, gravity_compensation_cancels_weight_at_roll_90_deg)
{
  const double weight = 10.0;
  createRule(weight);

  // world -> rpy=(pi/2, 0, 0) -> base_link
  const Eigen::Matrix3d rot_world_base = rpyToRotation(M_PI / 2.0, 0.0, 0.0);
  setupFrameTransforms(rot_world_base);

  // Gravity (0, 0, -10) in world maps to (0, -10, 0) in base/sensor frame
  const Eigen::Vector3d force_sensor(0.0, -weight, 0.0);
  const auto measured_wrench = makeWrench(force_sensor, Eigen::Vector3d::Zero());

  const auto current_state = makeZeroJointState();
  const auto reference_state = makeZeroJointState();
  auto desired_state = makeZeroJointState();

  ASSERT_EQ(
    admittance_rule_->update(
      current_state, measured_wrench, reference_state, rclcpp::Duration::from_seconds(0.01),
      desired_state),
    controller_interface::return_type::OK);

  const auto & state_msg = admittance_rule_->get_controller_state();
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.x, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.y, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.z, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.x, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.y, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.z, 0.0, TOL);

  for (size_t i = 0; i < desired_state.positions.size(); ++i)
  {
    EXPECT_NEAR(desired_state.positions[i], reference_state.positions[i], TOL);
  }
}

// Base pitched 90 deg relative to fixed_world_frame: 10 N tool weight must cancel to 0 N.
TEST_F(GravityCompensationTiltedFrameTest, gravity_compensation_cancels_weight_at_pitch_90_deg)
{
  const double weight = 10.0;
  createRule(weight);

  // world -> rpy=(0, pi/2, 0) -> base_link
  const Eigen::Matrix3d rot_world_base = rpyToRotation(0.0, M_PI / 2.0, 0.0);
  setupFrameTransforms(rot_world_base);

  // Gravity (0, 0, -10) in world maps to (+10, 0, 0) in base/sensor frame
  const Eigen::Vector3d weight_world(0.0, 0.0, -weight);
  const Eigen::Vector3d force_sensor = rot_world_base.transpose() * weight_world;
  const auto measured_wrench = makeWrench(force_sensor, Eigen::Vector3d::Zero());

  const auto current_state = makeZeroJointState();
  const auto reference_state = makeZeroJointState();
  auto desired_state = makeZeroJointState();

  ASSERT_EQ(
    admittance_rule_->update(
      current_state, measured_wrench, reference_state, rclcpp::Duration::from_seconds(0.01),
      desired_state),
    controller_interface::return_type::OK);

  const auto & state_msg = admittance_rule_->get_controller_state();
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.x, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.y, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.force.z, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.x, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.y, 0.0, TOL);
  EXPECT_NEAR(state_msg.wrench_base.wrench.torque.z, 0.0, TOL);

  for (size_t i = 0; i < desired_state.positions.size(); ++i)
  {
    EXPECT_NEAR(desired_state.positions[i], reference_state.positions[i], TOL);
  }
}

// Combined roll/pitch/yaw tilt with non-zero CoG offset and rotated sensor/CoG frames,
// verifying both gravity force/torque cancellation and accurate external wrench transformation.
TEST_F(
  GravityCompensationTiltedFrameTest,
  gravity_compensation_and_external_wrench_with_combined_tilt_and_cog_offset)
{
  const double weight = 12.5;
  const Eigen::Vector3d cog_pos(0.1, -0.05, 0.2);
  createRule(weight, {cog_pos.x(), cog_pos.y(), cog_pos.z()});

  const Eigen::Matrix3d rot_world_base = rpyToRotation(M_PI / 3.0, -M_PI / 5.0, M_PI / 4.0);
  const Eigen::Matrix3d rot_base_ft = rpyToRotation(-M_PI / 6.0, M_PI / 4.0, M_PI / 3.0);
  const Eigen::Matrix3d rot_base_cog = rpyToRotation(M_PI / 5.0, M_PI / 7.0, -M_PI / 2.0);
  setupFrameTransforms(rot_world_base, rot_base_ft, rot_base_cog);

  const Eigen::Matrix3d rot_world_ft = rot_world_base * rot_base_ft;
  const Eigen::Matrix3d rot_world_cog = rot_world_base * rot_base_cog;

  const Eigen::Vector3d weight_world(0.0, 0.0, -weight);
  const Eigen::Vector3d gravity_torque_world = (rot_world_cog * cog_pos).cross(weight_world);

  // Case 1: Pure static gravity (force + torque) must cancel completely to zero
  const auto static_wrench = makeWrench(
    rot_world_ft.transpose() * weight_world, rot_world_ft.transpose() * gravity_torque_world);

  const auto current_state = makeZeroJointState();
  const auto reference_state = makeZeroJointState();
  auto desired_state = makeZeroJointState();

  ASSERT_EQ(
    admittance_rule_->update(
      current_state, static_wrench, reference_state, rclcpp::Duration::from_seconds(0.01),
      desired_state),
    controller_interface::return_type::OK);

  const auto & static_state = admittance_rule_->get_controller_state();
  EXPECT_NEAR(static_state.wrench_base.wrench.force.x, 0.0, TOL);
  EXPECT_NEAR(static_state.wrench_base.wrench.force.y, 0.0, TOL);
  EXPECT_NEAR(static_state.wrench_base.wrench.force.z, 0.0, TOL);
  EXPECT_NEAR(static_state.wrench_base.wrench.torque.x, 0.0, TOL);
  EXPECT_NEAR(static_state.wrench_base.wrench.torque.y, 0.0, TOL);
  EXPECT_NEAR(static_state.wrench_base.wrench.torque.z, 0.0, TOL);

  // Case 2: External wrench superimposed on tool gravity must match R_base_world * ext_world
  const Eigen::Vector3d ext_force_world(3.0, -4.5, 6.2);
  const Eigen::Vector3d ext_torque_world(-0.8, 1.4, -0.3);
  const auto loaded_wrench = makeWrench(
    rot_world_ft.transpose() * (weight_world + ext_force_world),
    rot_world_ft.transpose() * (gravity_torque_world + ext_torque_world));

  ASSERT_EQ(
    admittance_rule_->update(
      current_state, loaded_wrench, reference_state, rclcpp::Duration::from_seconds(0.01),
      desired_state),
    controller_interface::return_type::OK);

  const Eigen::Vector3d expected_force_base = rot_world_base.transpose() * ext_force_world;
  const Eigen::Vector3d expected_torque_base = rot_world_base.transpose() * ext_torque_world;
  const auto & loaded_state = admittance_rule_->get_controller_state();
  EXPECT_NEAR(loaded_state.wrench_base.wrench.force.x, expected_force_base.x(), TOL);
  EXPECT_NEAR(loaded_state.wrench_base.wrench.force.y, expected_force_base.y(), TOL);
  EXPECT_NEAR(loaded_state.wrench_base.wrench.force.z, expected_force_base.z(), TOL);
  EXPECT_NEAR(loaded_state.wrench_base.wrench.torque.x, expected_torque_base.x(), TOL);
  EXPECT_NEAR(loaded_state.wrench_base.wrench.torque.y, expected_torque_base.y(), TOL);
  EXPECT_NEAR(loaded_state.wrench_base.wrench.torque.z, expected_torque_base.z(), TOL);
}

}  // namespace test
}  // namespace admittance_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
