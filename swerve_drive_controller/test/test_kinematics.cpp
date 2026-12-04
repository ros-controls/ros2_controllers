// Copyright 2026 Mezael Docoy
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


#include <gmock/gmock.h>

#include <array>
#include <cmath>
#include <stdexcept>

#include "swerve_drive_controller/kinematics.hpp"

namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double TOLERANCE = 1e-9;

using swerve_drive_controller::Kinematics;

TEST(TestKinematics, rejects_invalid_geometry)
{
  EXPECT_THROW(Kinematics(0.0, 0.5, 0.1), std::invalid_argument);
  EXPECT_THROW(Kinematics(0.6, 0.0, 0.1), std::invalid_argument);
  EXPECT_THROW(Kinematics(0.6, 0.5, 0.0), std::invalid_argument);
}

TEST(TestKinematics, zero_twist_holds_current_steering)
{
  const Kinematics kinematics(0.6, 0.5, 0.1);
  const std::array<double, 4> steering_positions = {{0.1, -0.2, 0.3, -0.4}};

  const auto commands =
    kinematics.calculate(0.0, 0.0, 0.0, steering_positions);

  for (size_t index = 0; index < commands.size(); ++index) {
    EXPECT_DOUBLE_EQ(commands[index].drive_velocity, 0.0);
    EXPECT_DOUBLE_EQ(
      commands[index].steering_position,
      steering_positions[index]);
  }
}

TEST(TestKinematics, forward_motion)
{
  const Kinematics kinematics(0.6, 0.5, 0.1);
  const std::array<double, 4> steering_positions = {{0.0, 0.0, 0.0, 0.0}};

  const auto commands =
    kinematics.calculate(1.0, 0.0, 0.0, steering_positions);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.drive_velocity, 10.0, TOLERANCE);
    EXPECT_NEAR(command.steering_position, 0.0, TOLERANCE);
  }
}

TEST(TestKinematics, lateral_motion)
{
  const Kinematics kinematics(0.6, 0.5, 0.1);
  const std::array<double, 4> steering_positions = {{
    PI * 0.5,
    PI * 0.5,
    PI * 0.5,
    PI * 0.5
  }};

  const auto commands =
    kinematics.calculate(0.0, 1.0, 0.0, steering_positions);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.drive_velocity, 10.0, TOLERANCE);
    EXPECT_NEAR(command.steering_position, PI * 0.5, TOLERANCE);
  }
}

TEST(TestKinematics, diagonal_motion)
{
  const Kinematics kinematics(0.6, 0.5, 0.1);
  const std::array<double, 4> steering_positions = {{
    PI * 0.25,
    PI * 0.25,
    PI * 0.25,
    PI * 0.25
  }};

  const auto commands =
    kinematics.calculate(1.0, 1.0, 0.0, steering_positions);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.drive_velocity, std::sqrt(2.0) * 10.0, TOLERANCE);
    EXPECT_NEAR(command.steering_position, PI * 0.25, TOLERANCE);
  }
}

TEST(TestKinematics, rotation_in_place)
{
  const double wheelbase = 0.6;
  const double wheel_track = 0.5;
  const double wheel_radius = 0.1;
  const Kinematics kinematics(wheelbase, wheel_track, wheel_radius);

  const double front_left_angle = std::atan2(
    wheelbase * 0.5, -wheel_track * 0.5);
  const double front_right_angle = std::atan2(
    wheelbase * 0.5, wheel_track * 0.5);
  const double rear_left_angle = std::atan2(
    -wheelbase * 0.5, -wheel_track * 0.5);
  const double rear_right_angle = std::atan2(
    -wheelbase * 0.5, wheel_track * 0.5);

  const std::array<double, 4> steering_positions = {{
    front_left_angle,
    front_right_angle,
    rear_left_angle,
    rear_right_angle
  }};

  const auto commands =
    kinematics.calculate(0.0, 0.0, 1.0, steering_positions);

  const double expected_velocity =
    std::hypot(wheelbase * 0.5, wheel_track * 0.5) / wheel_radius;

  EXPECT_NEAR(commands[0].drive_velocity, expected_velocity, TOLERANCE);
  EXPECT_NEAR(commands[1].drive_velocity, expected_velocity, TOLERANCE);
  EXPECT_NEAR(commands[2].drive_velocity, expected_velocity, TOLERANCE);
  EXPECT_NEAR(commands[3].drive_velocity, expected_velocity, TOLERANCE);

  EXPECT_NEAR(commands[0].steering_position, front_left_angle, TOLERANCE);
  EXPECT_NEAR(commands[1].steering_position, front_right_angle, TOLERANCE);
  EXPECT_NEAR(commands[2].steering_position, rear_left_angle, TOLERANCE);
  EXPECT_NEAR(commands[3].steering_position, rear_right_angle, TOLERANCE);
}

TEST(TestKinematics, reverses_wheel_to_reduce_steering_motion)
{
  const Kinematics kinematics(0.6, 0.5, 0.1);
  const std::array<double, 4> steering_positions = {{PI, PI, PI, PI}};

  const auto commands =
    kinematics.calculate(1.0, 0.0, 0.0, steering_positions);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.drive_velocity, -10.0, TOLERANCE);
    EXPECT_NEAR(command.steering_position, PI, TOLERANCE);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
