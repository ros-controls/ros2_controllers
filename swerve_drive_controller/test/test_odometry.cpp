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

#include "swerve_drive_controller/odometry.hpp"

namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double TOLERANCE = 1e-9;

using swerve_drive_controller::Odometry;
using swerve_drive_controller::SwerveModuleState;

TEST(TestOdometry, rejects_invalid_geometry)
{
  EXPECT_THROW(Odometry(0.0, 0.5, 0.1), std::invalid_argument);
  EXPECT_THROW(Odometry(0.6, 0.0, 0.1), std::invalid_argument);
  EXPECT_THROW(Odometry(0.6, 0.5, 0.0), std::invalid_argument);
}

TEST(TestOdometry, rejects_negative_period)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const std::array<SwerveModuleState, 4> states = {{
    {0.0, 0.0},
    {0.0, 0.0},
    {0.0, 0.0},
    {0.0, 0.0}
  }};

  EXPECT_THROW(odometry.update(states, -0.01), std::invalid_argument);
}

TEST(TestOdometry, stopped_modules_produce_zero_motion)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const std::array<SwerveModuleState, 4> states = {{
    {0.0, 0.1},
    {0.0, -0.2},
    {0.0, 0.3},
    {0.0, -0.4}
  }};

  odometry.update(states, 1.0);

  EXPECT_DOUBLE_EQ(odometry.linear_x(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.linear_y(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.angular_z(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.x(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.y(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.heading(), 0.0);
}

TEST(TestOdometry, forward_motion)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const std::array<SwerveModuleState, 4> states = {{
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0}
  }};

  odometry.update(states, 1.0);

  EXPECT_NEAR(odometry.linear_x(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.linear_y(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.angular_z(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.x(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.y(), 0.0, TOLERANCE);
}

TEST(TestOdometry, lateral_motion)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const std::array<SwerveModuleState, 4> states = {{
    {10.0, PI * 0.5},
    {10.0, PI * 0.5},
    {10.0, PI * 0.5},
    {10.0, PI * 0.5}
  }};

  odometry.update(states, 1.0);

  EXPECT_NEAR(odometry.linear_x(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.linear_y(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.angular_z(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.x(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.y(), 1.0, TOLERANCE);
}

TEST(TestOdometry, diagonal_motion)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const double wheel_velocity = std::sqrt(2.0) * 10.0;

  const std::array<SwerveModuleState, 4> states = {{
    {wheel_velocity, PI * 0.25},
    {wheel_velocity, PI * 0.25},
    {wheel_velocity, PI * 0.25},
    {wheel_velocity, PI * 0.25}
  }};

  odometry.update(states, 1.0);

  EXPECT_NEAR(odometry.linear_x(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.linear_y(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.angular_z(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.x(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.y(), 1.0, TOLERANCE);
}

TEST(TestOdometry, rotation_in_place)
{
  const double wheelbase = 0.6;
  const double wheel_track = 0.5;
  const double wheel_radius = 0.1;

  Odometry odometry(wheelbase, wheel_track, wheel_radius);

  const double wheel_velocity =
    std::hypot(wheelbase * 0.5, wheel_track * 0.5) / wheel_radius;

  const std::array<SwerveModuleState, 4> states = {{
    {wheel_velocity, std::atan2(wheelbase * 0.5, -wheel_track * 0.5)},
    {wheel_velocity, std::atan2(wheelbase * 0.5, wheel_track * 0.5)},
    {wheel_velocity, std::atan2(-wheelbase * 0.5, -wheel_track * 0.5)},
    {wheel_velocity, std::atan2(-wheelbase * 0.5, wheel_track * 0.5)}
  }};

  odometry.update(states, 1.0);

  EXPECT_NEAR(odometry.linear_x(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.linear_y(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.angular_z(), 1.0, TOLERANCE);
  EXPECT_NEAR(odometry.x(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.y(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.heading(), 1.0, TOLERANCE);
}

TEST(TestOdometry, integrates_body_velocity_in_world_frame)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const double wheel_velocity =
    std::hypot(0.6 * 0.5, 0.5 * 0.5) / 0.1;

  const std::array<SwerveModuleState, 4> rotation_states = {{
    {wheel_velocity, std::atan2(0.6 * 0.5, -0.5 * 0.5)},
    {wheel_velocity, std::atan2(0.6 * 0.5, 0.5 * 0.5)},
    {wheel_velocity, std::atan2(-0.6 * 0.5, -0.5 * 0.5)},
    {wheel_velocity, std::atan2(-0.6 * 0.5, 0.5 * 0.5)}
  }};

  odometry.update(rotation_states, PI * 0.5);

  const std::array<SwerveModuleState, 4> forward_states = {{
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0}
  }};

  odometry.update(forward_states, 1.0);

  EXPECT_NEAR(odometry.heading(), PI * 0.5, TOLERANCE);
  EXPECT_NEAR(odometry.x(), 0.0, TOLERANCE);
  EXPECT_NEAR(odometry.y(), 1.0, TOLERANCE);
}

TEST(TestOdometry, reset_clears_pose_and_velocity)
{
  Odometry odometry(0.6, 0.5, 0.1);

  const std::array<SwerveModuleState, 4> states = {{
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0},
    {10.0, 0.0}
  }};

  odometry.update(states, 1.0);
  odometry.reset();

  EXPECT_DOUBLE_EQ(odometry.x(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.y(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.heading(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.linear_x(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.linear_y(), 0.0);
  EXPECT_DOUBLE_EQ(odometry.angular_z(), 0.0);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
