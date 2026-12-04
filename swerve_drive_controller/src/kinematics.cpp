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


#include "swerve_drive_controller/kinematics.hpp"

#include <cmath>
#include <stdexcept>

namespace swerve_drive_controller
{

namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double HALF_PI = PI * 0.5;
constexpr double ZERO_VELOCITY_THRESHOLD = 1e-9;

}  // namespace

Kinematics::Kinematics(double wheelbase, double wheel_track, double wheel_radius)
: wheelbase_(wheelbase),
  wheel_track_(wheel_track),
  wheel_radius_(wheel_radius)
{
  if (wheelbase_ <= 0.0 || wheel_track_ <= 0.0 || wheel_radius_ <= 0.0) {
    throw std::invalid_argument("Swerve geometry values must be greater than zero.");
  }
}

std::array<SwerveModuleCommand, Kinematics::MODULE_COUNT> Kinematics::calculate(
  double linear_x,
  double linear_y,
  double angular_z,
  const std::array<double, MODULE_COUNT> & current_steering_positions) const
{
  const double half_wheelbase = wheelbase_ * 0.5;
  const double half_wheel_track = wheel_track_ * 0.5;

  const std::array<double, MODULE_COUNT> module_x = {{
    half_wheelbase,
    half_wheelbase,
    -half_wheelbase,
    -half_wheelbase
  }};

  const std::array<double, MODULE_COUNT> module_y = {{
    half_wheel_track,
    -half_wheel_track,
    half_wheel_track,
    -half_wheel_track
  }};

  std::array<SwerveModuleCommand, MODULE_COUNT> commands;

  for (size_t index = 0; index < MODULE_COUNT; ++index) {
    const double velocity_x = linear_x - angular_z * module_y[index];
    const double velocity_y = linear_y + angular_z * module_x[index];
    const double linear_speed = std::hypot(velocity_x, velocity_y);

    if (linear_speed < ZERO_VELOCITY_THRESHOLD) {
      commands[index] = {0.0, current_steering_positions[index]};
      continue;
    }

    const double steering_position = std::atan2(velocity_y, velocity_x);
    const double drive_velocity = linear_speed / wheel_radius_;

    commands[index] = optimize(
      drive_velocity,
      steering_position,
      current_steering_positions[index]);
  }

  return commands;
}

double Kinematics::normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

SwerveModuleCommand Kinematics::optimize(
  double drive_velocity,
  double steering_position,
  double current_steering_position)
{
  const double steering_delta = normalize_angle(
    steering_position - current_steering_position);

  if (std::abs(steering_delta) <= HALF_PI) {
    return {
      drive_velocity,
      current_steering_position + steering_delta
    };
  }

  const double reversed_position = normalize_angle(steering_position + PI);
  const double reversed_delta = normalize_angle(
    reversed_position - current_steering_position);

  return {
    -drive_velocity,
    current_steering_position + reversed_delta
  };
}

}  // namespace swerve_drive_controller
