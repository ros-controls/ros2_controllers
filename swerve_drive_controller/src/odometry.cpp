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


#include "swerve_drive_controller/odometry.hpp"

#include <cmath>
#include <stdexcept>

namespace swerve_drive_controller
{

Odometry::Odometry(double wheelbase, double wheel_track, double wheel_radius)
: wheelbase_(wheelbase),
  wheel_track_(wheel_track),
  wheel_radius_(wheel_radius)
{
  if (wheelbase_ <= 0.0 || wheel_track_ <= 0.0 || wheel_radius_ <= 0.0) {
    throw std::invalid_argument("Swerve geometry values must be greater than zero.");
  }
}

void Odometry::reset()
{
  x_ = 0.0;
  y_ = 0.0;
  heading_ = 0.0;
  linear_x_ = 0.0;
  linear_y_ = 0.0;
  angular_z_ = 0.0;
}

void Odometry::update(
  const std::array<SwerveModuleState, MODULE_COUNT> & module_states,
  double period)
{
  if (period < 0.0) {
    throw std::invalid_argument("Odometry update period must not be negative.");
  }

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

  linear_x_ = 0.0;
  linear_y_ = 0.0;
  angular_z_ = 0.0;

  double angular_numerator = 0.0;
  double angular_denominator = 0.0;

  for (size_t index = 0; index < MODULE_COUNT; ++index) {
    const double wheel_speed =
      module_states[index].drive_velocity * wheel_radius_;

    const double velocity_x =
      wheel_speed * std::cos(module_states[index].steering_position);

    const double velocity_y =
      wheel_speed * std::sin(module_states[index].steering_position);

    linear_x_ += velocity_x;
    linear_y_ += velocity_y;

    angular_numerator +=
      -module_y[index] * velocity_x +
      module_x[index] * velocity_y;

    angular_denominator +=
      module_x[index] * module_x[index] +
      module_y[index] * module_y[index];
  }

  linear_x_ /= static_cast<double>(MODULE_COUNT);
  linear_y_ /= static_cast<double>(MODULE_COUNT);
  angular_z_ = angular_numerator / angular_denominator;

  const double heading_midpoint = heading_ + angular_z_ * period * 0.5;

  x_ +=
    (linear_x_ * std::cos(heading_midpoint) -
    linear_y_ * std::sin(heading_midpoint)) * period;

  y_ +=
    (linear_x_ * std::sin(heading_midpoint) +
    linear_y_ * std::cos(heading_midpoint)) * period;

  heading_ = normalize_angle(heading_ + angular_z_ * period);
}

double Odometry::x() const
{
  return x_;
}

double Odometry::y() const
{
  return y_;
}

double Odometry::heading() const
{
  return heading_;
}

double Odometry::linear_x() const
{
  return linear_x_;
}

double Odometry::linear_y() const
{
  return linear_y_;
}

double Odometry::angular_z() const
{
  return angular_z_;
}

double Odometry::normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace swerve_drive_controller
