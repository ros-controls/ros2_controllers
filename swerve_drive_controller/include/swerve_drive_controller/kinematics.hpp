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


#ifndef SWERVE_DRIVE_CONTROLLER__KINEMATICS_HPP_
#define SWERVE_DRIVE_CONTROLLER__KINEMATICS_HPP_

#include <array>
#include <cstddef>

namespace swerve_drive_controller
{

struct SwerveModuleCommand
{
  double drive_velocity;
  double steering_position;
};

class Kinematics
{
public:
  static constexpr size_t MODULE_COUNT = 4;

  Kinematics(double wheelbase, double wheel_track, double wheel_radius);

  std::array<SwerveModuleCommand, MODULE_COUNT> calculate(
    double linear_x,
    double linear_y,
    double angular_z,
    const std::array<double, MODULE_COUNT> & current_steering_positions) const;

private:
  static double normalize_angle(double angle);

  static SwerveModuleCommand optimize(
    double drive_velocity,
    double steering_position,
    double current_steering_position);

  double wheelbase_;
  double wheel_track_;
  double wheel_radius_;
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__KINEMATICS_HPP_
