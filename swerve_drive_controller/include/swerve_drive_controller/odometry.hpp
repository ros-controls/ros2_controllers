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


#ifndef SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_
#define SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_

#include <array>
#include <cstddef>

namespace swerve_drive_controller
{

struct SwerveModuleState
{
  double drive_velocity;
  double steering_position;
};

class Odometry
{
public:
  static constexpr size_t MODULE_COUNT = 4;

  Odometry(double wheelbase, double wheel_track, double wheel_radius);

  void reset();

  void update(
    const std::array<SwerveModuleState, MODULE_COUNT> & module_states,
    double period);

  double x() const;
  double y() const;
  double heading() const;
  double linear_x() const;
  double linear_y() const;
  double angular_z() const;

private:
  static double normalize_angle(double angle);

  double wheelbase_;
  double wheel_track_;
  double wheel_radius_;

  double x_ = 0.0;
  double y_ = 0.0;
  double heading_ = 0.0;

  double linear_x_ = 0.0;
  double linear_y_ = 0.0;
  double angular_z_ = 0.0;
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_
