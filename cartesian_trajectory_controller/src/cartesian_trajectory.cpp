// Copyright (c) 2026 ros2_control Development Team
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

#include "cartesian_trajectory_controller/cartesian_trajectory.hpp"

#include <algorithm>
#include <cassert>

#include "joint_trajectory_controller/trajectory.hpp"
#include "rclcpp/duration.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace cartesian_trajectory_controller
{

// TODO(vedh1234): implement an exact motion profile instead of this factor.
constexpr double peak_speed_ratio = 1.5;

double min_segment_duration(
  const Eigen::Vector3d & from_position, const Eigen::Quaterniond & from_orientation,
  const Eigen::Vector3d & to_position, const Eigen::Quaterniond & to_orientation,
  double max_linear_speed, double max_angular_speed, double min_duration)
{
  const double linear_time =
    peak_speed_ratio * (to_position - from_position).norm() / max_linear_speed;
  const double angular_time =
    peak_speed_ratio * from_orientation.angularDistance(to_orientation) / max_angular_speed;
  return std::max({linear_time, angular_time, min_duration});
}

CartesianTrajectory::CartesianTrajectory(
  const std::vector<double> & times, const std::vector<Eigen::Vector3d> & positions,
  const std::vector<Eigen::Quaterniond> & orientations, const Eigen::Vector3d & initial_velocity,
  double initial_angular_speed)
: times_(times), positions_(positions), orientations_(orientations)
{
  assert(times_.size() == positions_.size() && times_.size() == orientations_.size());
  velocities_.assign(positions_.size(), Eigen::Vector3d::Zero());
  angles_.assign(positions_.size(), 0.0);
  angle_velocities_.assign(positions_.size(), 0.0);
  if (positions_.size() < 2)
  {
    return;
  }

  // rotation as a scalar channel, monotonically increasing
  for (size_t i = 1; i < orientations_.size(); ++i)
  {
    angles_[i] = angles_[i - 1] + orientations_[i - 1].angularDistance(orientations_[i]);
  }

  // C2 waypoint velocities for x, y, z and the angle, with the JTC spline helper
  trajectory_msgs::msg::JointTrajectory channels;
  channels.points.resize(positions_.size());
  for (size_t i = 0; i < positions_.size(); ++i)
  {
    channels.points[i].positions = {
      positions_[i].x(), positions_[i].y(), positions_[i].z(), angles_[i]};
    channels.points[i].time_from_start = rclcpp::Duration::from_seconds(times_[i]);
  }
  // A C2 spline through a reversal overshoots it and peaks above the synthesized speed (#2757).
  // Stop at every knot where the path doubles back and solve each run between stops separately:
  // C2 inside a run, rest-to-rest at the stops, so the 1.5 peak factor holds again.
  std::vector<size_t> run_bounds = {0};
  for (size_t i = 1; i + 1 < positions_.size(); ++i)
  {
    const Eigen::Vector3d incoming = positions_[i] - positions_[i - 1];
    const Eigen::Vector3d outgoing = positions_[i + 1] - positions_[i];
    if (incoming.dot(outgoing) < 0.0)
    {
      run_bounds.push_back(i);
    }
  }
  for (size_t r = 1; r < run_bounds.size(); ++r)
  {
    stop_times_.push_back(times_[run_bounds[r]]);
  }
  run_bounds.push_back(positions_.size() - 1);

  for (size_t r = 0; r + 1 < run_bounds.size(); ++r)
  {
    const size_t first = run_bounds[r];
    const size_t last = run_bounds[r + 1];
    trajectory_msgs::msg::JointTrajectory run;
    run.points.assign(channels.points.begin() + first, channels.points.begin() + last + 1);
    // only the first run continues the current motion; later runs start from a stop
    const std::vector<double> initial_start = {
      initial_velocity.x(), initial_velocity.y(), initial_velocity.z(), initial_angular_speed};
    const std::vector<double> start_velocity = r == 0 ? initial_start : std::vector<double>(4, 0.0);
    if (!joint_trajectory_controller::fill_cubic_spline_velocities(run, start_velocity))
    {
      return;
    }
    for (size_t i = first; i <= last; ++i)
    {
      channels.points[i].velocities = run.points[i - first].velocities;
    }
  }
  for (size_t i = 0; i < positions_.size(); ++i)
  {
    const auto & v = channels.points[i].velocities;
    velocities_[i] = Eigen::Vector3d(v[0], v[1], v[2]);
    angle_velocities_[i] = v[3];
  }
}

bool CartesianTrajectory::sample(
  double t, Eigen::Vector3d & position, Eigen::Quaterniond & orientation) const
{
  const size_t num_waypoints = times_.size();
  if (num_waypoints == 0)
  {
    return false;
  }
  if (t <= times_.front())
  {
    position = positions_.front();
    orientation = orientations_.front();
    return true;
  }
  if (t >= times_.back())
  {
    position = positions_.back();
    orientation = orientations_.back();
    return true;
  }

  // TODO(vedh1234): cache the last index, as JTC's Trajectory::sample does
  size_t index = 0;
  while (index + 1 < num_waypoints && times_[index + 1] <= t)
  {
    ++index;
  }

  interpolate_segment(
    index, t - times_[index], times_[index + 1] - times_[index], position, orientation);
  return true;
}

void CartesianTrajectory::interpolate_segment(
  std::size_t index, double time_into_segment, double segment_duration, Eigen::Vector3d & position,
  Eigen::Quaterniond & orientation) const
{
  const double s = time_into_segment;
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double T = segment_duration;
  const double T2 = T * T;
  const double T3 = T2 * T;

  auto hermite = [&](double start_pos, double start_vel, double end_pos, double end_vel)
  {
    const double c2 = (-3.0 * start_pos + 3.0 * end_pos - 2.0 * start_vel * T - end_vel * T) / T2;
    const double c3 = (2.0 * start_pos - 2.0 * end_pos + start_vel * T + end_vel * T) / T3;
    return start_pos + s * start_vel + s2 * c2 + s3 * c3;
  };

  for (int axis = 0; axis < 3; ++axis)
  {
    position[axis] = hermite(
      positions_[index][axis], velocities_[index][axis], positions_[index + 1][axis],
      velocities_[index + 1][axis]);
  }

  // slerp on the solved angle, so rotation follows the same profile as translation
  const double swept = angles_[index + 1] - angles_[index];
  double fraction = time_into_segment / segment_duration;  // no rotation: parameter is unused
  if (swept > 1e-12)
  {
    const double angle = hermite(
      angles_[index], angle_velocities_[index], angles_[index + 1], angle_velocities_[index + 1]);
    fraction = (angle - angles_[index]) / swept;
  }
  orientation = orientations_[index].slerp(fraction, orientations_[index + 1]);
}

double CartesianTrajectory::duration() const
{
  return times_.size() < 2 ? 0.0 : times_.back() - times_.front();
}

}  // namespace cartesian_trajectory_controller
