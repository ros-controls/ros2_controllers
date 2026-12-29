// Copyright 2026 ros2_controllers contributors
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
#include <limits>
#include <stdexcept>

#include "tricycle_controller/steering_limiter.hpp"

namespace
{
const double NaN = std::numeric_limits<double>::quiet_NaN();
}

TEST(SteeringLimiterTest, testValidParams)
{
  EXPECT_NO_THROW(tricycle_controller::SteeringLimiter limiter(NaN, NaN, NaN, NaN, NaN, NaN));
  // position limits may be negative
  EXPECT_NO_THROW(tricycle_controller::SteeringLimiter limiter(-1., 1., NaN, NaN, NaN, NaN));
  EXPECT_NO_THROW(tricycle_controller::SteeringLimiter limiter(-1., 1., 1., 2., 1., 2.));
  EXPECT_NO_THROW(tricycle_controller::SteeringLimiter limiter(NaN, NaN, 2., 2., 3., 3.));
}

TEST(SteeringLimiterTest, testNegativeParams)
{
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, -1., NaN, NaN, NaN),
    std::invalid_argument);
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, NaN, NaN, -1., NaN),
    std::invalid_argument);
}

TEST(SteeringLimiterTest, testInvertedBounds)
{
  // position
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(1., -1., NaN, NaN, NaN, NaN),
    std::invalid_argument);
  // velocity
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, 2., 1., NaN, NaN),
    std::invalid_argument);
  // acceleration
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, NaN, NaN, 2., 1.),
    std::invalid_argument);
  // only min velocity set above the default max of 1000
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, 1500., NaN, NaN, NaN),
    std::invalid_argument);
  // only min acceleration set above the default max of 1000
  EXPECT_THROW(
    tricycle_controller::SteeringLimiter limiter(NaN, NaN, NaN, NaN, 1500., NaN),
    std::invalid_argument);
}
