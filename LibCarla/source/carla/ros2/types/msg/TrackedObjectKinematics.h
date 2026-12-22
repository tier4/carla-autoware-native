// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>
#include "carla/ros2/types/msg/AccelWithCovariance.h"
#include "carla/ros2/types/msg/PoseWithCovariance.h"
#include "carla/ros2/types/msg/TwistWithCovariance.h"

namespace carla {
namespace ros2 {
namespace msg {

// autoware_perception_msgs/msg/TrackedObjectKinematics
struct TrackedObjectKinematics {
  static constexpr uint8_t UNAVAILABLE = 0u;
  static constexpr uint8_t SIGN_UNKNOWN = 1u;
  static constexpr uint8_t AVAILABLE = 2u;

  PoseWithCovariance pose_with_covariance;
  TwistWithCovariance twist_with_covariance;
  AccelWithCovariance acceleration_with_covariance;
  uint8_t orientation_availability = 0u;
  bool is_stationary = false;
};

} // namespace msg
} // namespace ros2
} // namespace carla
