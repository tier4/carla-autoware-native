// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>
#include "carla/ros2/types/msg/PoseWithCovariance.h"
#include "carla/ros2/types/msg/TwistWithCovariance.h"

namespace carla {
namespace ros2 {
namespace msg {

// autoware_perception_msgs/msg/DetectedObjectKinematics
struct DetectedObjectKinematics {
  static constexpr uint8_t UNAVAILABLE = 0u;
  static constexpr uint8_t SIGN_UNKNOWN = 1u;
  static constexpr uint8_t AVAILABLE = 2u;

  PoseWithCovariance pose_with_covariance;
  bool has_position_covariance = false;
  uint8_t orientation_availability = 0u;
  TwistWithCovariance twist_with_covariance;
  bool has_twist = false;
  bool has_twist_covariance = false;
};

} // namespace msg
} // namespace ros2
} // namespace carla
