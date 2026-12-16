// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>

namespace carla {
namespace ros2 {
namespace msg {

// autoware_perception_msgs/msg/ObjectClassification
struct ObjectClassification {
  static constexpr uint8_t UNKNOWN = 0u;
  static constexpr uint8_t CAR = 1u;
  static constexpr uint8_t TRUCK = 2u;
  static constexpr uint8_t BUS = 3u;
  static constexpr uint8_t TRAILER = 4u;
  static constexpr uint8_t MOTORCYCLE = 5u;
  static constexpr uint8_t BICYCLE = 6u;
  static constexpr uint8_t PEDESTRIAN = 7u;
  static constexpr uint8_t ANIMAL = 8u;
  static constexpr uint8_t HAZARD = 9u;
  static constexpr uint8_t OVER_DRIVABLE = 10u;
  static constexpr uint8_t UNDER_DRIVABLE = 11u;

  uint8_t label = 0u;
  float probability = 0.0f;
};

} // namespace msg
} // namespace ros2
} // namespace carla
