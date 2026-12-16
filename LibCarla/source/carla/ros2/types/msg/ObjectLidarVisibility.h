// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>
#include "carla/ros2/types/msg/UUID.h"

namespace carla {
namespace ros2 {
namespace msg {

// tier4: carla_autoware_msgs/msg/ObjectLidarVisibility
// (Util/ROS2/carla_autoware_msgs/msg/ObjectLidarVisibility.msg)
struct ObjectLidarVisibility {
  static constexpr uint8_t STATUS_NOT_EVALUATED = 0u;
  static constexpr uint8_t STATUS_VISIBLE = 1u;
  static constexpr uint8_t STATUS_NO_RETURNS = 2u;
  static constexpr uint8_t STATUS_NOT_IN_SCENE = 3u;
  static constexpr uint8_t STATUS_NO_CAPTURE = 4u;

  static constexpr uint8_t SOURCE_NONE = 0u;
  static constexpr uint8_t SOURCE_FULL_RESOLUTION = 1u;
  static constexpr uint8_t SOURCE_LIGHTWEIGHT = 2u;

  UUID object_id;
  uint32_t actor_id = 0u;
  uint8_t status = 0u;
  uint8_t source = 0u;
  uint32_t observed_points = 0u;
  float ray_sampling_ratio = 0.0f;
  float estimated_full_points = 0.0f;
  uint16_t lidars_counted = 0u;
  float distance_m = 0.0f;
  bool detection_evaluated = false;
  float detection_probability = 0.0f;
  bool detected = false;
};

} // namespace msg
} // namespace ros2
} // namespace carla
