// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>
#include "carla/ros2/types/msg/Polygon.h"
#include "carla/ros2/types/msg/Vector3.h"

namespace carla {
namespace ros2 {
namespace msg {

// autoware_perception_msgs/msg/Shape
struct Shape {
  static constexpr uint8_t BOUNDING_BOX = 0u;  // dimensions: x=length, y=width, z=height
  static constexpr uint8_t CYLINDER = 1u;
  static constexpr uint8_t POLYGON = 2u;

  uint8_t type = 0u;
  Polygon footprint;
  Vector3 dimensions;
};

} // namespace msg
} // namespace ros2
} // namespace carla
