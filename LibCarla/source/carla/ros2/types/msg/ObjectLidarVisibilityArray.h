// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <cstdint>
#include <vector>
#include "carla/ros2/types/msg/Header.h"
#include "carla/ros2/types/msg/ObjectLidarVisibility.h"
#include "carla/ros2/types/msg/Time.h"

namespace carla {
namespace ros2 {
namespace msg {

// tier4: carla_autoware_msgs/msg/ObjectLidarVisibilityArray
struct ObjectLidarVisibilityArray {
  Header header;
  Time capture_stamp;
  uint64_t frame = 0u;
  uint16_t lidars_expected = 0u;
  uint16_t lidars_counted = 0u;
  bool scene_incomplete = false;
  std::vector<ObjectLidarVisibility> objects;
};

} // namespace msg
} // namespace ros2
} // namespace carla
