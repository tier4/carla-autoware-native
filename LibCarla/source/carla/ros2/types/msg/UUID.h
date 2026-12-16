// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <array>
#include <cstdint>

namespace carla {
namespace ros2 {
namespace msg {

// unique_identifier_msgs/msg/UUID
struct UUID {
  std::array<uint8_t, 16> uuid = {};
};

} // namespace msg
} // namespace ros2
} // namespace carla
