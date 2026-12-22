// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once
#include <vector>
#include "carla/ros2/types/msg/DetectedObjectKinematics.h"
#include "carla/ros2/types/msg/ObjectClassification.h"
#include "carla/ros2/types/msg/Shape.h"

namespace carla {
namespace ros2 {
namespace msg {

// autoware_perception_msgs/msg/DetectedObject
struct DetectedObject {
  float existence_probability = 0.0f;
  std::vector<ObjectClassification> classification;
  DetectedObjectKinematics kinematics;
  Shape shape;
};

} // namespace msg
} // namespace ros2
} // namespace carla
