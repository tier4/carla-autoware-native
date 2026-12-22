// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <initializer_list>
#include <string>
#include <vector>

namespace carla {
namespace ros2 {

/// tier4: topics of one sensor.other.autoware_objects. An empty topic name
/// disables that output. Names are absolute ROS names ("/perception/...").
struct AutowareObjectsTopics {
  std::string detected_objects;
  std::string ground_truth_objects;
  std::string object_visibility;
};

/// "/perception/x" (or "perception/x") -> "rt/perception/x", the DDS topic of a
/// ROS 2 topic. Empty stays empty.
inline std::string AutowareObjectsDdsTopic(const std::string &ros_topic) {
  if (ros_topic.empty()) {
    return std::string{};
  }
  return (ros_topic.front() == '/' ? "rt" : "rt/") + ros_topic;
}

/// The three outputs have different message types, so no two of them can share a
/// topic. Disables (empties) every output whose DDS topic is already taken by an
/// earlier one, in the order ground truth, visibility, detections, and returns
/// the names disabled.
inline std::vector<std::string> DisableDuplicateTopics(AutowareObjectsTopics &topics) {
  std::vector<std::string> disabled;
  std::vector<std::string> taken;
  for (std::string *topic : {&topics.ground_truth_objects, &topics.object_visibility, &topics.detected_objects}) {
    const std::string dds = AutowareObjectsDdsTopic(*topic);
    if (dds.empty()) {
      continue;
    }
    bool duplicate = false;
    for (const auto &other : taken) {
      duplicate |= other == dds;
    }
    if (duplicate) {
      disabled.push_back(*topic);
      topic->clear();
    } else {
      taken.push_back(dds);
    }
  }
  return disabled;
}

}  // namespace ros2
}  // namespace carla
