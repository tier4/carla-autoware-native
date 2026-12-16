// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/ros2/publishers/BasePublisher.h"
#include "carla/ros2/types/msg/DetectedObjects.h"
#include "carla/ros2/types/msg/ObjectLidarVisibilityArray.h"
#include "carla/ros2/types/msg/TrackedObjects.h"

#include <memory>
#include <string>

namespace carla {
namespace ros2 {

/// tier4: topics of one sensor.other.autoware_objects. An empty topic name
/// disables that output. Names are absolute ROS names ("/perception/...").
struct AutowareObjectsTopics {
  std::string detected_objects;
  std::string ground_truth_objects;
  std::string object_visibility;
};

/// tier4: object recognition outputs of sensor.other.autoware_objects:
///   detected objects      autoware_perception_msgs/DetectedObjects
///   ground truth objects  autoware_perception_msgs/TrackedObjects
///   object visibility     carla_autoware_msgs/ObjectLidarVisibilityArray
/// QoS RELIABLE / VOLATILE / KEEP_LAST 1, as Autoware's perception topics.
/// The messages arrive complete (header stamp included): the sensor stamps
/// them when it samples the simulation and may publish them later (delay).
class AutowareObjectsPublisher : public BasePublisher {
public:
  explicit AutowareObjectsPublisher(const AutowareObjectsTopics &topics);
  ~AutowareObjectsPublisher() override;

  AutowareObjectsPublisher(const AutowareObjectsPublisher &) = delete;
  AutowareObjectsPublisher &operator=(const AutowareObjectsPublisher &) = delete;

  const AutowareObjectsTopics &GetTopics() const { return _topics; }

  /// Each Publish* swaps the message into the writer's buffer and sends it.
  /// False if that output is disabled or the send failed.
  bool PublishDetected(msg::DetectedObjects &&message);
  bool PublishGroundTruth(msg::TrackedObjects &&message);
  bool PublishVisibility(msg::ObjectLidarVisibilityArray &&message);

  /// Unused: the outputs are sent one by one (BasePublisher interface).
  bool Publish() override { return false; }

private:
  class Impl;
  std::shared_ptr<Impl> _impl;
  AutowareObjectsTopics _topics;
};

}  // namespace ros2
}  // namespace carla
