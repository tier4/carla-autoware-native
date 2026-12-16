// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/ros2/publishers/AutowareObjectsPublisher.h"

#include "carla/Logging.h"
#include "carla/ros2/middleware/QosProfile.h"
#include "carla/ros2/publishers/PublisherImpl.h"

#include <utility>

namespace carla {
namespace ros2 {

struct AutowareDetectedObjectsTraits { using msg_type = msg::DetectedObjects; };
struct AutowareTrackedObjectsTraits { using msg_type = msg::TrackedObjects; };
struct AutowareObjectVisibilityTraits { using msg_type = msg::ObjectLidarVisibilityArray; };

namespace {

/// "/perception/x" -> "rt/perception/x" (DDS topic of a ROS 2 topic).
std::string ToDdsTopic(const std::string &ros_topic) {
  if (ros_topic.empty()) {
    return std::string{};
  }
  std::string dds_topic = "rt";
  if (ros_topic.front() != '/') {
    dds_topic += '/';
  }
  dds_topic += ros_topic;
  return dds_topic;
}

template <typename Writer>
bool InitWriter(std::unique_ptr<Writer> &writer, const std::string &ros_topic) {
  if (ros_topic.empty()) {
    return true;
  }
  writer = std::make_unique<Writer>();
  if (!writer->Init(ToDdsTopic(ros_topic), QosProfile::ReliableVolatile())) {
    log_error("AutowareObjectsPublisher: failed to initialise the writer of", ros_topic);
    writer.reset();
    return false;
  }
  return true;
}

template <typename Writer, typename Message>
bool Send(const std::unique_ptr<Writer> &writer, Message &&message) {
  if (!writer) {
    return false;
  }
  using std::swap;
  swap(*writer->GetMessage(), message);
  return writer->Publish();
}

}  // namespace

class AutowareObjectsPublisher::Impl {
public:
  std::unique_ptr<PublisherImpl<AutowareDetectedObjectsTraits>> detected;
  std::unique_ptr<PublisherImpl<AutowareTrackedObjectsTraits>> tracked;
  std::unique_ptr<PublisherImpl<AutowareObjectVisibilityTraits>> visibility;
};

AutowareObjectsPublisher::AutowareObjectsPublisher(const AutowareObjectsTopics &topics)
  : BasePublisher("rt/perception/object_recognition", "map"),
    _impl(std::make_shared<Impl>()),
    _topics(topics) {
  InitWriter(_impl->detected, topics.detected_objects);
  InitWriter(_impl->tracked, topics.ground_truth_objects);
  InitWriter(_impl->visibility, topics.object_visibility);
}

AutowareObjectsPublisher::~AutowareObjectsPublisher() = default;

bool AutowareObjectsPublisher::PublishDetected(msg::DetectedObjects &&message) {
  return Send(_impl->detected, std::move(message));
}

bool AutowareObjectsPublisher::PublishGroundTruth(msg::TrackedObjects &&message) {
  return Send(_impl->tracked, std::move(message));
}

bool AutowareObjectsPublisher::PublishVisibility(msg::ObjectLidarVisibilityArray &&message) {
  return Send(_impl->visibility, std::move(message));
}

}  // namespace ros2
}  // namespace carla
