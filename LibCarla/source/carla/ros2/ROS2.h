// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/Buffer.h"
#include "carla/BufferView.h"
#include "carla/geom/Transform.h"
#include "carla/ros2/AutowareLocalizationConfig.h"
#include "carla/ros2/ROS2CallbackData.h"
#include "carla/ros2/middleware/Middleware.h"
#include "carla/ros2/middleware/MiddlewareConfig.h"
#include "carla/ros2/middleware/QosProfile.h"
#include "carla/streaming/detail/Types.h"

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// forward declarations
class AActor;
namespace carla {
  namespace geom {
    class GeoLocation;
    struct Vector3D;
  }
  namespace sensor {
    namespace data {
      struct DVSEvent;
      class LidarData;
      class SemanticLidarData;
      class RadarData;
    }
    namespace s11n {
      struct VehicleStatusData;
    }
  }
}

namespace carla {
namespace ros2 {

class BasePublisher;
class BaseSubscriber;
class AutowareVehicleStatusPublisher;
class AutowareLocalizationPublisher;
class AutowareObjectsPublisher;  // tier4
struct AutowareObjectsTopics;    // tier4
namespace msg {
struct DetectedObjects;               // tier4
struct TrackedObjects;                // tier4
struct ObjectLidarVisibilityArray;    // tier4
}  // namespace msg
class CarlaCameraPublisher;
class CarlaClockPublisher;
class CarlaTransformPublisher;
class BasicSubscriber;
class BasicPublisher;
class StampClockRuntime;

class ROS2 {
public:
  // deleting copy constructor for singleton
  ROS2(const ROS2 &obj) = delete;
  static std::shared_ptr<ROS2> GetInstance() {
    if (!_instance)
      _instance = std::shared_ptr<ROS2>(new ROS2);
    return _instance;
  }

  // general
  /// Enable or disable ROS 2 publishing. When enabling, @a middleware selects the
  /// DDS middleware; it must have been compiled into the shared library.
  /// @a domain_id selects the ROS 2 domain id for the chosen middleware;
  /// kUnsetDomainId (the default) keeps each middleware's native default.
  /// @return true on success, false if the requested middleware is unavailable
  /// (ROS 2 is then left disabled).
  bool Enable(bool enable, Middleware middleware = Middleware::FastDDS,
      int domain_id = kUnsetDomainId);
  void Shutdown();
  bool IsEnabled() { return _enabled; }
  void SetFrame(uint64_t frame);
  /// Sim mode (default): sets the frame stamp from the simulation time in
  /// seconds and publishes /clock with it.
  void SetTimestamp(double timestamp);

  /// Use exact nanosecond conversion for externally timed snapshots and samples.
  void SetExternalClock(bool active);
  /// Wall mode (-ros2-stamp-clock=wall): sets the frame stamp to P(s_k)
  /// (int64 ns, from StampClockRuntime::OnTick) and publishes /clock with it.
  /// Every frame-synchronous output of the frame carries this stamp.
  void SetTimestampNs(int64_t stamp_ns);
  /// Wall mode: the run's StampClock. IMU samples are then stamped with
  /// P(s_k - lag) through it, and asynchronous outputs (cameras) are refused.
  /// nullptr (the default) keeps the simulation-time stamps unchanged.
  void SetStampClock(std::shared_ptr<StampClockRuntime> stamp_clock);
  /// Wall mode: refuses an asynchronous output (cameras), which has no
  /// defined sample time in the stamp map: raises a fatal error on the
  /// StampClock and returns true. Sim mode: returns false.
  bool RefuseAsyncOutput(const char *what) const;
  /// Wall mode: counts outputs that were prepared but dropped when their
  /// output stopped (e.g. the paced IMU queue of a destroyed sensor).
  void NotePendingDropped(uint64_t count) const;
  /// Stops every ROS 2 output at once (IsEnabled() turns false) without
  /// tearing the publishers down; for a run that has failed.
  void DisableOutputs() { _enabled = false; }

  // Global TF gate (tier4 port): when false, no sensor broadcasts its
  // transform on /tf. Complements the per-sensor publish_tf flag set at
  // RegisterSensor time; both must be true for a transform to go out.
  // Exposed to the client through World.set_publish_tf (later phase).
  void SetPublishTF(bool publish_tf) { _publish_tf = publish_tf; }
  bool GetPublishTF() const { return _publish_tf.load(); }

  // actor registration API: replaces the legacy AddActorRosName /
  // GetActorRosName / GetActorParentRosName surface that PR-2 stubbed and
  // PR-4 retired. The plugin calls RegisterSensor / RegisterVehicle when an
  // actor spawns and Unregister* when it destroys; ROS2 builds the topic
  // names, owns per-sensor publishers + TF, and routes subscriber
  // callbacks. The vehicle gets exactly one control subscriber: the Ackermann
  // subscriber when enable_ackermann_control is true, otherwise the direct
  // VehicleControl one. The two control topics are mutually exclusive so they
  // cannot contend frame to frame.
  void RegisterSensor(
      void *actor, std::string ros_name, std::string frame_id, bool publish_tf);
  void UnregisterSensor(void *actor);
  // The vehicle gets exactly one control subscriber. enable_autoware_control
  // wins over enable_ackermann_control (tier4 gave the Autoware command path
  // priority); it wires the six /control/command/* + /vehicle/engage
  // subscribers and marks the vehicle as the Autoware ego so
  // ProcessDataFromStatusSensor accepts its status stream. Default behavior
  // (both flags false) is unchanged for non-Autoware users.
  // autoware_control_qos, when set, replaces the QoS of the six Autoware
  // command subscribers (default RELIABLE / TRANSIENT_LOCAL / KEEP_LAST 1);
  // it is ignored without enable_autoware_control.
  void RegisterVehicle(
      void *actor, std::string ros_name, std::string frame_id, ActorCallback callback,
      bool enable_ackermann_control = false,
      bool enable_autoware_control = false,
      std::optional<QosProfile> autoware_control_qos = std::nullopt);
  void UnregisterVehicle(void *actor);

  // Exact-topic-name override (tier4 port of the ros_topic_name attribute
  // flow). When set (non-empty), the actor's publishers/subscribers bind to
  // "rt[/]<ros_topic_name>" instead of the "rt/carla/[parent/]ros_name"
  // convention; multi-topic sensors still append their per-topic suffixes.
  // The UE side reads the blueprint's "ros_topic_name" attribute and calls
  // AddActorRosTopicName before the first data tick (next phase); Remove also
  // drops the actor's cached publishers so a re-registration rebinds cleanly.
  void AddActorRosTopicName(void *actor, std::string ros_topic_name);
  // tier4: leaf of every camera image topic ("image" by default, as upstream).
  // Applies to camera publishers created after the call.
  void SetCameraImageTopicSuffix(std::string suffix);
  // tier4: optional QoS of the sensor data topics, "<reliability>[:<depth>]"
  // or the key=value form with any of the eight policies (see
  // QosProfile::FromString). Unset (the default) keeps the middleware
  // default, as upstream. Applies to publishers created after the call.
  enum class SensorQosClass : uint8_t { Camera = 0, Lidar = 1, Imu = 2 };
  bool SetSensorQos(SensorQosClass sensor_class, const std::string &spec);
  void RemoveActorRosTopicName(void *actor);
  std::string GetActorRosTopicName(void *actor) const;

  // Topic-hierarchy seam used by the plugin's attach_actor path: tells ROS2
  // that `actor` should publish under `parent`'s ros_name prefix. Walking
  // the parent chain is the publisher-side concern.
  void AddActorParentRosName(void *actor, void *parent);

  // Demo subscriber callbacks (only compiled when WITH_ROS2_DEMO).
  void RemoveBasicSubscriberCallback(void *actor);
  void AddBasicSubscriberCallback(
      void *actor, std::string ros_name, ActorMessageCallback callback);

  // enabling streams to publish
  void EnableStream(carla::streaming::detail::stream_id_type id) {
    std::lock_guard<std::mutex> lock(_mutex);
    _publish_stream.insert(id);
  }
  bool IsStreamEnabled(carla::streaming::detail::stream_id_type id) {
    std::lock_guard<std::mutex> lock(_mutex);
    return _publish_stream.count(id) > 0;
  }
  void ResetStreams() {
    std::lock_guard<std::mutex> lock(_mutex);
    _publish_stream.clear();
  }

  // receiving data to publish
  void ProcessDataFromCamera(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      int W, int H, float Fov,
      const carla::SharedBufferView buffer,
      void *actor = nullptr, double capture_seconds = -1.0);
  void ProcessDataFromGNSS(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      const carla::geom::GeoLocation &data,
      void *actor = nullptr);
  void ProcessDataFromIMU(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      carla::geom::Vector3D accelerometer,
      carla::geom::Vector3D gyroscope,
      float compass,
      void *actor = nullptr);
  // tier4: one sample of sensor.other.imu_highprecision. It is stamped
  // time_offset_seconds before the current frame stamp, so several samples per
  // frame (one per physics substep) carry their own time.
  void ProcessDataFromIMUStamped(
      double time_offset_seconds,
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      carla::geom::Vector3D accelerometer,
      carla::geom::Vector3D gyroscope,
      float compass,
      void *actor = nullptr);
  // The same publish split in two, for paced publishing: called on the game
  // thread, this resolves the stamp (from the current frame stamp), the
  // publishers and the frame names now; the returned task only writes and
  // publishes, so it may run later on another thread, even after the actor is
  // gone (it holds the publishers it needs).
  std::function<void()> PrepareIMUStamped(
      double time_offset_seconds,
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      carla::geom::Vector3D accelerometer,
      carla::geom::Vector3D gyroscope,
      float compass,
      void *actor = nullptr);
  void ProcessDataFromDVS(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      const carla::SharedBufferView buffer,
      int W, int H, float Fov,
      void *actor = nullptr);
  // Legacy overload: publishes the plain XYZI PointCloud2 layout. Kept so
  // call sites without a sensor description still compile/work.
  void ProcessDataFromLidar(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      carla::sensor::data::LidarData &data,
      void *actor = nullptr);
  // tier4 autoware-support overload: when the caller provides the sensor's
  // channel count and vertical FOV limits (degrees), the publisher emits the
  // extended Autoware XYZIRCAEDT layout instead of plain XYZI (requires
  // channel_count >= 2 to derive per-channel elevations; falls back to XYZI
  // otherwise).
  void ProcessDataFromLidar(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      uint32_t channel_count,
      float upper_fov_limit,
      float lower_fov_limit,
      carla::sensor::data::LidarData &data,
      void *actor = nullptr);
  void ProcessDataFromSemanticLidar(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      carla::sensor::data::SemanticLidarData &data,
      void *actor = nullptr);
  void ProcessDataFromRadar(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      const carla::sensor::data::RadarData &data,
      void *actor = nullptr);
  void ProcessDataFromObstacleDetection(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      AActor *first_actor,
      AActor *second_actor,
      float distance,
      void *actor = nullptr);
  void ProcessDataFromCollisionSensor(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      uint32_t other_actor,
      carla::geom::Vector3D impulse,
      void *actor);
  // Vehicle-status stream (Autoware): decodes the packed status sample into
  // the six /vehicle/status/* report publishers. `vehicle_actor` is the
  // parent vehicle the status sensor is attached to (must be registered with
  // enable_autoware_control); `actor` is the sensor actor itself.
  void ProcessDataFromStatusSensor(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      const carla::sensor::s11n::VehicleStatusData &data,
      void *vehicle_actor,
      void *actor);
  // tier4: sensorless Autoware localization (5cf27b660). Publishes the
  // ground-truth pose of an Autoware-controlled vehicle in the Autoware map
  // frame when config.enabled; base_link_transform is the CARLA world transform
  // of the vehicle status sensor (meters, degrees).
  void ProcessAutowareLocalization(
      const AutowareLocalizationConfig &config,
      const carla::geom::Transform base_link_transform,
      const carla::sensor::s11n::VehicleStatusData &data,
      void *vehicle_actor);
  // tier4: object recognition outputs of a sensor.other.autoware_objects
  // (`actor` is the sensor). The messages are complete, header stamps
  // included (the sensor stamps them when it samples the simulation and may
  // publish them later). A null pointer skips that output; an output whose
  // topic is empty is never sent. The publisher is created on first use per
  // sensor with `topics`. Returns true if any message was sent.
  bool ProcessAutowareObjects(
      void *actor,
      const AutowareObjectsTopics &topics,
      msg::DetectedObjects *detected,
      msg::TrackedObjects *ground_truth,
      msg::ObjectLidarVisibilityArray *visibility);
  // tier4: the stamp of the current frame (simulation time, or P(s_k) in wall
  // stamp mode): what every frame-synchronous output of the frame carries.
  void GetFrameStamp(int32_t &seconds, uint32_t &nanoseconds) const;
  // tier4: drops the publisher of a sensor.other.autoware_objects.
  void UnregisterAutowareObjects(void *actor);
  // Autoware GNSS: publishes the sensor world transform (+ MGRS map offset)
  // as <base>/pose and <base>/pose_with_covariance instead of NavSatFix.
  void ProcessDataFromAutowareGNSS(
      uint64_t sensor_type,
      carla::streaming::detail::stream_id_type stream_id,
      const carla::geom::Transform sensor_transform,
      const carla::geom::GeoLocation &data,
      const carla::geom::Transform &sensor_world_transform,
      const double mgrs_offset_position[3],
      void *actor = nullptr);

private:
  struct ActorRegistration {
    std::string ros_name;
    std::string frame_id;
    bool publish_tf{true};
  };

  struct Stamp {
    int32_t seconds{0};
    uint32_t nanoseconds{0};
  };

  // Takes _mutex.
  Stamp GetStamp() const;
  // Stores the frame stamp and publishes /clock with it. True if /clock was
  // actually sent.
  bool SetFrameStamp(const Stamp &stamp);
  // Wall mode: when a frame-synchronous output (stamped with the frame stamp)
  // was sent, records the frame stamp as sent (once per frame). No-op in sim
  // mode or when nothing was sent.
  void NoteFrameOutputSent(bool sent) const;
  // Takes _mutex. nullptr in sim mode.
  std::shared_ptr<StampClockRuntime> GetStampClock() const;
  // Stamp of one IMU sample time_offset_seconds before the frame stamp. Sim
  // mode: the double path (clamped at 0), as before; stamp_clock is null.
  // Wall mode: P(s_k - lag) in int64 ns (also in stamp_ns); the caller calls
  // stamp_clock->NotePublished(stamp_ns) once the sample was sent. False if
  // the sample must not be output (wall mode: before the lower bound of a new
  // episode, or the run failed).
  bool ResolveImuStamp(
      double time_offset_seconds,
      carla::streaming::detail::stream_id_type stream_id,
      Stamp &stamp,
      std::shared_ptr<StampClockRuntime> &stamp_clock,
      int64_t &stamp_ns) const;

  // The helpers below up to ResolveAutoStreamSuffix expect _mutex to be held
  // by the caller, except the GetOrCreate* factories and PublishTransform,
  // which take it themselves.
  void UnregisterSensorLocked(void *actor);
  void DropPublishersLocked(void *actor);
  // True while the actor is registered or carries a topic override; late
  // deliveries for destroyed actors must not re-create their publishers.
  bool IsKnownActorLocked(void *actor) const;

  // Resolves an actor's `rt/carla/[parent/]ros_name` base topic by walking the
  // parent chain. Returns empty if the actor is not registered.
  std::string BuildBaseTopicName(void *actor) const;
  // True when the actor carries a non-empty ros_topic_name override, i.e.
  // BuildBaseTopicName returns an exact user-chosen topic. Single-topic
  // publishers then skip their conventional suffix (tier4 semantics).
  bool HasTopicOverride(void *actor) const;
  std::string LookupRosName(void *actor) const;
  std::string LookupFrameId(void *actor) const;
  std::string BuildParentChain(void *actor) const;

  // Lazy-creates the per-sensor publisher matching `type` (an ESensors enum
  // declared in ROS2.cpp). Returns the BasePublisher pointer; the caller
  // dynamic_pointer_casts to the concrete subtype for typed Write() calls.
  std::shared_ptr<BasePublisher> GetOrCreateSensor(
      int type, carla::streaming::detail::stream_id_type id, void *actor);

  // Lazy-creates the per-sensor transform publisher, gated on the actor's
  // publish_tf flag (set at RegisterSensor time). Returns nullptr if the
  // sensor opted out.
  std::shared_ptr<CarlaTransformPublisher> GetOrCreateTransformPublisherLocked(void *actor);

  // Broadcasts the sensor transform on /tf. Resolves the publisher and frame
  // names under the lock, then writes outside it. True if it was sent.
  bool PublishTransform(
      void *actor, const Stamp &stamp, const carla::geom::Transform &sensor_transform);

  // Camera-side counterpart of GetOrCreateSensor for publishers that inherit
  // CarlaCameraPublisher (the RGB / Depth / SS / IS / Normals / OpticalFlow
  // unified base). DVS uses its own composite via GetOrCreateSensor.
  template <typename CameraT>
  std::shared_ptr<CarlaCameraPublisher> GetOrCreateCameraSensor(
      carla::streaming::detail::stream_id_type id,
      void *actor,
      const std::string &default_prefix);

  // Resolves a `prefix__` placeholder by appending the stream id, persisting
  // the resolved name in `_registrations` so subsequent lookups see it.
  void ResolveAutoStreamSuffix(
      void *actor, const std::string &prefix, carla::streaming::detail::stream_id_type id);

  // singleton
  ROS2() = default;

  static std::shared_ptr<ROS2> _instance;

  // Camera readbacks publish from parallel render-thread workers while the
  // game thread registers and destroys actors, so the maps below and the
  // stamp are guarded by this mutex.
  mutable std::mutex _mutex;

  std::atomic<bool> _enabled{false};
  std::atomic<bool> _publish_tf{true};
  std::atomic<uint64_t> _frame{0};
  Stamp _stamp;
  // Wall mode only (see SetStampClock); guarded by _mutex.
  std::shared_ptr<StampClockRuntime> _stamp_clock;
  // True while _stamp_clock is set (lets the sim path skip the lock).
  std::atomic<bool> _wall_stamps{false};

  std::unordered_map<void *, ActorRegistration> _registrations;
  // Exact-topic overrides; empty string means "no override".
  std::unordered_map<void *, std::string> _actor_ros_topic_names;
  // Vehicles registered with enable_autoware_control — the only ones whose
  // vehicle-status stream is accepted and published.
  std::unordered_set<void *> _autoware_vehicles;
  // Lazily-created six-report publisher per Autoware vehicle. NOTE: report
  // topics are fixed absolute names, so only one Autoware ego per simulation
  // is supported (tier4 semantics).
  std::unordered_map<void *, std::shared_ptr<AutowareVehicleStatusPublisher>>
      _autoware_status_publishers;
  // tier4: sensorless localization publisher per Autoware vehicle (fixed topics,
  // so one Autoware ego per simulation, as for the status publishers).
  std::unordered_map<void *, std::shared_ptr<AutowareLocalizationPublisher>>
      _autoware_localization_publishers;
  // tier4: object recognition publishers per sensor.other.autoware_objects.
  std::unordered_map<void *, std::shared_ptr<AutowareObjectsPublisher>>
      _autoware_objects_publishers;
  std::unordered_map<void *, std::vector<void *>> _actor_parents;
  std::atomic<bool> _external_clock{false};
  std::shared_ptr<CarlaClockPublisher> _clock_publisher;
  std::unordered_map<void *, std::shared_ptr<BasePublisher>> _publishers;
  std::unordered_map<void *, std::shared_ptr<CarlaCameraPublisher>> _camera_publishers;
  std::unordered_map<void *, std::shared_ptr<CarlaTransformPublisher>> _transforms;
  std::unordered_set<carla::streaming::detail::stream_id_type> _publish_stream;
  std::unordered_map<void *, ActorCallback> _actor_callbacks;
  std::unordered_multimap<void *, std::shared_ptr<BaseSubscriber>> _subscribers;
  // tier4: see SetCameraImageTopicSuffix.
  std::string _camera_image_topic_suffix{"image"};
  // tier4: see SetSensorQos (indexed by SensorQosClass).
  std::optional<QosProfile> _sensor_qos[3];
#if defined(WITH_ROS2_DEMO)
  std::shared_ptr<BasicSubscriber> _basic_subscriber;
  std::shared_ptr<BasicPublisher> _basic_publisher;
  std::unordered_map<void *, ActorMessageCallback> _actor_message_callbacks;
#endif
};

}  // namespace ros2
}  // namespace carla
