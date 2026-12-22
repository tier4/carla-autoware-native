// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: engine-independent parts of sensor.other.autoware_objects (object
// ground truth and simulated object detection for Autoware): classification,
// object identity, kinematics from successive poses, LiDAR visibility
// aggregation, the sample schedule and the publishing delay queue.

#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace carla {
namespace ros2 {
namespace autoware_objects {

// ===========================================================================
// Classification
// ===========================================================================

/// autoware_perception_msgs/ObjectClassification labels.
enum Label : uint8_t {
  UNKNOWN = 0u,
  CAR = 1u,
  TRUCK = 2u,
  BUS = 3u,
  TRAILER = 4u,
  MOTORCYCLE = 5u,
  BICYCLE = 6u,
  PEDESTRIAN = 7u,
  ANIMAL = 8u,
  HAZARD = 9u,
  OVER_DRIVABLE = 10u,
  UNDER_DRIVABLE = 11u,
};

inline std::string ToLower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

inline std::string Trim(const std::string &s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::string{};
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

/// Label from its name ("CAR", "car", "Truck", ...); false if unknown.
inline bool LabelFromName(const std::string &name, uint8_t &label) {
  static const std::map<std::string, uint8_t> kNames = {
      {"unknown", UNKNOWN}, {"car", CAR}, {"truck", TRUCK}, {"bus", BUS},
      {"trailer", TRAILER}, {"motorcycle", MOTORCYCLE}, {"motorbike", MOTORCYCLE},
      {"bicycle", BICYCLE}, {"pedestrian", PEDESTRIAN}, {"animal", ANIMAL},
      {"hazard", HAZARD}, {"over_drivable", OVER_DRIVABLE}, {"under_drivable", UNDER_DRIVABLE}};
  const auto it = kNames.find(ToLower(Trim(name)));
  if (it == kNames.end()) {
    return false;
  }
  label = it->second;
  return true;
}

/// CARLA semantic tags (carla::rpc::CityObjectLabel) that name a class.
enum class SemanticTag : uint8_t {
  Pedestrians = 12u,
  Rider = 13u,
  Car = 14u,
  Truck = 15u,
  Bus = 16u,
  Train = 17u,
  Motorcycle = 18u,
  Bicycle = 19u,
};

/// What the classification looks at for one actor.
struct ClassificationInput {
  bool is_walker = false;
  std::string type_id;      // blueprint id, e.g. "vehicle.byd.j6gen2"
  std::string base_type;    // vehicle attribute (car, truck, van, bus, motorcycle, bicycle, trailer)
  std::string special_type; // vehicle attribute (e.g. "electric", "emergency")
  int number_of_wheels = 0;
  std::vector<uint8_t> semantic_tags;
};

/// Blueprint-id overrides: "vehicle.byd.j6gen2=BUS;vehicle.carlamotors.*=TRUCK".
/// A pattern ending with '*' matches every id with that prefix; the first
/// matching entry wins.
struct ClassificationOverrides {
  std::vector<std::pair<std::string, uint8_t>> entries;

  /// Parses the attribute value; malformed entries are reported in `error`
  /// and skipped.
  static ClassificationOverrides Parse(const std::string &text, std::string *error = nullptr) {
    ClassificationOverrides result;
    std::string::size_type begin = 0u;
    while (begin <= text.size()) {
      auto end = text.find_first_of(";,", begin);
      if (end == std::string::npos) {
        end = text.size();
      }
      const std::string item = Trim(text.substr(begin, end - begin));
      if (!item.empty()) {
        const auto eq = item.find('=');
        uint8_t label = UNKNOWN;
        if (eq == std::string::npos || eq == 0u ||
            !LabelFromName(item.substr(eq + 1u), label)) {
          if (error != nullptr) {
            *error += (error->empty() ? "" : "; ") + std::string("bad override '") + item + "'";
          }
        } else {
          result.entries.emplace_back(ToLower(Trim(item.substr(0u, eq))), label);
        }
      }
      begin = end + 1u;
    }
    return result;
  }

  bool Find(const std::string &type_id, uint8_t &label) const {
    const std::string id = ToLower(type_id);
    for (const auto &entry : entries) {
      const std::string &pattern = entry.first;
      const bool wildcard = !pattern.empty() && pattern.back() == '*';
      const bool match = wildcard
          ? id.compare(0u, pattern.size() - 1u, pattern, 0u, pattern.size() - 1u) == 0
          : id == pattern;
      if (match) {
        label = entry.second;
        return true;
      }
    }
    return false;
  }
};

/// Autoware label of a CARLA actor. Order: walker -> PEDESTRIAN; blueprint
/// override; vehicle base_type; semantic tags of the actor (Rider and
/// Pedestrians ignored: a ridden two-wheeler is one object, rider included);
/// two wheels -> MOTORCYCLE; otherwise UNKNOWN. "van" maps to CAR (Autoware's
/// CAR covers passenger vans; TRUCK is for goods vehicles).
inline uint8_t Classify(const ClassificationInput &in, const ClassificationOverrides &overrides) {
  if (in.is_walker) {
    return PEDESTRIAN;
  }
  uint8_t label = UNKNOWN;
  if (overrides.Find(in.type_id, label)) {
    return label;
  }
  const std::string base_type = ToLower(Trim(in.base_type));
  if (base_type == "car" || base_type == "van") return CAR;
  if (base_type == "truck") return TRUCK;
  if (base_type == "bus") return BUS;
  if (base_type == "trailer") return TRAILER;
  if (base_type == "motorcycle" || base_type == "motorbike") return MOTORCYCLE;
  if (base_type == "bicycle" || base_type == "bycicle") return BICYCLE;
  const auto has = [&in](SemanticTag tag) {
    return std::find(in.semantic_tags.begin(), in.semantic_tags.end(),
        static_cast<uint8_t>(tag)) != in.semantic_tags.end();
  };
  if (has(SemanticTag::Bus)) return BUS;
  if (has(SemanticTag::Truck)) return TRUCK;
  if (has(SemanticTag::Motorcycle)) return MOTORCYCLE;
  if (has(SemanticTag::Bicycle)) return BICYCLE;
  if (has(SemanticTag::Car)) return CAR;
  if (in.number_of_wheels == 2) return MOTORCYCLE;
  return UNKNOWN;
}

// ===========================================================================
// Identity
// ===========================================================================

/// How the object UUIDs are made ("uuid_source" attribute).
enum class UuidSource : uint8_t {
  /// From the episode and the CARLA actor id (unique within a server run,
  /// reproducible when actors are spawned in the same order).
  ActorId = 0u,
  /// From the actor's role_name when it is set (not one of the blueprint
  /// defaults), else as ActorId. Scenario tools that name their entities
  /// through role_name (ss2_carla_bridge) get the same UUID in every run.
  RoleName = 1u,
};

/// role_name values CARLA blueprints use by default; never unique.
inline bool IsDefaultRoleName(const std::string &role_name) {
  const std::string r = ToLower(Trim(role_name));
  return r.empty() || r == "autopilot" || r == "pedestrian" || r == "prop" || r == "default";
}

std::array<uint8_t, 16> Uuid5(const std::array<uint8_t, 16> &ns, const std::string &name);

/// Deterministic name-based UUID (version 5, SHA-1) in a fixed namespace
/// (9a3f5a8e-63d7-5b55-9a51-2f0a1d6c8e41).
inline std::array<uint8_t, 16> NameUuid(const std::string &name) {
  static const std::array<uint8_t, 16> kNamespace = {
      0x9a, 0x3f, 0x5a, 0x8e, 0x63, 0xd7, 0x5b, 0x55,
      0x9a, 0x51, 0x2f, 0x0a, 0x1d, 0x6c, 0x8e, 0x41};
  return Uuid5(kNamespace, name);
}

inline std::string ActorUuidName(uint64_t episode_id, uint32_t actor_id) {
  return "carla/episode/" + std::to_string(episode_id) + "/actor/" + std::to_string(actor_id);
}

inline std::string RoleUuidName(const std::string &role_name) {
  return "carla/role_name/" + role_name;
}

/// Assigns the UUID of every actor once and keeps it for the actor's life.
/// With UuidSource::RoleName, a role_name already used by another live actor
/// falls back to the actor id (and is reported once via `duplicates`).
class IdentityRegistry {
public:
  explicit IdentityRegistry(UuidSource source = UuidSource::ActorId) : _source(source) {}

  void SetSource(UuidSource source) { _source = source; }

  const std::array<uint8_t, 16> &Get(
      uint64_t episode_id, uint32_t actor_id, const std::string &role_name) {
    auto it = _by_actor.find(actor_id);
    if (it != _by_actor.end()) {
      return it->second.uuid;
    }
    Entry entry;
    if (_source == UuidSource::RoleName && !IsDefaultRoleName(role_name)) {
      if (_roles_in_use.count(role_name) == 0u) {
        entry.role_name = role_name;
        entry.uuid = NameUuid(RoleUuidName(role_name));
        _roles_in_use[role_name] = actor_id;
      } else {
        ++duplicates;
        entry.uuid = NameUuid(ActorUuidName(episode_id, actor_id));
      }
    } else {
      entry.uuid = NameUuid(ActorUuidName(episode_id, actor_id));
    }
    return _by_actor.emplace(actor_id, std::move(entry)).first->second.uuid;
  }

  /// Forgets actors that no longer exist (call with the live ids).
  template <typename IsAlive>
  void Prune(IsAlive &&is_alive) {
    for (auto it = _by_actor.begin(); it != _by_actor.end();) {
      if (!is_alive(it->first)) {
        if (!it->second.role_name.empty()) {
          _roles_in_use.erase(it->second.role_name);
        }
        it = _by_actor.erase(it);
      } else {
        ++it;
      }
    }
  }

  std::size_t Size() const { return _by_actor.size(); }

  /// Role names that were already in use when another actor got them.
  uint64_t duplicates = 0u;

private:
  struct Entry {
    std::array<uint8_t, 16> uuid{};
    std::string role_name;
  };
  UuidSource _source;
  std::unordered_map<uint32_t, Entry> _by_actor;
  std::unordered_map<std::string, uint32_t> _roles_in_use;
};

// ===========================================================================
// Kinematics
// ===========================================================================

/// A map-frame pose sample of one object (meters, radians, seconds).
struct PoseSample {
  double t = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

/// Velocity of an object in the map frame plus yaw rate.
struct KinematicsEstimate {
  enum class Origin : uint8_t {
    /// No previous sample (first sample of the actor, or reset): zero.
    None = 0u,
    /// Finite difference of the poses of two samples.
    FiniteDifference = 1u,
    /// Given by the simulation (physics) and passed through.
    Simulation = 2u,
  };
  Origin origin = Origin::None;
  double vx = 0.0;   // map frame, m/s
  double vy = 0.0;
  double vz = 0.0;
  double yaw_rate = 0.0;  // rad/s
  double ax = 0.0;   // map frame, m/s^2 (finite difference of the velocity)
  double ay = 0.0;
  double az = 0.0;
  bool has_acceleration = false;
};

inline double WrapAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

/// Velocity and yaw rate from successive poses of each object, for objects
/// whose simulation velocity is not authoritative (NPCs moved with
/// set_transform and without physics, whose engine velocity is zero or stale).
/// - First sample of an actor (or after a reset): no velocity (Origin::None).
/// - dt <= min_dt (same or older time): the previous estimate is kept.
/// - A step whose implied speed is above max_speed (a teleport) or a gap
///   longer than max_gap restarts the history at this sample (Origin::None).
/// - The difference spans at least `window` seconds of history when that much
///   is available (0: the previous sample), so a pose applied a frame late
///   does not show up as a doubled and a zero speed.
/// - Yaw differences are wrapped to (-pi, pi] step by step.
/// Acceleration is the difference of the velocity estimates over the same span.
class KinematicsTracker {
public:
  struct Config {
    double min_dt = 1.0e-4;
    double max_gap = 1.0;
    double max_speed = 120.0;  // m/s
    double window = 0.0;       // s
  };

  KinematicsTracker() = default;
  explicit KinematicsTracker(const Config &config) : _config(config) {}

  void SetWindow(double window) { _config.window = std::max(0.0, window); }

  KinematicsEstimate Update(uint32_t actor_id, const PoseSample &pose) {
    auto it = _states.find(actor_id);
    if (it == _states.end()) {
      State state;
      state.history.push_back(Entry{pose, pose.yaw, KinematicsEstimate{}});
      _states.emplace(actor_id, std::move(state));
      return KinematicsEstimate{};
    }
    State &state = it->second;
    const Entry &last = state.history.back();
    const double dt = pose.t - last.pose.t;
    if (dt <= _config.min_dt) {
      return last.estimate;  // same sample time: keep what we had
    }
    const double dx = pose.x - last.pose.x;
    const double dy = pose.y - last.pose.y;
    const double dz = pose.z - last.pose.z;
    if (dt > _config.max_gap || std::sqrt(dx * dx + dy * dy + dz * dz) / dt > _config.max_speed) {
      state.history.clear();
      state.history.push_back(Entry{pose, pose.yaw, KinematicsEstimate{}});
      ++resets;
      return KinematicsEstimate{};
    }
    const double unwrapped = last.unwrapped_yaw + WrapAngle(pose.yaw - last.pose.yaw);
    // Oldest sample that still leaves at least `window` seconds to this one.
    while (state.history.size() > 1u &&
           pose.t - state.history[1].pose.t >= _config.window - 1.0e-9) {
      state.history.pop_front();
    }
    const Entry &ref = state.history.front();
    const double span = pose.t - ref.pose.t;
    KinematicsEstimate e;
    e.origin = KinematicsEstimate::Origin::FiniteDifference;
    e.vx = (pose.x - ref.pose.x) / span;
    e.vy = (pose.y - ref.pose.y) / span;
    e.vz = (pose.z - ref.pose.z) / span;
    e.yaw_rate = (unwrapped - ref.unwrapped_yaw) / span;
    if (ref.estimate.origin == KinematicsEstimate::Origin::FiniteDifference) {
      e.ax = (e.vx - ref.estimate.vx) / span;
      e.ay = (e.vy - ref.estimate.vy) / span;
      e.az = (e.vz - ref.estimate.vz) / span;
      e.has_acceleration = true;
    }
    state.history.push_back(Entry{pose, unwrapped, e});
    return e;
  }

  /// Records a pose without estimating (e.g. for an actor whose velocity comes
  /// from the simulation), so a later switch to finite differences starts warm.
  void Observe(uint32_t actor_id, const PoseSample &pose, const KinematicsEstimate &estimate) {
    State &state = _states[actor_id];
    state.history.clear();
    state.history.push_back(Entry{pose, pose.yaw, estimate});
  }

  template <typename IsAlive>
  void Prune(IsAlive &&is_alive) {
    for (auto it = _states.begin(); it != _states.end();) {
      it = is_alive(it->first) ? std::next(it) : _states.erase(it);
    }
  }

  std::size_t Size() const { return _states.size(); }

  uint64_t resets = 0u;

private:
  struct Entry {
    PoseSample pose;
    double unwrapped_yaw = 0.0;
    KinematicsEstimate estimate;
  };
  struct State {
    std::deque<Entry> history;
  };
  Config _config;
  std::unordered_map<uint32_t, State> _states;
};

/// Map-frame vector -> object (body) frame of an object whose map yaw is `yaw`
/// (Autoware's twist convention: linear.x along the heading).
inline void MapToBody(double yaw, double mx, double my, double &bx, double &by) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  bx = c * mx + s * my;
  by = -s * mx + c * my;
}

// ===========================================================================
// LiDAR visibility
// ===========================================================================

/// carla_autoware_msgs/ObjectLidarVisibility status and source values.
enum class VisibilityStatus : uint8_t {
  NotEvaluated = 0u,
  Visible = 1u,
  NoReturns = 2u,
  NotInScene = 3u,
  NoCapture = 4u,
};

enum class VisibilitySource : uint8_t {
  None = 0u,
  FullResolution = 1u,
  Lightweight = 2u,
};

/// Returns per actor of one LiDAR capture (engine-independent copy of
/// FRGLObjectHits).
struct LidarCapture {
  VisibilitySource source = VisibilitySource::None;
  uint64_t frame = 0u;
  double scene_time = 0.0;
  int64_t rays_cast = 0;
  int64_t rays_full = 0;
  std::unordered_map<uint32_t, uint32_t> hits;  // CARLA actor id -> returns

  /// Rays traced / rays of the full pattern (1 for full resolution).
  double SamplingRatio() const {
    if (rays_full <= 0 || rays_cast <= 0) {
      return source == VisibilitySource::FullResolution ? 1.0 : 0.0;
    }
    return std::min(1.0, static_cast<double>(rays_cast) / static_cast<double>(rays_full));
  }
};

/// Visibility of one object summed over the captures of a sample.
struct ObjectVisibility {
  VisibilityStatus status = VisibilityStatus::NotEvaluated;
  VisibilitySource source = VisibilitySource::None;
  uint32_t observed_points = 0u;
  /// Full-resolution: == observed_points. Lightweight: sum over captures of
  /// observed / sampling ratio (an estimate). NaN when not evaluated.
  double estimated_full_points = std::numeric_limits<double>::quiet_NaN();
  /// observed_points / estimated_full_points (1 for full resolution).
  double sampling_ratio = 0.0;
  uint16_t captures = 0u;
};

/// Combines the captures of one sample into per-object visibility.
/// `in_scene` says whether the object is completely represented in the RGL
/// scene (all its expected entities registered); an object that is not is
/// NotInScene, never NoReturns, even with zero returns: its returns are
/// unknown, not zero.
/// Lightweight and full-resolution captures may be mixed (each capture's
/// count is scaled by its own ratio); the source is Lightweight if any
/// lightweight capture contributed.
inline ObjectVisibility AggregateVisibility(
    uint32_t actor_id,
    bool in_scene,
    const std::vector<const LidarCapture *> &captures,
    uint16_t expected_captures) {
  ObjectVisibility v;
  if (expected_captures == 0u) {
    return v;  // no LiDAR visibility source: NotEvaluated
  }
  if (captures.empty()) {
    v.status = VisibilityStatus::NoCapture;
    return v;
  }
  double estimate = 0.0;
  bool lightweight = false;
  for (const LidarCapture *capture : captures) {
    const double ratio = capture->SamplingRatio();
    if (capture->source == VisibilitySource::Lightweight) {
      lightweight = true;
    }
    const auto it = capture->hits.find(actor_id);
    const uint32_t n = it == capture->hits.end() ? 0u : it->second;
    v.observed_points += n;
    if (ratio > 0.0) {
      estimate += static_cast<double>(n) / ratio;
    }
  }
  v.captures = static_cast<uint16_t>(captures.size());
  v.source = lightweight ? VisibilitySource::Lightweight : VisibilitySource::FullResolution;
  v.estimated_full_points = lightweight ? estimate : static_cast<double>(v.observed_points);
  v.sampling_ratio = lightweight
      ? (estimate > 0.0 ? static_cast<double>(v.observed_points) / estimate
                        : captures.front()->SamplingRatio())
      : 1.0;
  if (!in_scene) {
    v.status = VisibilityStatus::NotInScene;
  } else {
    v.status = v.observed_points > 0u ? VisibilityStatus::Visible : VisibilityStatus::NoReturns;
  }
  return v;
}

/// Seconds since the episode start -> ROS stamp. Rounds to the nanosecond and
/// carries into the seconds (0.9999999997 s is 1 s, not 0 s + 0 ns).
inline void SplitSeconds(double seconds, int32_t &sec, uint32_t &nanosec) {
  const int64_t total = std::llround(seconds * 1.0e9);
  int64_t s = total / 1000000000ll;
  int64_t ns = total % 1000000000ll;
  if (ns < 0) {
    ns += 1000000000ll;
    --s;
  }
  sec = static_cast<int32_t>(s);
  nanosec = static_cast<uint32_t>(ns);
}

// ===========================================================================
// Sample schedule
// ===========================================================================

/// Decides at every simulation frame whether to take a sample, and of which
/// frame.
///
/// Sample times follow a fixed grid (first sample + k * period): a frame that
/// samples late does not push the following samples back, so the mean rate is
/// 1 / period for any simulation step up to the period. Missed grid times are
/// skipped, not made up for.
///
/// With LiDARs a sample waits until each of them has delivered a capture and
/// is taken at the frame of the newest one. The wait is bounded: after 1.5
/// periods the sample is taken with the captures there are, or of the current
/// frame without any if none can be used (none pending, or only captures from
/// before the due time). When no LiDAR has delivered anything for
/// StallTimeout() the samples stop waiting until one delivers again. So the
/// ground truth keeps coming whatever the LiDARs do.
class SampleSchedule {
public:
  static constexpr double kEpsilon = 1.0e-4;

  enum class Action : uint8_t {
    Wait,          ///< no sample now; keep the pending captures
    CaptureFrame,  ///< sample the frame of the newest pending capture, with the pending captures
    CurrentFrame,  ///< sample the current frame, without captures (drop the pending ones)
  };

  void SetPeriod(double period) { _period = std::max(0.0, period); }

  /// Whether a sample of time `t` would be due (and is newer than the last).
  bool Due(double t) const {
    return !_sampled || (t >= _next - kEpsilon && t > _last + 1.0e-9);
  }

  /// A LiDAR delivered a new capture at time `now`.
  void NoteCapture(double now) { _last_capture = now; }

  /// `lidars`: LiDARs expected to deliver; `pending`: how many of them have an
  /// unused capture. `capture_time`: time of the frame of the newest pending
  /// capture, nullopt if there is none or its frame is no longer known.
  Action Decide(double now, std::size_t lidars, std::size_t pending, std::optional<double> capture_time) const {
    if (lidars == 0u) {
      return Due(now) ? Action::CurrentFrame : Action::Wait;
    }
    const double wait = std::max(_period, 0.05);
    const bool timeout = !_sampled || now - _last >= 1.5 * wait - kEpsilon;
    if (pending > 0u && capture_time && Due(*capture_time) && (pending >= lidars || timeout)) {
      return Action::CaptureFrame;
    }
    const bool stalled = now - _last_capture >= StallTimeout();
    return (timeout || stalled) && Due(now) ? Action::CurrentFrame : Action::Wait;
  }

  /// A sample of time `t` was taken.
  void Sampled(double t) {
    if (!_sampled || _period <= 0.0) {
      _next = t + _period;
    } else {
      _next += _period * (std::floor((t - _next + kEpsilon) / _period) + 1.0);
    }
    _last = t;
    _sampled = true;
  }

  double StallTimeout() const { return std::max(1.0, 3.0 * _period); }

private:
  double _period = 0.1;
  double _next = 0.0;
  double _last = 0.0;
  double _last_capture = 0.0;
  bool _sampled = false;
};

// ===========================================================================
// Publishing delay
// ===========================================================================

/// FIFO of samples published `delay` seconds (simulation time) after they
/// were generated. Every ready sample is released in order (several per tick
/// if the tick is longer than the sampling period), so the delay never grows.
template <typename T>
class DelayQueue {
public:
  void Push(double generation_time, T &&sample) {
    _queue.emplace_back(generation_time, std::move(sample));
  }

  /// Moves the samples with generation_time + delay <= now (+ tolerance) out.
  std::vector<T> PopReady(double now, double delay, double tolerance = 1.0e-6) {
    std::vector<T> ready;
    while (!_queue.empty() && _queue.front().first + delay <= now + tolerance) {
      ready.push_back(std::move(_queue.front().second));
      _queue.pop_front();
    }
    return ready;
  }

  void Clear() { _queue.clear(); }
  std::size_t Size() const { return _queue.size(); }

private:
  std::deque<std::pair<double, T>> _queue;
};

} // namespace autoware_objects
} // namespace ros2
} // namespace carla
