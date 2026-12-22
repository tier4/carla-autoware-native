// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: engine-independent logic of sensor.other.autoware_objects.

#include "test.h"

#include <carla/ros2/AutowareDetectionModel.h>
#include <carla/ros2/AutowareMapTransform.h>
#include <carla/ros2/AutowareObjects.h>
#include <carla/ros2/AutowareObjectsTopics.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <string>
#include <vector>

using namespace carla::ros2;
using namespace carla::ros2::autoware_objects;

namespace {
constexpr double kPi = 3.1415926535897932384626433832795;
}  // namespace

// ---------------------------------------------------------------------------
// Map transform
// ---------------------------------------------------------------------------

TEST(autoware_map_transform, default_config_is_handedness_flip) {
  const AutowareLocalizationConfig config;
  const auto p = CarlaToAutowareMap(config, 10.0, 20.0, 3.0, 30.0);
  EXPECT_DOUBLE_EQ(p.x, 10.0);
  EXPECT_DOUBLE_EQ(p.y, -20.0);
  EXPECT_DOUBLE_EQ(p.z, 3.0);
  EXPECT_NEAR(p.yaw, -30.0 * kPi / 180.0, 1e-12);
}

TEST(autoware_map_transform, odaiba_anchor_matches_workspace_relation) {
  // map = (carla_x + 92008.5, -carla_y + 45335.1, carla_z), yaw_map = -yaw_carla
  // (docs/03-coordinates.md): one anchor pair with no rotation or scale.
  AutowareLocalizationConfig config;
  config.reference_map_x = 92008.5;
  config.reference_map_y = 45335.1;
  const auto p = CarlaToAutowareMap(config, -2595.7586, 2124.0659, 5.776, -122.61);
  EXPECT_NEAR(p.x, 89412.7414, 1e-6);
  EXPECT_NEAR(p.y, 43211.0341, 1e-6);
  EXPECT_NEAR(p.z, 5.776, 1e-9);
  EXPECT_NEAR(p.yaw, 2.1400, 1e-3);  // stop point 32 of stop_points.csv
}

TEST(autoware_map_transform, vector_follows_rotation_and_flip) {
  AutowareLocalizationConfig config;
  config.map_to_carla_xy_yaw = kPi / 2.0;
  double x, y, z;
  CarlaToAutowareMapVector(config, 1.0, 0.0, 0.5, x, y, z);
  // Same rotation as the positions: compare with the difference of two points.
  const auto a = CarlaToAutowareMap(config, 0.0, 0.0, 0.0, 0.0);
  const auto b = CarlaToAutowareMap(config, 1.0, 0.0, 0.5, 0.0);
  EXPECT_NEAR(x, b.x - a.x, 1e-12);
  EXPECT_NEAR(y, b.y - a.y, 1e-12);
  EXPECT_NEAR(z, b.z - a.z, 1e-12);
}

// ---------------------------------------------------------------------------
// Classification
// ---------------------------------------------------------------------------

TEST(autoware_objects_classification, walker_is_pedestrian) {
  ClassificationInput in;
  in.is_walker = true;
  in.base_type = "car";
  EXPECT_EQ(Classify(in, {}), PEDESTRIAN);
}

TEST(autoware_objects_classification, base_type_first) {
  ClassificationInput in;
  in.semantic_tags = {static_cast<uint8_t>(SemanticTag::Truck)};
  in.base_type = "Van";
  EXPECT_EQ(Classify(in, {}), CAR);  // the spec's car class includes vans
  in.base_type = "bus";
  EXPECT_EQ(Classify(in, {}), BUS);
  in.base_type = "trailer";
  EXPECT_EQ(Classify(in, {}), TRAILER);
  in.base_type = "bycicle";  // CARLA catalog spelling
  EXPECT_EQ(Classify(in, {}), BICYCLE);
}

TEST(autoware_objects_classification, semantic_tags_then_wheels) {
  ClassificationInput in;
  in.semantic_tags = {static_cast<uint8_t>(SemanticTag::Rider),
                      static_cast<uint8_t>(SemanticTag::Bicycle)};
  EXPECT_EQ(Classify(in, {}), BICYCLE);  // the rider belongs to the bicycle
  in.semantic_tags = {static_cast<uint8_t>(SemanticTag::Pedestrians)};
  in.number_of_wheels = 2;
  EXPECT_EQ(Classify(in, {}), MOTORCYCLE);
  in.number_of_wheels = 4;
  EXPECT_EQ(Classify(in, {}), UNKNOWN);
}

TEST(autoware_objects_classification, overrides) {
  std::string error;
  const auto o = ClassificationOverrides::Parse(
      " vehicle.byd.j6gen2 = BUS ; vehicle.carlamotors.*=truck, nonsense, x=SPACESHIP", &error);
  EXPECT_EQ(o.entries.size(), 2u);
  EXPECT_NE(error.find("nonsense"), std::string::npos);
  EXPECT_NE(error.find("SPACESHIP"), std::string::npos);
  ClassificationInput in;
  in.base_type = "truck";
  in.type_id = "vehicle.byd.J6Gen2";
  EXPECT_EQ(Classify(in, o), BUS);
  in.type_id = "vehicle.carlamotors.firetruck";
  in.base_type = "car";
  EXPECT_EQ(Classify(in, o), TRUCK);
  in.type_id = "vehicle.carlamotor";
  EXPECT_EQ(Classify(in, o), CAR);
}

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

TEST(autoware_objects_identity, uuids_are_deterministic_and_distinct) {
  IdentityRegistry a(UuidSource::ActorId), b(UuidSource::ActorId);
  const auto u1 = a.Get(3u, 10u, "autopilot");
  EXPECT_EQ(u1, b.Get(3u, 10u, "hero"));            // actor id, not role
  EXPECT_NE(u1, a.Get(3u, 11u, "autopilot"));
  EXPECT_NE(u1, IdentityRegistry().Get(4u, 10u, "")); // other episode
  // Stable for the actor's life, even if asked with another role later.
  EXPECT_EQ(a.Get(3u, 10u, "renamed"), u1);
}

TEST(autoware_objects_identity, role_name_source) {
  IdentityRegistry r(UuidSource::RoleName);
  const auto u = r.Get(1u, 5u, "npc_car_1");
  EXPECT_EQ(u, NameUuid(RoleUuidName("npc_car_1")));
  EXPECT_EQ(IdentityRegistry(UuidSource::RoleName).Get(9u, 77u, "npc_car_1"), u);  // across runs
  // Default role names are not unique: actor id.
  EXPECT_EQ(r.Get(1u, 6u, "autopilot"), NameUuid(ActorUuidName(1u, 6u)));
  // A duplicate role falls back to the actor id and is counted.
  EXPECT_EQ(r.Get(1u, 7u, "npc_car_1"), NameUuid(ActorUuidName(1u, 7u)));
  EXPECT_EQ(r.duplicates, 1u);
  // Once the first owner is gone, the role is free again.
  r.Prune([](uint32_t id) { return id != 5u; });
  EXPECT_EQ(r.Get(1u, 8u, "npc_car_1"), u);
}

TEST(autoware_objects_identity, name_uuid_is_version5) {
  // RFC 4122 appendix B-style check: uuid5(DNS, "python.org") from Python's uuid module.
  const std::array<uint8_t, 16> dns = {0x6b, 0xa7, 0xb8, 0x10, 0x9d, 0xad, 0x11, 0xd1,
                                       0x80, 0xb4, 0x00, 0xc0, 0x4f, 0xd4, 0x30, 0xc8};
  const auto py = Uuid5(dns, "python.org");
  const std::array<uint8_t, 16> expected = {0x88, 0x63, 0x13, 0xe1, 0x3b, 0x8a, 0x53, 0x72,
                                            0x9b, 0x90, 0x0c, 0x9a, 0xee, 0x19, 0x9e, 0x5d};
  EXPECT_EQ(py, expected);
  const auto u = NameUuid("x");
  EXPECT_EQ(u[6] >> 4, 5);           // version
  EXPECT_EQ(u[8] & 0xC0, 0x80);      // RFC 4122 variant
}

// ---------------------------------------------------------------------------
// Kinematics
// ---------------------------------------------------------------------------

TEST(autoware_objects_kinematics, finite_difference) {
  KinematicsTracker t;
  const auto first = t.Update(1u, {0.0, 0.0, 0.0, 0.0, 0.0});
  EXPECT_EQ(first.origin, KinematicsEstimate::Origin::None);
  const auto e = t.Update(1u, {0.1, 1.0, 0.5, 0.0, 0.1});
  EXPECT_EQ(e.origin, KinematicsEstimate::Origin::FiniteDifference);
  EXPECT_NEAR(e.vx, 10.0, 1e-9);
  EXPECT_NEAR(e.vy, 5.0, 1e-9);
  EXPECT_NEAR(e.yaw_rate, 1.0, 1e-9);
  EXPECT_FALSE(e.has_acceleration);
  const auto e2 = t.Update(1u, {0.2, 2.2, 1.0, 0.0, 0.2});
  EXPECT_TRUE(e2.has_acceleration);
  EXPECT_NEAR(e2.ax, 20.0, 1e-6);
  // Same time again: the estimate is kept.
  const auto same = t.Update(1u, {0.2, 9.0, 9.0, 0.0, 0.2});
  EXPECT_NEAR(same.vx, e2.vx, 1e-12);
}

TEST(autoware_objects_kinematics, yaw_wraps) {
  KinematicsTracker t;
  t.Update(1u, {0.0, 0.0, 0.0, 0.0, kPi - 0.05});
  const auto e = t.Update(1u, {0.1, 0.0, 0.0, 0.0, -kPi + 0.05});
  EXPECT_NEAR(e.yaw_rate, 1.0, 1e-9);
}

TEST(autoware_objects_kinematics, teleport_and_gap_reset) {
  KinematicsTracker t;
  t.Update(1u, {0.0, 0.0, 0.0, 0.0, 0.0});
  const auto jump = t.Update(1u, {0.1, 100.0, 0.0, 0.0, 0.0});  // 1000 m/s
  EXPECT_EQ(jump.origin, KinematicsEstimate::Origin::None);
  EXPECT_EQ(t.resets, 1u);
  const auto after = t.Update(1u, {0.2, 101.0, 0.0, 0.0, 0.0});
  EXPECT_NEAR(after.vx, 10.0, 1e-9);
  const auto gap = t.Update(1u, {5.0, 102.0, 0.0, 0.0, 0.0});  // 4.8 s gap
  EXPECT_EQ(gap.origin, KinematicsEstimate::Origin::None);
  t.Prune([](uint32_t) { return false; });
  EXPECT_EQ(t.Size(), 0u);
}

TEST(autoware_objects_kinematics, window_smooths_a_late_pose) {
  // 20 Hz frames, 1 m/s, but one pose applied a frame late (0 then 0.1 m).
  KinematicsTracker::Config c;
  c.window = 0.1;
  KinematicsTracker t(c);
  const double xs[] = {0.0, 0.05, 0.10, 0.10, 0.20, 0.25, 0.30};
  std::vector<double> v;
  for (int i = 0; i < 7; ++i) {
    v.push_back(t.Update(1u, {0.05 * i, xs[i], 0.0, 0.0, 0.0}).vx);
  }
  EXPECT_NEAR(v[2], 1.0, 1e-9);   // spans 0.1 s
  EXPECT_NEAR(v[3], 0.5, 1e-9);   // the late frame halves, not zeroes, it
  EXPECT_NEAR(v[4], 1.0, 1e-9);   // and the next one is back to 1 m/s, not 2
  EXPECT_NEAR(v[6], 1.0, 1e-9);
  // Without a window the same sequence gives 0 and 2 m/s.
  KinematicsTracker raw;
  std::vector<double> r;
  for (int i = 0; i < 7; ++i) {
    r.push_back(raw.Update(1u, {0.05 * i, xs[i], 0.0, 0.0, 0.0}).vx);
  }
  EXPECT_NEAR(r[3], 0.0, 1e-9);
  EXPECT_NEAR(r[4], 2.0, 1e-9);
}

TEST(autoware_objects_kinematics, map_to_body) {
  double bx, by;
  MapToBody(kPi / 2.0, 0.0, 3.0, bx, by);  // heading +y, moving +y
  EXPECT_NEAR(bx, 3.0, 1e-12);
  EXPECT_NEAR(by, 0.0, 1e-12);
  MapToBody(0.0, 0.0, 3.0, bx, by);        // heading +x, moving +y: to the left
  EXPECT_NEAR(by, 3.0, 1e-12);
}

// ---------------------------------------------------------------------------
// Visibility
// ---------------------------------------------------------------------------

namespace {
LidarCapture Capture(VisibilitySource source, int64_t cast, int64_t full,
    std::unordered_map<uint32_t, uint32_t> hits) {
  LidarCapture c;
  c.source = source;
  c.rays_cast = cast;
  c.rays_full = full;
  c.hits = std::move(hits);
  return c;
}
}  // namespace

TEST(autoware_objects_visibility, not_evaluated_and_no_capture) {
  EXPECT_EQ(AggregateVisibility(1u, true, {}, 0u).status, VisibilityStatus::NotEvaluated);
  EXPECT_TRUE(std::isnan(AggregateVisibility(1u, true, {}, 0u).estimated_full_points));
  EXPECT_EQ(AggregateVisibility(1u, true, {}, 8u).status, VisibilityStatus::NoCapture);
}

TEST(autoware_objects_visibility, full_resolution_sums_exact_counts) {
  const auto a = Capture(VisibilitySource::FullResolution, 1000, 1000, {{1u, 7u}, {2u, 3u}});
  const auto b = Capture(VisibilitySource::FullResolution, 500, 500, {{1u, 5u}});
  const auto v = AggregateVisibility(1u, true, {&a, &b}, 2u);
  EXPECT_EQ(v.status, VisibilityStatus::Visible);
  EXPECT_EQ(v.source, VisibilitySource::FullResolution);
  EXPECT_EQ(v.observed_points, 12u);
  EXPECT_DOUBLE_EQ(v.estimated_full_points, 12.0);
  EXPECT_DOUBLE_EQ(v.sampling_ratio, 1.0);
  EXPECT_EQ(v.captures, 2u);
  const auto zero = AggregateVisibility(3u, true, {&a, &b}, 2u);
  EXPECT_EQ(zero.status, VisibilityStatus::NoReturns);
}

TEST(autoware_objects_visibility, not_in_scene_is_never_no_returns) {
  const auto a = Capture(VisibilitySource::FullResolution, 1000, 1000, {});
  EXPECT_EQ(AggregateVisibility(9u, false, {&a}, 1u).status, VisibilityStatus::NotInScene);
  const auto b = Capture(VisibilitySource::FullResolution, 1000, 1000, {{9u, 4u}});
  EXPECT_EQ(AggregateVisibility(9u, false, {&b}, 1u).status, VisibilityStatus::NotInScene);
}

TEST(autoware_objects_visibility, lightweight_estimates_per_capture_ratio) {
  const auto a = Capture(VisibilitySource::Lightweight, 100, 1000, {{1u, 2u}});  // 0.1
  const auto b = Capture(VisibilitySource::Lightweight, 200, 1000, {{1u, 4u}});  // 0.2
  const auto v = AggregateVisibility(1u, true, {&a, &b}, 2u);
  EXPECT_EQ(v.source, VisibilitySource::Lightweight);
  EXPECT_EQ(v.observed_points, 6u);
  EXPECT_DOUBLE_EQ(v.estimated_full_points, 2.0 / 0.1 + 4.0 / 0.2);
  EXPECT_NEAR(v.sampling_ratio, 6.0 / 40.0, 1e-12);
  const auto none = AggregateVisibility(7u, true, {&a, &b}, 2u);
  EXPECT_EQ(none.status, VisibilityStatus::NoReturns);
  EXPECT_DOUBLE_EQ(none.estimated_full_points, 0.0);
  EXPECT_DOUBLE_EQ(none.sampling_ratio, 0.1);
}

// ---------------------------------------------------------------------------
// Delay queue
// ---------------------------------------------------------------------------

TEST(autoware_objects_delay, releases_in_order_and_all_ready) {
  DelayQueue<int> q;
  q.Push(0.0, 1);
  q.Push(0.1, 2);
  q.Push(0.2, 3);
  EXPECT_TRUE(q.PopReady(0.25, 0.3).empty());
  const auto r = q.PopReady(0.4, 0.3);  // a long tick: two at once
  ASSERT_EQ(r.size(), 2u);
  EXPECT_EQ(r[0], 1);
  EXPECT_EQ(r[1], 2);
  EXPECT_EQ(q.PopReady(0.5, 0.3).size(), 1u);
  q.Push(1.0, 4);
  EXPECT_EQ(q.PopReady(1.0, 0.0).size(), 1u);  // no delay: same tick
}

// ---------------------------------------------------------------------------
// Sample schedule, stamps and topics
// ---------------------------------------------------------------------------

namespace {
/// Drives a SampleSchedule as the sensor does: `lidars` LiDARs, each with at most
/// one pending capture of a known frame time.
struct ScheduleRun {
  SampleSchedule schedule;
  std::vector<std::optional<double>> pending;
  std::vector<double> times;       // frame times sampled
  std::vector<std::size_t> used;   // captures used by each sample

  explicit ScheduleRun(std::size_t lidars, double period = 0.1) : pending(lidars) { schedule.SetPeriod(period); }

  void Capture(std::size_t lidar, double frame_time, double now) {
    pending[lidar] = frame_time;
    schedule.NoteCapture(now);
  }

  void Step(double now) {
    std::size_t n = 0u;
    std::optional<double> newest;
    for (const auto &p : pending) {
      if (p) {
        ++n;
        newest = std::max(newest.value_or(*p), *p);
      }
    }
    switch (schedule.Decide(now, pending.size(), n, newest)) {
      case SampleSchedule::Action::Wait:
        return;
      case SampleSchedule::Action::CaptureFrame:
        times.push_back(*newest);
        used.push_back(n);
        break;
      case SampleSchedule::Action::CurrentFrame:
        times.push_back(now);
        used.push_back(0u);
        break;
    }
    schedule.Sampled(times.back());
    for (auto &p : pending) {
      p.reset();
    }
  }
};
}  // namespace

TEST(autoware_objects_schedule, rate_does_not_drift_with_the_fixed_step) {
  for (const double step : {0.01, 0.03, 0.04, 0.05, 1.0 / 30.0, 0.1}) {
    ScheduleRun run(0u);
    for (int i = 0; i * step < 12.0 - 1.0e-6; ++i) {
      run.Step(i * step);
    }
    EXPECT_NEAR(static_cast<double>(run.times.size()), 120.0, 1.0) << "step " << step;
  }
  // A step above the period: every frame once, no catching up.
  ScheduleRun slow(0u);
  for (int i = 0; i < 20; ++i) {
    slow.Step(i * 0.25);
  }
  EXPECT_EQ(slow.times.size(), 20u);
  // Period 0: every frame.
  ScheduleRun every(0u, 0.0);
  for (int i = 0; i < 20; ++i) {
    every.Step(i * 0.05);
    every.Step(i * 0.05);  // the same time again is no new sample
  }
  EXPECT_EQ(every.times.size(), 20u);
}

TEST(autoware_objects_schedule, waits_for_every_lidar) {
  ScheduleRun run(2u);
  for (int i = 1; i <= 200; ++i) {  // 20 Hz frames, both LiDARs at 10 Hz in different frames
    const double t = i * 0.05;
    run.Capture(i % 2, t, t);
    run.Step(t);
  }
  ASSERT_GT(run.times.size(), 95u);
  for (std::size_t i = 2u; i < run.used.size(); ++i) {
    EXPECT_EQ(run.used[i], 2u) << i;
  }
}

TEST(autoware_objects_schedule, a_lidar_that_stops_does_not_stop_the_other) {
  ScheduleRun run(2u);
  for (int i = 0; i <= 200; ++i) {
    const double t = i * 0.05;
    if (i % 2 == 0) {
      run.Capture(0u, t, t);
      if (t < 2.0) {
        run.Capture(1u, t, t);
      }
    }
    run.Step(t);
  }
  EXPECT_GE(run.times.size(), 98u);
  EXPECT_EQ(run.used.back(), 1u);
}

// Regression: a capture from before the due time left pending when every LiDAR
// stops kept the ground truth waiting for that capture's frame for ever.
TEST(autoware_objects_schedule, sampling_survives_when_every_lidar_stops) {
  ScheduleRun run(2u);
  for (int i = 0; i <= 200; ++i) {
    const double t = i * 0.05;
    if (t < 1.01 && i % 2 == 0) {
      run.Capture(0u, t, t);
      run.Capture(1u, t, t);
    }
    if (i == 21) {
      run.Capture(0u, t, t);  // 1.05 s: the next sample is due at 1.1 s
    }
    run.Step(t);
  }
  const auto after = std::count_if(run.times.begin(), run.times.end(), [](double t) { return t > 1.01; });
  // 10 Hz once the LiDARs count as stalled, 1.5 periods apart before that.
  EXPECT_GE(after, 85);
  for (std::size_t i = 1u; i < run.times.size(); ++i) {
    EXPECT_LE(run.times[i] - run.times[i - 1u], 0.15 + 1.0e-6);
  }
  EXPECT_EQ(run.used.back(), 0u);
  // A LiDAR that comes back is used again.
  for (int i = 201; i <= 240; ++i) {
    const double t = i * 0.05;
    if (i % 2 == 0) {
      run.Capture(0u, t, t);
      run.Capture(1u, t, t);
    }
    run.Step(t);
  }
  EXPECT_EQ(run.used.back(), 2u);
}

TEST(autoware_objects_schedule, a_capture_whose_frame_is_forgotten_is_dropped) {
  SampleSchedule s;
  s.SetPeriod(0.1);
  s.Sampled(1.0);
  s.NoteCapture(1.0);
  EXPECT_EQ(s.Decide(1.1, 1u, 1u, std::nullopt), SampleSchedule::Action::Wait);
  EXPECT_EQ(s.Decide(1.15, 1u, 1u, std::nullopt), SampleSchedule::Action::CurrentFrame);
}

TEST(autoware_objects_stamp, nanoseconds_carry) {
  int32_t sec = 0;
  uint32_t nsec = 0u;
  SplitSeconds(0.9999999997, sec, nsec);
  EXPECT_EQ(sec, 1);
  EXPECT_EQ(nsec, 0u);
  SplitSeconds(12.25, sec, nsec);
  EXPECT_EQ(sec, 12);
  EXPECT_EQ(nsec, 250000000u);
}

TEST(autoware_objects_topics, duplicates_are_disabled) {
  using namespace carla::ros2;
  AutowareObjectsTopics t{"/a", "/b", "/c"};
  EXPECT_TRUE(DisableDuplicateTopics(t).empty());
  EXPECT_EQ(t.detected_objects, "/a");
  // The same DDS topic with and without the leading slash; ground truth wins.
  AutowareObjectsTopics d{"objects", "/objects", "/visibility"};
  const auto off = DisableDuplicateTopics(d);
  ASSERT_EQ(off.size(), 1u);
  EXPECT_EQ(off[0], "objects");
  EXPECT_TRUE(d.detected_objects.empty());
  EXPECT_EQ(d.ground_truth_objects, "/objects");
  EXPECT_EQ(d.object_visibility, "/visibility");
  // Outputs that are off do not collide with each other.
  AutowareObjectsTopics off_topics{"", "", ""};
  EXPECT_TRUE(DisableDuplicateTopics(off_topics).empty());
}

// ---------------------------------------------------------------------------
// Detection model
// ---------------------------------------------------------------------------

namespace {
const char *kModelJson = R"({
  "schema": "carla_autoware_detection_model/v1",
  "description": "test",
  "distance_metric": "xy_base_link_to_box_center_m",
  "points_metric": "num_lidar_pts_all_lidars_in_gt_box",
  "interpolation": "nearest",
  "classes": {
    "CAR": {
      "distance_edges_m": [0, 50, 100],
      "points_edges": [0, 1, 10, 100],
      "probability": [[0.0, 0.5, 0.9], [0.0, 0.25, 0.8]],
      "samples": [[10, 20, 30], [5, 6, 7]]
    },
    "PEDESTRIAN": {
      "distance_edges_m": [0, 100],
      "points_edges": [0, 5],
      "probability": [[0.1]]
    }
  },
  "class_fallbacks": {"TRAILER": "CAR"},
  "logistic": {"CAR": {"intercept": -2.0, "coef_log1p_points": 1.0, "coef_distance_m": -0.01, "coef_interaction": 0.0}}
})";
}  // namespace

TEST(autoware_detection_model, passthrough) {
  DetectionModel m;
  EXPECT_EQ(m.Probability(CAR, 0.0, 10.0), 0.0);
  EXPECT_EQ(m.Probability(CAR, 1.0, 10.0), 1.0);
  EXPECT_EQ(m.Probability(CAR, std::nan(""), 10.0), 1.0);  // clairvoyant
}

TEST(autoware_detection_model, lut_nearest_and_fallback) {
  DetectionModel m;
  std::string error;
  ASSERT_TRUE(ParseDetectionModelJson(kModelJson, DetectionModelKind::Lut, m, error)) << error;
  EXPECT_EQ(m.description, "test");
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 0.0, 10.0), 0.0);
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 5.0, 10.0), 0.5);
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 5000.0, 10.0), 0.9);  // open last bin
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 5.0, 70.0), 0.25);
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 5.0, 900.0), 0.25);   // clamped
  EXPECT_DOUBLE_EQ(m.Probability(TRAILER, 50.0, 70.0), 0.8);   // fallback
  EXPECT_DOUBLE_EQ(m.Probability(PEDESTRIAN, 3.0, 10.0), 0.1);
  EXPECT_DOUBLE_EQ(m.Probability(CAR, std::nan(""), 70.0), 0.8);  // no count: top bin
  // A class without a table falls back to the passthrough rule.
  EXPECT_DOUBLE_EQ(m.Probability(BUS, 0.0, 10.0), 0.0);
  EXPECT_DOUBLE_EQ(m.Probability(BUS, 3.0, 10.0), 1.0);
}

TEST(autoware_detection_model, lut_bilinear_keeps_zero_bin) {
  DetectionModel m;
  std::string error;
  std::string json = kModelJson;
  json.replace(json.find("\"nearest\""), 9, "\"bilinear\"");
  ASSERT_TRUE(ParseDetectionModelJson(json, DetectionModelKind::Lut, m, error)) << error;
  ASSERT_TRUE(m.bilinear);
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 0.0, 25.0), 0.0);    // zero points never blend
  EXPECT_DOUBLE_EQ(m.Probability(CAR, 30.0, 25.0), 0.9);   // past the top bin center: clamped
  const double p = m.Probability(CAR, 8.0, 25.0);           // between the centers of bins 1 and 2
  EXPECT_GT(p, 0.5);
  EXPECT_LT(p, 0.9);
  const double far = m.Probability(CAR, 8.0, 75.0);
  EXPECT_LT(far, p);                                         // farther: lower
  for (double d : {0.0, 10.0, 49.0, 51.0, 99.0, 200.0}) {
    for (double n : {0.0, 1.0, 2.0, 9.0, 11.0, 99.0, 1000.0}) {
      const double q = m.Probability(CAR, n, d);
      EXPECT_GE(q, 0.0);
      EXPECT_LE(q, 1.0);
    }
  }
}

TEST(autoware_detection_model, logistic) {
  DetectionModel m;
  std::string error;
  ASSERT_TRUE(ParseDetectionModelJson(kModelJson, DetectionModelKind::Logistic, m, error)) << error;
  const double p = m.Probability(CAR, 10.0, 20.0);
  EXPECT_NEAR(p, 1.0 / (1.0 + std::exp(-(-2.0 + std::log1p(10.0) - 0.2))), 1e-12);
}

TEST(autoware_detection_model, schema_errors) {
  DetectionModel m;
  std::string error;
  EXPECT_FALSE(ParseDetectionModelJson("{}", DetectionModelKind::Lut, m, error));
  EXPECT_FALSE(ParseDetectionModelJson("not json", DetectionModelKind::Lut, m, error));
  EXPECT_FALSE(ParseDetectionModelJson(
      R"({"schema":"carla_autoware_detection_model/v1","logistic":{}})",
      DetectionModelKind::Logistic, m, error));
  std::string bad = kModelJson;
  bad.replace(bad.find("[[0.1]]"), 7, "[[1.5]]");
  EXPECT_FALSE(ParseDetectionModelJson(bad, DetectionModelKind::Lut, m, error));
  EXPECT_NE(error.find("[0, 1]"), std::string::npos);
  std::string shape = kModelJson;
  shape.replace(shape.find("[[0.1]]"), 7, "[[0.1, 0.2]]");
  EXPECT_FALSE(ParseDetectionModelJson(shape, DetectionModelKind::Lut, m, error));
  EXPECT_EQ(m.kind, DetectionModelKind::Passthrough);  // left unchanged
}

TEST(autoware_detection_model, rng_is_reproducible) {
  Rng a(42u), b(42u), c(43u);
  bool differs = false;
  for (int i = 0; i < 1000; ++i) {
    const uint64_t x = a.Next();
    EXPECT_EQ(x, b.Next());
    differs |= x != c.Next();
  }
  EXPECT_TRUE(differs);
  Rng r(7u);
  double sum = 0.0, sum2 = 0.0;
  const int n = 200000;
  for (int i = 0; i < n; ++i) {
    const double v = r.Normal();
    sum += v;
    sum2 += v * v;
  }
  EXPECT_NEAR(sum / n, 0.0, 0.01);
  EXPECT_NEAR(sum2 / n, 1.0, 0.02);
}

TEST(autoware_detection_model, decisions_follow_probability_and_noise) {
  DetectionModel m;  // passthrough
  DetectionNoise noise;
  noise.missing_probability = 0.25;
  noise.position_stddev = 2.0;
  Rng rng(1u);
  int detected = 0;
  double sx = 0.0;
  const int n = 100000;
  for (int i = 0; i < n; ++i) {
    const auto d = DecideDetection(m, noise, rng, CAR, 10.0, 5.0, true);
    detected += d.detected ? 1 : 0;
    sx += d.dx * d.dx;
  }
  EXPECT_NEAR(static_cast<double>(detected) / n, 0.75, 0.01);
  EXPECT_NEAR(std::sqrt(sx / n), 2.0, 0.03);
  // Not evaluable: never detected, but the same number of draws.
  Rng r1(5u), r2(5u);
  DecideDetection(m, noise, r1, CAR, 10.0, 5.0, false);
  DecideDetection(m, noise, r2, CAR, 10.0, 5.0, true);
  EXPECT_EQ(r1.Next(), r2.Next());
}

TEST(autoware_detection_model, object_sample_seeds) {
  const auto a = NameUuid("a");
  const auto b = NameUuid("b");
  EXPECT_EQ(ObjectSampleSeed(7u, a, 3u), ObjectSampleSeed(7u, a, 3u));
  std::set<uint64_t> seeds;
  for (uint64_t seed : {0u, 7u}) {
    for (const auto &u : {a, b}) {
      for (uint64_t i = 0u; i < 100u; ++i) {
        seeds.insert(ObjectSampleSeed(seed, u, i));
      }
    }
  }
  EXPECT_EQ(seeds.size(), 400u);
}

TEST(autoware_detection_model, persistence_keeps_p_and_correlates) {
  // Constant p = 0.6, tau = 1 s, samples every 0.1 s.
  DetectionModel m;
  m.kind = DetectionModelKind::Logistic;
  DetectionLogistic lg;
  lg.intercept = std::log(0.6 / 0.4);
  m.logistic[CAR] = lg;
  m.persistence_tau[CAR] = 1.0;
  DetectionPersistence persistence;
  DetectionNoise noise;
  int n = 0, det = 0, after_det = 0, det_after_det = 0, after_miss = 0, det_after_miss = 0;
  bool prev = false;
  for (int i = 0; i < 200000; ++i) {
    Rng rng(ObjectSampleSeed(3u, NameUuid("x"), static_cast<uint64_t>(i)));
    const auto d = DecideDetection(m, noise, rng, CAR, 10.0, 5.0, true, &persistence, 1u, 0.1 * i);
    if (i > 0) {
      (prev ? after_det : after_miss) += 1;
      (prev ? det_after_det : det_after_miss) += d.detected ? 1 : 0;
    }
    prev = d.detected;
    n += 1;
    det += d.detected ? 1 : 0;
  }
  const double a = std::exp(-0.1);
  EXPECT_NEAR(static_cast<double>(det) / n, 0.6, 0.01);                                  // stationary p
  EXPECT_NEAR(static_cast<double>(det_after_det) / after_det, 0.6 + 0.4 * a, 0.01);    // persistence
  EXPECT_NEAR(static_cast<double>(det_after_miss) / after_miss, 0.6 * (1.0 - a), 0.01);
}

TEST(autoware_detection_model, persistence_off_without_tau_and_for_new_objects) {
  DetectionPersistence persistence;
  EXPECT_DOUBLE_EQ(persistence.Probability(1u, 1.0, 0.3, 1.0), 0.3);  // never seen
  persistence.Record(1u, 1.0, true);
  EXPECT_DOUBLE_EQ(persistence.Probability(1u, 1.1, 0.3, 0.0), 0.3);  // tau 0
  EXPECT_NEAR(persistence.Probability(1u, 1.1, 0.3, 1.0), 0.3 + 0.7 * std::exp(-0.1), 1e-12);
  EXPECT_DOUBLE_EQ(persistence.Probability(1u, 100.0, 0.3, 1.0), 0.3);  // long gap
  persistence.Prune([](uint32_t) { return false; });
  EXPECT_DOUBLE_EQ(persistence.Probability(1u, 1.1, 0.3, 1.0), 0.3);
}

TEST(autoware_detection_model, persistence_range_and_more_classes_from_json) {
  std::string json = kModelJson;
  json.replace(json.find("\"class_fallbacks\""), 0,
      "\"persistence\": {\"tau_s\": {\"CAR\": 0.75, \"HAZARD\": 1.2}},\n"
      "\"output_range_base_link_m\": [-132.88, -132.88, -5.0, 132.88, 132.88, 12.0],\n");
  json.replace(json.find("\"PEDESTRIAN\": {"), 0,
      "\"ANIMAL\": {\"distance_edges_m\": [0, 100], \"points_edges\": [0, 5], \"probability\": [[0.0]]},\n");
  json.replace(json.find("{\"TRAILER\": \"CAR\"}"), std::string("{\"TRAILER\": \"CAR\"}").size(),
      "{\"TRAILER\": \"CAR\", \"ANIMAL\": \"PEDESTRIAN\"}");
  DetectionModel m;
  std::string error;
  ASSERT_TRUE(ParseDetectionModelJson(json, DetectionModelKind::Lut, m, error)) << error;
  EXPECT_DOUBLE_EQ(m.PersistenceTau(CAR), 0.75);
  EXPECT_DOUBLE_EQ(m.PersistenceTau(TRAILER), 0.75);  // through its fallback to CAR
  EXPECT_DOUBLE_EQ(m.PersistenceTau(HAZARD), 1.2);
  EXPECT_DOUBLE_EQ(m.PersistenceTau(BUS), 0.0);
  EXPECT_TRUE(m.InOutputRange(100.0, -100.0, 0.0));
  EXPECT_FALSE(m.InOutputRange(133.0, 0.0, 0.0));
  EXPECT_FALSE(m.InOutputRange(0.0, 0.0, 12.5));
  EXPECT_EQ(m.lut.count(ANIMAL), 1u);
  // A class with a fallback uses the fallback's table even when it has its own.
  EXPECT_DOUBLE_EQ(m.Probability(ANIMAL, 3.0, 10.0), 0.1);
  uint8_t label = 0u;
  EXPECT_TRUE(LabelFromName("hazard", label));
  EXPECT_EQ(label, HAZARD);
}
