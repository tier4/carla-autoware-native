// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <gtest/gtest.h>

#include <carla/ros2/ImuPacing.h>
#include <carla/ros2/Ros2StampNs.h>
#include <carla/ros2/StampClockRuntime.h>
#include <carla/ros2/publishers/PublishTally.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <unistd.h>

using namespace carla::ros2;

namespace {

namespace fs = std::filesystem;

constexpr int64_t kSec = 1'000'000'000;
// First tick of an episode in the runtime tests (within the supported tick).
constexpr int64_t kS0 = 50'000'000;

StampClockConfig WallConfig() {
  StampClockConfig cfg;
  cfg.mode = StampMode::Wall;
  cfg.log_dir = "unused";
  cfg.back_ns = 100'000'000;
  return cfg;
}

fs::path MakeTempDir() {
  static int counter = 0;
  const char *base = std::getenv("TMPDIR");
  fs::path root = (base && *base) ? fs::path(base) : fs::temp_directory_path();
  for (int i = 0; i < 1000; ++i) {
    fs::path p = root / ("ros2_stamp_ns_test_" + std::to_string(::getpid()) + "_" +
                         std::to_string(++counter));
    std::error_code ec;
    if (fs::create_directory(p, ec)) return p;
  }
  return {};
}

std::vector<std::string> ReadLines(const fs::path &p) {
  std::ifstream in(p);
  std::vector<std::string> out;
  std::string line;
  while (std::getline(in, line)) out.push_back(line);
  return out;
}

bool Contains(const std::string &s, const std::string &part) {
  return s.find(part) != std::string::npos;
}

struct TempDir {
  fs::path path = MakeTempDir();
  ~TempDir() {
    std::error_code ec;
    if (!path.empty()) fs::remove_all(path, ec);
  }
};

}  // namespace

// --- pure functions ---------------------------------------------------------

TEST(Ros2StampNs, ImuStampUsesLookupOfLaggedTime) {
  StampClock clock(WallConfig(), 7);
  // Anchor, then a few ticks whose wall clock runs ahead so that the offset
  // slews and every interval has a different slope.
  int64_t s = 1 * kSec, w = 5 * kSec, m = 1 * kSec;
  clock.OnTick(1, 1, s, w, m);
  for (int k = 2; k <= 6; ++k) {
    s += 25'000'000;
    w += 25'000'000 + 2'000'000;
    m += 25'000'000;
    clock.OnTick(1, k, s, w, m);
  }
  const int64_t lags[] = {0, 1'000'000, 5'000'000, 24'999'999, 25'000'000, 60'000'000};
  for (int64_t lag : lags) {
    const int64_t expected = clock.Lookup(s - lag).stamp_ns;
    EXPECT_EQ(ImuSampleStampNs(&clock, s, lag), expected) << "lag=" << lag;
  }
  // First interval: P(s) = s + (w_0 - s_0) exactly.
  StampClock fresh(WallConfig(), 7);
  fresh.OnTick(1, 1, 3 * kSec, 10 * kSec, 1);
  EXPECT_EQ(ImuSampleStampNs(&fresh, 3 * kSec, 5'000'000), 10 * kSec - 5'000'000);
}

TEST(Ros2StampNs, ImuStampKeepsNegativeInWall) {
  StampClock clock(WallConfig(), 7);
  const int64_t s0 = 2'000'000;  // 2 ms after start
  const int64_t w0 = 1'800'000'000 * kSec;  // a wall clock in 2027, ns
  clock.OnTick(1, 1, s0, w0, 1);
  // s_k - lag = -3 ms: the sample lies before simulation time 0 and keeps it.
  const int64_t stamp = ImuSampleStampNs(&clock, s0, 5'000'000);
  EXPECT_EQ(stamp, w0 - 5'000'000);
  // The sim path would have clamped the sample to time 0 (= w0 - s0).
  EXPECT_NE(stamp, w0 - s0);
  EXPECT_TRUE(clock.DrainEvents().empty());  // interval 0 covers it: no history miss
}

TEST(Ros2StampNs, SimPathUnchanged) {
  // The frame stamp as SetTimestamp(double) computed it before this change.
  const RosStamp frame = SimStampFromSeconds(10.015);
  EXPECT_EQ(frame.seconds, 10);
  EXPECT_EQ(frame.nanoseconds, 15'000'000u);
  // The IMU sample 5 ms before it, as the double path computed it: the
  // truncations land on the 9'999'999 ns side (not 10'000'000).
  const RosStamp imu = SimImuStamp(frame, 0.005);
  EXPECT_EQ(imu.seconds, 10);
  EXPECT_EQ(imu.nanoseconds, 9'999'999u);
  // Negative sample times are clamped to 0 in the sim path (unchanged).
  const RosStamp early = SimImuStamp(RosStamp{0, 2'000'000u}, 0.005);
  EXPECT_EQ(early.seconds, 0);
  EXPECT_EQ(early.nanoseconds, 0u);
}

// Verbatim copies of the conversions ROS2.cpp used before the int64 path was
// added (SetTimestamp and ProcessDataFromIMUStamped / PrepareIMUStamped).
namespace {
RosStamp PreviousSetTimestamp(double timestamp) {
  double integral;
  const double fractional = std::modf(timestamp, &integral);
  const double multiplier = 1000000000.0;
  const RosStamp stamp{
      static_cast<int32_t>(integral),
      static_cast<uint32_t>(fractional * multiplier)};
  return stamp;
}
RosStamp PreviousImuStamp(RosStamp stamp, double time_offset_seconds) {
  double t = static_cast<double>(stamp.seconds) + 1e-9 * static_cast<double>(stamp.nanoseconds)
      - time_offset_seconds;
  if (t < 0.0) {
    t = 0.0;
  }
  stamp.seconds = static_cast<int32_t>(t);
  stamp.nanoseconds = static_cast<uint32_t>((t - static_cast<double>(stamp.seconds)) * 1e9);
  return stamp;
}
}  // namespace

TEST(Ros2StampNs, SimPathMatchesPreviousCodeAt30Hz) {
  // 30 Hz frames accumulated as TickTimers does (double += float delta), with
  // the IMU lags of 8 samples per frame.
  double elapsed = 0.0;
  const float delta = 1.0f / 30.0f;
  for (int frame = 0; frame < 30 * 600; ++frame) {
    elapsed += delta;
    const RosStamp a = SimStampFromSeconds(elapsed);
    const RosStamp b = PreviousSetTimestamp(elapsed);
    ASSERT_EQ(a.seconds, b.seconds) << frame;
    ASSERT_EQ(a.nanoseconds, b.nanoseconds) << frame;
    for (int k = 0; k < 8; ++k) {
      const double lag = static_cast<double>(7 - k) * static_cast<double>(delta) / 8;
      const RosStamp x = SimImuStamp(a, lag);
      const RosStamp y = PreviousImuStamp(b, lag);
      ASSERT_EQ(x.seconds, y.seconds) << frame << " " << k;
      ASSERT_EQ(x.nanoseconds, y.nanoseconds) << frame << " " << k;
    }
  }
}

TEST(Ros2StampNs, SimTimeNsRoundsToNearest) {
  EXPECT_EQ(SimTimeNs(10.015), 10'015'000'000);
  EXPECT_EQ(SimTimeNs(0.0), 0);
  EXPECT_EQ(SimTimeNs(1e-10), 0);
  EXPECT_EQ(SimTimeNs(6e-10), 1);
}

TEST(Ros2StampNs, SplitStampNsFloorsAndChecksInt32) {
  RosStamp r{};
  ASSERT_TRUE(SplitStampNs(10 * kSec + 9'999'999, &r));
  EXPECT_EQ(r.seconds, 10);
  EXPECT_EQ(r.nanoseconds, 9'999'999u);
  ASSERT_TRUE(SplitStampNs(-1, &r));
  EXPECT_EQ(r.seconds, -1);
  EXPECT_EQ(r.nanoseconds, 999'999'999u);
  ASSERT_TRUE(SplitStampNs(int64_t(std::numeric_limits<int32_t>::max()) * kSec + 999'999'999, &r));
  EXPECT_EQ(r.seconds, std::numeric_limits<int32_t>::max());
  EXPECT_FALSE(SplitStampNs(int64_t(std::numeric_limits<int32_t>::max()) * kSec + kSec, &r));
  EXPECT_TRUE(SplitStampNs(int64_t(std::numeric_limits<int32_t>::min()) * kSec, &r));
  EXPECT_FALSE(SplitStampNs(int64_t(std::numeric_limits<int32_t>::min()) * kSec - 1, &r));
}

TEST(Ros2StampNs, BackNsFromTable) {
  // Default: IMU lag up to one tick (bounded by 100 ms), LiDAR capture shifted by
  // up to one rotation (velocity distortion, 100 ms), min(d+f) > 0.
  EXPECT_EQ(DefaultStampBackNs(), 100'001'000);  // the supported tick, 100 ms + 1 us
  EXPECT_EQ(StampBackNs(100'000'000, 100'000'000, 9'600), 100'000'000);
  // A negative d+f adds to the capture shift.
  EXPECT_EQ(StampBackNs(10'000'000, 100'000'000, -9'832), 100'009'832);
  // The IMU lag wins when it is the larger one.
  EXPECT_EQ(StampBackNs(150'000'000, 0, 45'724), 150'000'000);
}

// --- runtime ----------------------------------------------------------------

TEST(Ros2StampNs, RuntimeWritesTicksEventsAndFinal) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = (dir.path / "run").string();  // created by Start
  StampClockRuntime rt(cfg, 42);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  EXPECT_EQ(rt.OnTickAt(1, 10, kS0, 100 * kSec, 5 * kSec), 100 * kSec);
  EXPECT_EQ(rt.FrameSimNs(), kS0);
  // The wall clock runs 80 ms ahead: a forward jump (step 50 ms).
  EXPECT_EQ(rt.OnTickAt(1, 11, kS0 + 25'000'000, 100 * kSec + 105'000'000,
                        5 * kSec + 105'000'000),
            100 * kSec + 105'000'000);
  rt.AddPendingDropped(3);
  ASSERT_TRUE(rt.Finish(&error)) << error;

  const auto ticks = ReadLines(fs::path(cfg.log_dir) / "ticks.log");
  ASSERT_EQ(ticks.size(), 2u);
  EXPECT_TRUE(Contains(ticks[0], "run_id=42 seq=1 episode=1 "));
  EXPECT_TRUE(Contains(ticks[1], "seq=2 "));
  EXPECT_TRUE(Contains(ticks[1], "frame=11 "));
  const auto events = ReadLines(fs::path(cfg.log_dir) / "events.log");
  bool jump = false;
  for (const auto &e : events) jump = jump || Contains(e, "event=jump ");
  EXPECT_TRUE(jump);
  const auto fin = ReadLines(fs::path(cfg.log_dir) / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], "run_id=42 "));
  EXPECT_TRUE(Contains(fin[0], " ticks=2 "));
  EXPECT_TRUE(Contains(fin[0], " last_frame=11 "));
  EXPECT_TRUE(Contains(fin[0], " count_jump=1"));
  EXPECT_TRUE(Contains(fin[0], " count_episode_pending_dropped=3"));
  // Finish is once only.
  EXPECT_FALSE(rt.Finish(&error));
}

TEST(Ros2StampNs, RuntimeFrameStampNeverGoesBack) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 1);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  const auto a = rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  // Simulation time goes back by 10 ms (tick_nonadvance).
  const auto b = rt.OnTickAt(1, 2, kS0 - 10'000'000, 100 * kSec + 25'000'000,
                             1 * kSec + 25'000'000);
  // The same simulation time again.
  const auto c = rt.OnTickAt(1, 3, kS0 - 10'000'000, 100 * kSec + 50'000'000,
                             1 * kSec + 50'000'000);
  ASSERT_TRUE(a && b && c);
  EXPECT_EQ(*b, *a + 1);
  EXPECT_EQ(*c, *b + 1);
  // The frame guard is apart from the per-publisher guard: an IMU stream id
  // equal to any value is not affected by the frame stamps.
  const auto imu = rt.ImuStampNs(0xFFFFFFFFu, 0);
  ASSERT_TRUE(imu.has_value());
  EXPECT_EQ(*imu, rt.WithClock([](StampClock &clk) { return clk.Lookup(kS0 - 10'000'000).stamp_ns; }));
  ASSERT_TRUE(rt.Finish(&error)) << error;
  const auto fin = ReadLines(dir.path / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], " count_frame_nonmono=2"));
  // Each correction of the frame guard is also a nonmono event (counted in
  // count_nonmono), named as the frame guard's, at the tick that caused it.
  EXPECT_TRUE(Contains(fin[0], " count_nonmono=2"));
  EXPECT_TRUE(Contains(fin[0], " count_tick_nonadvance=2"));
  std::vector<std::string> nonmono;
  for (const auto &line : ReadLines(dir.path / "events.log"))
    if (Contains(line, "event=nonmono ")) nonmono.push_back(line);
  ASSERT_EQ(nonmono.size(), 2u);
  EXPECT_TRUE(Contains(nonmono[0], " frame=2 "));
  EXPECT_TRUE(Contains(nonmono[0], " guard=frame"));
  EXPECT_FALSE(Contains(nonmono[0], "publisher_id="));
  EXPECT_TRUE(Contains(nonmono[1], " frame=3 "));
  EXPECT_TRUE(Contains(nonmono[1], " guard=frame"));
}

TEST(Ros2StampNs, RuntimeRecoveryTickAfterAStallIsANonMonoEvent) {
  // A stall: simulation time stays, then moves on by less than the stamp the
  // guard already handed out. The recovery tick raises no tick_nonadvance;
  // the guard's correction must still reach events.log (as nonmono).
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 1);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  const auto a = rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  const auto b = rt.OnTickAt(1, 2, kS0, 100 * kSec + 25'000'000, 1 * kSec + 25'000'000);
  // Moves on by 1 ns: P(s) = *a + 1 = *b, which the guard lifts to *b + 1.
  const auto c = rt.OnTickAt(1, 3, kS0 + 1, 100 * kSec + 50'000'000, 1 * kSec + 50'000'000);
  ASSERT_TRUE(a && b && c);
  EXPECT_EQ(*b, *a + 1);
  EXPECT_EQ(*c, *b + 1);
  ASSERT_TRUE(rt.Finish(&error)) << error;
  const auto fin = ReadLines(dir.path / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], " count_tick_nonadvance=1"));
  EXPECT_TRUE(Contains(fin[0], " count_nonmono=2"));
  bool recovery = false;
  for (const auto &line : ReadLines(dir.path / "events.log"))
    if (Contains(line, "event=nonmono ") && Contains(line, " frame=3 ")) {
      recovery = true;
      EXPECT_TRUE(Contains(line, " value_ns=0 ")) << line;
      EXPECT_TRUE(Contains(line, " guard=frame")) << line;
    }
  EXPECT_TRUE(recovery);
}

TEST(Ros2StampNs, RuntimeImuStampIsMonotonicPerPublisherAndDropsBeforeEpisodeLowerBound) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 5);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  const auto frame1 = rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  ASSERT_TRUE(frame1.has_value());
  rt.NotePublished(*frame1);  // /clock sent
  auto a = rt.ImuStampNs(3, 5'000'000);
  ASSERT_TRUE(a.has_value());
  EXPECT_EQ(*a, 100 * kSec - 5'000'000);
  rt.NotePublished(*a);
  // Same publisher, an older sample in the same frame: held at last + 1 ns.
  auto b = rt.ImuStampNs(3, 6'000'000);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(*b, *a + 1);
  rt.NotePublished(*b);
  // Another publisher is independent.
  auto c = rt.ImuStampNs(4, 6'000'000);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(*c, 100 * kSec - 6'000'000);
  rt.NotePublished(*c);
  const int64_t t_old = std::max({*frame1, *a, *b, *c});

  // New episode: s restarts at 0.1 s; back_ns = 100 ms -> s_min = 0.
  ASSERT_TRUE(rt.OnTickAt(2, 2, 100'000'000, 100 * kSec + 50'000'000, 1 * kSec + 50'000'000));
  EXPECT_FALSE(rt.ImuStampNs(3, 150'000'000).has_value());  // -0.05 s < s_min
  auto d = rt.ImuStampNs(5, 100'000'000);                   // exactly s_min
  ASSERT_TRUE(d.has_value());
  // Strictly after the largest stamp sent in the old episode, also after the
  // packet time quantization (1 us).
  EXPECT_GT(*d, t_old);
  EXPECT_GT(*d / 1000 * 1000, t_old);
  ASSERT_TRUE(rt.Finish(&error)) << error;
  const auto fin = ReadLines(dir.path / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], " count_episode_change=1"));
  EXPECT_TRUE(Contains(fin[0], " count_episode_drop=1"));
  EXPECT_TRUE(Contains(fin[0], " count_nonmono=1"));
  bool imu_nonmono = false;
  for (const auto &line : ReadLines(dir.path / "events.log"))
    if (Contains(line, "event=nonmono ")) {
      imu_nonmono = true;
      EXPECT_TRUE(Contains(line, " guard=publisher publisher_id=3")) << line;
    }
  EXPECT_TRUE(imu_nonmono);
}

TEST(Ros2StampNs, RuntimeOnlySentStampsMoveTheNextEpisode) {
  // Stamps resolved but never sent (e.g. dropped by the pacer) do not push
  // the next episode further into the future.
  StampClockRuntime rt(WallConfig(), 5);
  ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec));
  const auto sent = rt.ImuStampNs(3, 50'000'000);
  ASSERT_TRUE(sent.has_value());
  rt.NotePublished(*sent);                        // 100 s - 50 ms, sent
  ASSERT_TRUE(rt.ImuStampNs(4, 0).has_value());  // 100 s, resolved, not sent
  // Episode 2 starts with the wall clock 1 s behind the old stamps: its
  // offset comes from T_old = the sent stamp only.
  const auto first = rt.OnTickAt(2, 2, 100'000'000, 99 * kSec, 2 * kSec);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, *sent + 1000 + 100'000'000);  // T_old + q + back
}

TEST(Ros2StampNs, RuntimeFrameStampCountsWhenAnyFrameOutputWasSent) {
  // /clock failed but another frame-synchronous output (e.g. GNSS) went
  // out: the frame stamp counts for the next episode's start, once.
  StampClockRuntime rt(WallConfig(), 5);
  const auto frame = rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  ASSERT_TRUE(frame.has_value());
  rt.NoteFrameSent();  // GNSS sent
  rt.NoteFrameSent();  // its transform sent: same frame, recorded once
  const auto first = rt.OnTickAt(2, 2, 100'000'000, 99 * kSec, 2 * kSec);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, *frame + 1000 + 100'000'000);  // T_old + q + back
}

TEST(Ros2StampNs, RuntimeFrameStampDoesNotCountWhenNothingWasSent) {
  StampClockRuntime rt(WallConfig(), 5);
  ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec).has_value());
  // No output of the frame went out: the new episode follows the wall clock.
  const auto first = rt.OnTickAt(2, 2, 100'000'000, 99 * kSec, 2 * kSec);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, 99 * kSec);
}

TEST(Ros2StampNs, RuntimeFrameGuardStartsAfreshInEachEpisode) {
  // The frame guard starts afresh at an episode change (episode numbers
  // 65536 apart included) and still works inside the new episode.
  StampClockRuntime rt(WallConfig(), 5);
  ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec).has_value());
  const auto first = rt.OnTickAt(65537, 2, 100'000'000, 99 * kSec, 2 * kSec);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, 99 * kSec);  // P(s_0): nothing was sent in episode 1
  const auto again = rt.OnTickAt(65537, 3, 100'000'000, 99 * kSec + 25'000'000,
                                 2 * kSec + 25'000'000);  // does not advance
  ASSERT_TRUE(again.has_value());
  EXPECT_EQ(*again, *first + 1);
}

TEST(Ros2StampNs, GroupPublishCountsWhenAnyTopicWasSent) {
  // A publisher of several topics (vehicle status, localization): one topic
  // sent and the others failed -> Publish() is false but the stamp went out.
  PublishTally partial;
  partial.Add(false, true);
  partial.Add(true, true);
  partial.Add(false, true);
  EXPECT_FALSE(partial.all);
  EXPECT_TRUE(partial.any_stamped);
  PublishTally none;
  none.Add(false, true);
  none.Add(false, true);
  EXPECT_FALSE(none.any_stamped);
  PublishTally every;
  every.Add(true, true);
  every.Add(true, false);
  EXPECT_TRUE(every.all);
  EXPECT_TRUE(every.any_stamped);
  // Only a topic without a stamp went out (e.g. a bare Pose): the stamp
  // did not reach anyone.
  PublishTally unstamped;
  unstamped.Add(true, false);
  unstamped.Add(false, true);
  EXPECT_FALSE(unstamped.all);
  EXPECT_FALSE(unstamped.any_stamped);
  // What ROS2 does with it: the frame stamp counts once any topic was sent.
  StampClockRuntime rt(WallConfig(), 5);
  const auto frame = rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  ASSERT_TRUE(frame.has_value());
  if (unstamped.any_stamped) rt.NoteFrameSent();  // not counted
  if (partial.any_stamped) rt.NoteFrameSent();
  const auto next = rt.OnTickAt(2, 2, 100'000'000, 99 * kSec, 2 * kSec);
  ASSERT_TRUE(next.has_value());
  EXPECT_EQ(*next, *frame + 1000 + 100'000'000);
}

TEST(Ros2StampNs, BoundedExternalSamplesSurviveRenderStall) {
  StampClockConfig cfg = WallConfig();
  cfg.back_ns = 2 * kSec;
  cfg.history_ns = 2 * kSec;
  StampClockRuntime rt(cfg, 5);
  const auto first = rt.OnTickAt(1, 1, kS0, 100 * kSec, kSec, true);
  ASSERT_TRUE(first);
  rt.NoteFrameSent();
  const auto resumed = rt.OnTickAt(1, 2, kS0 + 9 * kSec, 109 * kSec, 10 * kSec, true);
  ASSERT_TRUE(resumed);
  EXPECT_EQ(*resumed - *first, 9 * kSec);
  const auto sample = rt.ImuStampNs(1, 250000);
  ASSERT_TRUE(sample);
  EXPECT_EQ(*resumed - *sample, 250000);
  rt.NoteFrameSent();
  const auto reload = rt.OnTickAt(2, 3, 0, 112 * kSec, 13 * kSec, true);
  ASSERT_TRUE(reload);
  EXPECT_GT(*reload, *resumed);
  EXPECT_FALSE(rt.HasFatal());
}

TEST(Ros2StampNs, RuntimeTickLongerThanSupportedIsFatal) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 5);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  int handled = 0;
  std::string reason;
  rt.SetFatalHandler([&](const std::string &r) { ++handled; reason = r; });
  ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec));
  EXPECT_TRUE(rt.OnTickAt(1, 2, kS0 + kStampMaxTickNs, 100 * kSec + kStampMaxTickNs,
                          1 * kSec + kStampMaxTickNs));  // exactly the limit
  EXPECT_FALSE(rt.OnTickAt(1, 3, kS0 + 2 * kStampMaxTickNs + 1,
                           100 * kSec + 2 * kStampMaxTickNs + 1, 1 * kSec + 2 * kStampMaxTickNs + 1));
  EXPECT_EQ(handled, 1);
  EXPECT_TRUE(Contains(reason, "tick")) << reason;
  // Nothing more is output, and no final.
  EXPECT_FALSE(rt.ImuStampNs(1, 0).has_value());
  EXPECT_FALSE(rt.OnTickAt(1, 4, 2 * kSec, 101 * kSec, 2 * kSec));
  EXPECT_FALSE(rt.Finish(&error));
  EXPECT_TRUE(Contains(error, "run failed")) << error;
  EXPECT_FALSE(fs::exists(dir.path / "final"));
  EXPECT_EQ(handled, 1);
}

TEST(Ros2StampNs, RuntimeFirstTickOfAnEpisodeCountsFromZero) {
  StampClockRuntime rt(WallConfig(), 5);
  ASSERT_TRUE(rt.OnTickAt(1, 1, kStampMaxTickNs, 100 * kSec, 1 * kSec));  // the limit
  ASSERT_TRUE(rt.OnTickAt(2, 2, 50'000'000, 101 * kSec, 2 * kSec));        // new episode
  EXPECT_FALSE(rt.HasFatal());
  // A new episode whose first tick is longer than supported.
  EXPECT_FALSE(rt.OnTickAt(3, 3, kStampMaxTickNs + 1, 102 * kSec, 3 * kSec).has_value());
  EXPECT_TRUE(rt.HasFatal());
}

TEST(Ros2StampNs, RuntimeFirstTickOfTheRunCountsFromZero) {
  StampClockRuntime rt(WallConfig(), 5);
  EXPECT_FALSE(rt.OnTickAt(1, 1, 5 * kSec, 100 * kSec, 1 * kSec).has_value());
  EXPECT_TRUE(rt.HasFatal());
}

// The engine path: a float delta added to a double, rounded to ns
// (TickTimers + SimTimeNs).
namespace {
bool RunFloatTicks(float delta, int ticks) {
  StampClockRuntime rt(WallConfig(), 5);
  double elapsed = 0.0;
  int64_t wall = 100 * kSec;
  for (int k = 1; k <= ticks; ++k) {
    elapsed += delta;
    const int64_t s = SimTimeNs(elapsed);
    wall += static_cast<int64_t>(static_cast<double>(delta) * 1e9);
    if (!rt.OnTickAt(1, k, s, wall, wall - 99 * kSec).has_value()) return false;
  }
  return !rt.HasFatal();
}
}  // namespace

TEST(Ros2StampNs, RuntimeAcceptsTenHertzFloatTicks) {
  // 0.1f accumulates to 100'000'002 ns per tick and more: still within the
  // supported tick (100 ms + 1 us).
  EXPECT_TRUE(RunFloatTicks(0.1f, 1000));
  EXPECT_TRUE(RunFloatTicks(1.0f / 30.0f, 1000));
}

TEST(Ros2StampNs, RuntimeRejectsTicksLongerThanTenHertz) {
  EXPECT_FALSE(RunFloatTicks(0.1001f, 2));
}

TEST(Ros2StampNs, RuntimeStampOutsideRosTimeIsFatal) {
  StampClockRuntime rt(WallConfig(), 5);
  int handled = 0;
  rt.SetFatalHandler([&](const std::string &) { ++handled; });
  // A wall clock past the int32 seconds of ROS time.
  const int64_t w = (int64_t(std::numeric_limits<int32_t>::max()) + 10) * kSec;
  EXPECT_FALSE(rt.OnTickAt(1, 1, kS0, w, 1 * kSec).has_value());
  EXPECT_EQ(handled, 1);
  std::string error;
  EXPECT_FALSE(rt.Finish(&error));
}

TEST(Ros2StampNs, RuntimeStartFailsOnExistingRecords) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  { std::ofstream(dir.path / "ticks.log") << "old run\n"; }
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 1);
  std::string error;
  EXPECT_FALSE(rt.Start(&error));
  EXPECT_TRUE(Contains(error, "ticks.log")) << error;
}

TEST(Ros2StampNs, RuntimeFatalIsKeptAndHandledOnce) {
  StampClockRuntime rt(WallConfig(), 1);
  std::vector<std::string> handled;
  rt.SetFatalHandler([&](const std::string &r) { handled.push_back(r); });
  std::string reason;
  EXPECT_FALSE(rt.TakeFatal(&reason));
  rt.RaiseFatal("first");
  rt.RaiseFatal("second");
  ASSERT_EQ(handled.size(), 1u);
  EXPECT_EQ(handled[0], "first");
  ASSERT_TRUE(rt.TakeFatal(&reason));
  EXPECT_EQ(reason, "first");
  EXPECT_FALSE(rt.TakeFatal(&reason));
}

TEST(Ros2StampNs, RuntimeReportsLogFailureOnceAndWritesNoFinal) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 9);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  rt.WriteCapture(CaptureRecord{1, "bad name", 1, 1, 0, 0, 0, 0, 0, 1, 1});  // invalid name
  std::string reason;
  ASSERT_TRUE(rt.TakeLogError(&reason));
  EXPECT_TRUE(Contains(reason, "lidar name")) << reason;
  EXPECT_FALSE(rt.TakeLogError(&reason));
  EXPECT_FALSE(rt.Finish(&error));
  EXPECT_FALSE(fs::exists(dir.path / "final"));
}

TEST(Ros2StampNs, RuntimeWithClockDrainsEventsAndCountsCaptures) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 11);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec);
  // A lookup past the latest interval raises an event inside WithClock.
  const int64_t o = rt.WithClock([](StampClock &c) { return c.Lookup(2 * kSec).stamp_ns; });
  EXPECT_EQ(o, 2 * kSec + 100 * kSec - kS0);
  rt.WriteCapture(CaptureRecord{1, "top", 1, 1, 0, 0, 0, 0, 0, 1, 10});
  rt.WriteCapture(CaptureRecord{1, "top", 2, 1, 0, 0, 0, 0, 0, 11, 10});
  ASSERT_TRUE(rt.Finish(&error)) << error;
  const auto events = ReadLines(dir.path / "events.log");
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(Contains(events[0], "event=extrapolated "));
  const auto fin = ReadLines(dir.path / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], " last_event_seq=1 "));
  EXPECT_TRUE(Contains(fin[0], " captures_top=2"));
}

TEST(Ros2StampNs, NewRunIdIsNonZeroAndVaries) {
  const uint64_t a = NewStampRunId();
  const uint64_t b = NewStampRunId();
  EXPECT_NE(a, 0u);
  EXPECT_NE(b, 0u);
  EXPECT_NE(a, b);
}

TEST(Ros2StampNs, PacerStopReturnsTheDroppedCount) {
  ImuPacer pacer;
  pacer.Start();
  std::vector<ImuPacer::Task> tasks(3, []() {});
  pacer.SubmitBatch(std::move(tasks), {10.0, 10.0, 10.0});  // far in the future
  EXPECT_EQ(pacer.Stop(), 3u);
  EXPECT_EQ(pacer.Stop(), 0u);
  ImuPacer never_started;
  EXPECT_EQ(never_started.Stop(), 0u);
}

// --- per-run capture ids, failed captures, the finish hook (LiDAR UDP) ------

TEST(Ros2StampNs, RuntimeCaptureIdsArePerRunAndPerLidar) {
  StampClockRuntime run1(WallConfig(), 1);
  EXPECT_EQ(run1.NextCaptureId("a"), 1u);
  EXPECT_EQ(run1.NextCaptureId("a"), 2u);
  EXPECT_EQ(run1.NextCaptureId("b"), 1u);
  EXPECT_EQ(run1.NextCaptureId("a"), 3u);
  // Another run starts again at 1: the numbering belongs to the run.
  StampClockRuntime run2(WallConfig(), 2);
  EXPECT_EQ(run2.NextCaptureId("a"), 1u);
}

TEST(Ros2StampNs, RuntimeUdpSequencesArePerRunAndPerLidar) {
  StampClockRuntime run1(WallConfig(), 1);
  // Each capture takes the next `packets` numbers of its lidar, from 1; they wrap around 2^32.
  EXPECT_EQ(run1.TakeUdpSequence("a", 1800), 1u);
  EXPECT_EQ(run1.TakeUdpSequence("a", 1800), 1801u);
  EXPECT_EQ(run1.TakeUdpSequence("b", 900), 1u);
  EXPECT_EQ(run1.TakeUdpSequence("a", 4294967295u - 3600), 3601u);
  EXPECT_EQ(run1.TakeUdpSequence("a", 10), 0u);  // 3601 + (2^32 - 1 - 3600) = 2^32 -> 0
  EXPECT_EQ(run1.TakeUdpSequence("a", 1), 10u);
  // Another run starts again at 1: the numbering belongs to the run.
  StampClockRuntime run2(WallConfig(), 2);
  EXPECT_EQ(run2.TakeUdpSequence("a", 5), 1u);
}

TEST(Ros2StampNs, RuntimeCountsFailedCapturesInFinal) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  StampClockRuntime rt(cfg, 1);
  std::string error;
  ASSERT_TRUE(rt.Start(&error)) << error;
  ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec));
  rt.CountCaptureFailed();
  rt.CountCaptureFailed();
  ASSERT_TRUE(rt.Finish(&error)) << error;
  const auto fin = ReadLines(dir.path / "final");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(Contains(fin[0], " count_capture_failed=2"));
}

TEST(Ros2StampNs, RuntimeFinishHookRunsOnceBeforeFinal) {
  TempDir dir;
  ASSERT_FALSE(dir.path.empty());
  StampClockConfig cfg = WallConfig();
  cfg.log_dir = dir.path.string();
  int calls = 0;
  {
    StampClockRuntime rt(cfg, 1);
    std::string error;
    ASSERT_TRUE(rt.Start(&error)) << error;
    ASSERT_TRUE(rt.OnTickAt(1, 1, kS0, 100 * kSec, 1 * kSec));
    // The hook may still record (a capture in flight): it runs outside the lock, before final.
    rt.SetFinishHook([&] {
      ++calls;
      CaptureRecord c;
      c.episode = 1;
      c.lidar = "late";
      c.capture_id = 1;
      c.udp_seq_count = 1;
      rt.WriteCapture(c);
    });
    ASSERT_TRUE(rt.Finish(&error)) << error;
    EXPECT_EQ(calls, 1);
    const auto fin = ReadLines(dir.path / "final");
    ASSERT_EQ(fin.size(), 1u);
    EXPECT_TRUE(Contains(fin[0], " captures_late=1"));
  }
  EXPECT_EQ(calls, 1);  // not again on destruction
  // Without Finish, the hook runs on destruction (the output must stop using it).
  int detached = 0;
  {
    StampClockRuntime rt(WallConfig(), 3);
    rt.SetFinishHook([&] { ++detached; });
  }
  EXPECT_EQ(detached, 1);
  // A cleared hook does not run.
  int cleared = 0;
  {
    StampClockRuntime rt(WallConfig(), 4);
    rt.SetFinishHook([&] { ++cleared; });
    rt.SetFinishHook(nullptr);
  }
  EXPECT_EQ(cleared, 0);
}

namespace {

// Ticks of 25 ms (40 Hz) with the wall clock in step with simulation time.
void TickAt40Hz(StampClockRuntime &rt, uint32_t episode, uint64_t frame) {
  const int64_t s = static_cast<int64_t>(frame) * 25'000'000;
  ASSERT_TRUE(rt.OnTickAt(episode, frame, s, 100 * kSec + s, 1 * kSec + s).has_value());
}

bool SameInterval(const StampInterval &a, const StampInterval &b) {
  return a.run_id == b.run_id && a.episode == b.episode && a.k == b.k && a.frame == b.frame &&
         a.s_lo == b.s_lo && a.s_hi == b.s_hi && a.o_lo == b.o_lo && a.o_hi == b.o_hi &&
         a.lo_unbounded == b.lo_unbounded;
}

// A map consumer that keeps what it is handed and counts its calls.
struct Collector {
  std::vector<StampInterval> got;
  int calls = 0;
  bool stop = false;
  bool reject = false;
  StampClockRuntime::MapConsumer Consumer() {
    return [this](const std::vector<StampInterval> &ivs, std::string *reason) {
      if (stop) return StampClockRuntime::MapDelivery::Gone;
      ++calls;
      if (reject) {
        *reason = "rejected by the test";
        return StampClockRuntime::MapDelivery::Rejected;
      }
      got.insert(got.end(), ivs.begin(), ivs.end());
      return StampClockRuntime::MapDelivery::Taken;
    };
  }
};

}  // namespace

TEST(Ros2StampNs, RuntimeMapIntervalsReachEveryConsumer) {
  // Two pull cursors (e.g. two sinks) each get every interval once,
  // whenever they ask: taking them for one does not take them from the other.
  StampClockRuntime rt(WallConfig(), 7);
  StampClockRuntime::MapCursor a, b;
  std::vector<StampInterval> got_a, part;
  for (uint64_t frame = 1; frame <= 4; ++frame) {
    TickAt40Hz(rt, 1, frame);
    ASSERT_TRUE(rt.TakeMapIntervals(&a, &part));
    ASSERT_EQ(part.size(), 1u) << "frame " << frame;
    got_a.insert(got_a.end(), part.begin(), part.end());
    ASSERT_TRUE(rt.TakeMapIntervals(&a, &part));
    EXPECT_TRUE(part.empty());  // nothing new: nothing again
  }
  std::vector<StampInterval> got_b;
  ASSERT_TRUE(rt.TakeMapIntervals(&b, &got_b));
  ASSERT_EQ(got_b.size(), 4u);
  for (size_t i = 0; i < got_b.size(); ++i) {
    EXPECT_TRUE(SameInterval(got_a[i], got_b[i])) << i;
    EXPECT_EQ(got_b[i].k, i);
    EXPECT_EQ(got_b[i].episode, 1u);
    EXPECT_EQ(got_b[i].run_id, 7u);
  }
  EXPECT_TRUE(got_b[0].lo_unbounded);
  EXPECT_FALSE(got_b[1].lo_unbounded);
  EXPECT_EQ(got_b[1].s_lo, got_b[0].s_hi);
  EXPECT_FALSE(rt.HasFatal());
}

TEST(Ros2StampNs, RuntimeMapIntervalsLateConsumerGetsTheKeptHistory) {
  // A consumer that starts late (a sensor spawned after 3 s) gets the
  // intervals the StampClock still keeps for lookups (the last history_ns
  // of simulation time), in order, and from then on only the new ones.
  StampClockRuntime rt(WallConfig(), 7);
  Collector early;
  ASSERT_TRUE(rt.AddMapConsumer(early.Consumer(), nullptr));
  for (uint64_t frame = 1; frame <= 120; ++frame) TickAt40Hz(rt, 1, frame);
  Collector late;
  std::string error;
  ASSERT_TRUE(rt.AddMapConsumer(late.Consumer(), &error)) << error;
  const auto kept = late.got;
  ASSERT_FALSE(kept.empty());
  EXPECT_LT(kept.size(), 120u);
  EXPECT_EQ(kept.back().k, 119u);
  for (size_t i = 1; i < kept.size(); ++i) EXPECT_EQ(kept[i].k, kept[i - 1].k + 1);
  // The kept span covers history_ns (2 s) back from the newest tick, exactly
  // as the StampClock keeps it (the same intervals, not a copy).
  EXPECT_LE(kept.front().s_lo, kept.back().s_hi - WallConfig().history_ns);
  EXPECT_GE(kept.size() > 1 ? kept[1].s_lo : kept.front().s_lo,
            kept.back().s_hi - WallConfig().history_ns);
  TickAt40Hz(rt, 1, 121);
  ASSERT_EQ(late.got.size(), kept.size() + 1);
  EXPECT_EQ(late.got.back().k, 120u);
  ASSERT_EQ(early.got.size(), 121u);
  EXPECT_TRUE(SameInterval(late.got.back(), early.got.back()));
}

TEST(Ros2StampNs, RuntimeMapConsumerGetsEveryTickWhateverItsOwnRate) {
  // A sensor with sensor_tick = 3 s runs once per 120 world ticks of 25 ms,
  // longer than the 2 s history. Its sink is handed every interval anyway,
  // one call per world tick, from OnTick: nothing depends on the sensor.
  StampClockRuntime rt(WallConfig(), 7);
  Collector sink;
  ASSERT_TRUE(rt.AddMapConsumer(sink.Consumer(), nullptr));
  for (uint64_t frame = 1; frame <= 400; ++frame) {
    TickAt40Hz(rt, 1, frame);
    ASSERT_EQ(sink.calls, static_cast<int>(frame));
  }
  ASSERT_EQ(sink.got.size(), 400u);
  for (size_t i = 0; i < sink.got.size(); ++i) EXPECT_EQ(sink.got[i].k, i);
  EXPECT_FALSE(rt.HasFatal());
}

TEST(Ros2StampNs, RuntimeMapCursorLeftBehindTheHistoryIsFatal) {
  // A cursor polled only every 3 s (longer than the 2 s history) would
  // skip intervals: that is a fatal error, never a silent jump to later k.
  StampClockRuntime rt(WallConfig(), 7);
  std::string fatal;
  rt.SetFatalHandler([&](const std::string &reason) { fatal = reason; });
  StampClockRuntime::MapCursor cursor;
  std::vector<StampInterval> got;
  TickAt40Hz(rt, 1, 1);
  ASSERT_TRUE(rt.TakeMapIntervals(&cursor, &got));
  ASSERT_EQ(got.size(), 1u);
  for (uint64_t frame = 2; frame <= 121; ++frame) TickAt40Hz(rt, 1, frame);
  EXPECT_FALSE(rt.TakeMapIntervals(&cursor, &got));
  EXPECT_TRUE(got.empty());
  EXPECT_TRUE(rt.HasFatal());
  EXPECT_TRUE(Contains(fatal, "missed intervals")) << fatal;
  EXPECT_TRUE(Contains(fatal, "k 1,")) << fatal;
  EXPECT_EQ(cursor.k, 0u);  // the cursor stays
}

TEST(Ros2StampNs, RuntimeMapIntervalsStartOverAtAnEpisodeChange) {
  // After an episode change only the new episode's intervals are handed
  // out, from its unbounded interval 0 on (a sink drops the older episode).
  StampClockRuntime rt(WallConfig(), 7);
  Collector c;
  ASSERT_TRUE(rt.AddMapConsumer(c.Consumer(), nullptr));
  TickAt40Hz(rt, 1, 1);
  TickAt40Hz(rt, 1, 2);
  ASSERT_EQ(c.got.size(), 2u);
  ASSERT_TRUE(rt.OnTickAt(2, 3, 50'000'000, 101 * kSec, 2 * kSec).has_value());
  TickAt40Hz(rt, 2, 4);
  ASSERT_EQ(c.got.size(), 4u);
  EXPECT_EQ(c.got[2].episode, 2u);
  EXPECT_EQ(c.got[2].k, 0u);
  EXPECT_TRUE(c.got[2].lo_unbounded);
  EXPECT_EQ(c.got[3].episode, 2u);
  EXPECT_EQ(c.got[3].k, 1u);
  // A pull cursor that took episode 1 and then missed episode 2's interval 0
  // is behind: fatal. One that never asked gets episode 2 only.
  StampClockRuntime::MapCursor fresh;
  std::vector<StampInterval> all;
  ASSERT_TRUE(rt.TakeMapIntervals(&fresh, &all));
  ASSERT_EQ(all.size(), 2u);
  EXPECT_TRUE(SameInterval(all[0], c.got[2]));
  EXPECT_FALSE(rt.HasFatal());
}

TEST(Ros2StampNs, RuntimeMapIntervalsSkipATickThatDoesNotAdvance) {
  // A tick that does not advance makes no interval: the consumer is not called.
  StampClockRuntime rt(WallConfig(), 7);
  Collector c;
  ASSERT_TRUE(rt.AddMapConsumer(c.Consumer(), nullptr));
  TickAt40Hz(rt, 1, 2);
  ASSERT_EQ(c.calls, 1);
  ASSERT_TRUE(rt.OnTickAt(1, 3, 50'000'000, 100 * kSec + 75'000'000, 1 * kSec + 75'000'000));
  EXPECT_EQ(c.calls, 1);
}

TEST(Ros2StampNs, RuntimeMapConsumerGoneOrRejected) {
  // A consumer that stopped (its sink was destroyed) is dropped; one that
  // rejects the intervals fails the run, and the tick outputs nothing.
  StampClockRuntime rt(WallConfig(), 7);
  int handled = 0;
  rt.SetFatalHandler([&](const std::string &) { ++handled; });
  Collector gone, bad;
  ASSERT_TRUE(rt.AddMapConsumer(gone.Consumer(), nullptr));
  TickAt40Hz(rt, 1, 1);
  EXPECT_EQ(rt.MapConsumerCount(), 1u);
  gone.stop = true;
  TickAt40Hz(rt, 1, 2);
  EXPECT_EQ(rt.MapConsumerCount(), 0u);
  ASSERT_TRUE(rt.AddMapConsumer(bad.Consumer(), nullptr));
  bad.reject = true;
  EXPECT_FALSE(rt.OnTickAt(1, 3, 75'000'000, 100 * kSec + 75'000'000, 1 * kSec + 75'000'000)
                   .has_value());
  EXPECT_TRUE(rt.HasFatal());
  EXPECT_EQ(handled, 1);
  EXPECT_EQ(rt.MapConsumerCount(), 0u);
  // Rejected at registration: not kept.
  StampClockRuntime rt2(WallConfig(), 8);
  TickAt40Hz(rt2, 1, 1);
  Collector refuses;
  refuses.reject = true;
  std::string error;
  EXPECT_FALSE(rt2.AddMapConsumer(refuses.Consumer(), &error));
  EXPECT_EQ(error, "rejected by the test");
  EXPECT_EQ(rt2.MapConsumerCount(), 0u);
  EXPECT_TRUE(rt2.HasFatal());
}
