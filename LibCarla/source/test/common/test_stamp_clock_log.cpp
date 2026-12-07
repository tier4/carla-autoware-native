// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <gtest/gtest.h>

#include <carla/ros2/StampClockLog.h>

#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace carla::ros2;

namespace {

using KV = std::map<std::string, std::string>;

std::string MakeTempDir() {
  const char *base = std::getenv("TMPDIR");
  std::string tmpl = std::string(base ? base : "/tmp") + "/stamp_clock_log_XXXXXX";
  std::vector<char> buf(tmpl.begin(), tmpl.end());
  buf.push_back('\0');
  char *r = mkdtemp(buf.data());
  EXPECT_NE(r, nullptr);
  return r ? std::string(r) : std::string();
}

void RemoveDir(const std::string &dir) {
  for (const char *n : {"events.log", "ticks.log", "captures.log", "final"})
    std::remove((dir + "/" + n).c_str());
  rmdir(dir.c_str());
}

std::vector<KV> ReadLines(const std::string &path) {
  std::vector<KV> out;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    KV kv;
    std::istringstream ss(line);
    std::string tok;
    while (ss >> tok) {
      const auto eq = tok.find('=');
      EXPECT_NE(eq, std::string::npos) << line;
      if (eq == std::string::npos) continue;
      kv[tok.substr(0, eq)] = tok.substr(eq + 1);
    }
    out.push_back(kv);
  }
  return out;
}

struct Fixture : ::testing::Test {
  std::string dir;
  void SetUp() override { dir = MakeTempDir(); }
  void TearDown() override { RemoveDir(dir); }
};

StampInterval MakeInterval() {
  return StampInterval{77, 2, 5, 1000, 100, 200, 10, 20, false};
}

} // namespace

TEST_F(Fixture, WritesKeyValueLines) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 77)) << log.error();
  log.WriteEvent({StampEventType::TickNonAdvance, 1, 111, 2, 1000, 200, -5});
  log.WriteTick(9, 2, 111, 222, 200, 1000, MakeInterval());
  log.WriteCapture({2, "lidar front", 4, 1000, 1, 2, 3, 4, 5});
  FinalRecord f{};
  f.run_id = 77;
  f.last_event_seq = 1;
  f.counts = {{"tick_non_advance", 1}};
  f.ticks = 1;
  f.last_tick_seq = 9;
  f.last_frame = 1000;
  f.last_s_ns = 200;
  f.last_tick_mono_ns = 111;
  f.captures_per_lidar = {{"lidar_front", 1}};
  log.WriteFinal(f);
  ASSERT_TRUE(log.ok()) << log.error();

  auto ev = ReadLines(dir + "/events.log");
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0]["event"], "tick_non_advance");
  EXPECT_EQ(ev[0]["run_id"], "77");
  EXPECT_EQ(ev[0]["episode"], "2");
  EXPECT_EQ(ev[0]["seq"], "1");
  EXPECT_EQ(ev[0]["mono_ns"], "111");
  EXPECT_EQ(ev[0]["frame"], "1000");
  EXPECT_EQ(ev[0]["s_ns"], "200");
  EXPECT_EQ(ev[0]["value_ns"], "-5");

  auto tk = ReadLines(dir + "/ticks.log");
  ASSERT_EQ(tk.size(), 1u);
  EXPECT_EQ(tk[0]["run_id"], "77");
  EXPECT_EQ(tk[0]["seq"], "9");
  EXPECT_EQ(tk[0]["episode"], "2");
  EXPECT_EQ(tk[0]["mono_ns"], "111");
  EXPECT_EQ(tk[0]["real_ns"], "222");
  EXPECT_EQ(tk[0]["s_ns"], "200");
  EXPECT_EQ(tk[0]["frame"], "1000");
  EXPECT_EQ(tk[0]["k"], "5");
  EXPECT_EQ(tk[0]["o_lo"], "10");
  EXPECT_EQ(tk[0]["o_hi"], "20");
  EXPECT_EQ(tk[0]["s_lo"], "100");
  EXPECT_EQ(tk[0]["s_hi"], "200");
  EXPECT_EQ(tk[0]["unbounded"], "0");

  auto cp = ReadLines(dir + "/captures.log");
  ASSERT_EQ(cp.size(), 1u);
  EXPECT_EQ(cp[0]["run_id"], "77");
  EXPECT_EQ(cp[0]["episode"], "2");
  EXPECT_EQ(cp[0]["lidar"], "lidar_front");  // space replaced
  EXPECT_EQ(cp[0]["capture_id"], "4");
  EXPECT_EQ(cp[0]["frame"], "1000");
  EXPECT_EQ(cp[0]["t_base_ns"], "1");
  EXPECT_EQ(cp[0]["r_lo_ns"], "2");
  EXPECT_EQ(cp[0]["r_hi_ns"], "3");
  EXPECT_EQ(cp[0]["o_c_ns"], "4");
  EXPECT_EQ(cp[0]["k"], "5");

  auto fn = ReadLines(dir + "/final");
  ASSERT_EQ(fn.size(), 1u);
  EXPECT_EQ(fn[0]["run_id"], "77");
  EXPECT_EQ(fn[0]["last_event_seq"], "1");
  EXPECT_EQ(fn[0]["ticks"], "1");
  EXPECT_EQ(fn[0]["last_tick_seq"], "9");
  EXPECT_EQ(fn[0]["last_frame"], "1000");
  EXPECT_EQ(fn[0]["last_s_ns"], "200");
  EXPECT_EQ(fn[0]["last_tick_mono_ns"], "111");
  EXPECT_EQ(fn[0]["count_tick_non_advance"], "1");
  EXPECT_EQ(fn[0]["captures_lidar_front"], "1");
}

TEST_F(Fixture, AllEventTypeNames) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  const StampEventType types[] = {
      StampEventType::Jump, StampEventType::Drift, StampEventType::WallJump,
      StampEventType::NonMono, StampEventType::TickNonAdvance,
      StampEventType::HistoryMiss, StampEventType::Extrapolated,
      StampEventType::EpisodeChange, StampEventType::EpisodeDrop};
  const char *names[] = {"jump", "drift", "wall_jump", "non_mono", "tick_non_advance",
                         "history_miss", "extrapolated", "episode_change", "episode_drop"};
  uint64_t seq = 0;
  for (auto t : types) log.WriteEvent({t, ++seq, 0, 0, 0, 0, 0});
  auto ev = ReadLines(dir + "/events.log");
  ASSERT_EQ(ev.size(), 9u);
  for (size_t i = 0; i < 9; ++i) EXPECT_EQ(ev[i]["event"], names[i]);
  EXPECT_STREQ(StampEventTypeName(StampEventType::WallJump), "wall_jump");
}

TEST_F(Fixture, EventsAreFlushedImmediately) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 5));
  log.WriteEvent({StampEventType::Jump, 1, 10, 0, 1, 2, 3});
  EXPECT_EQ(ReadLines(dir + "/events.log").size(), 1u);
  log.WriteEvent({StampEventType::Drift, 2, 11, 0, 1, 2, 3});
  EXPECT_EQ(ReadLines(dir + "/events.log").size(), 2u);
}

TEST_F(Fixture, FinalCountsMatchWrites) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 5));
  FinalRecord f{};
  f.run_id = 5;
  f.last_event_seq = 3;
  f.counts = {{"jump", 2}, {"drift", 1}};
  f.ticks = 40;
  f.captures_per_lidar = {{"a", 7}, {"b", 9}};
  log.WriteFinal(f);
  ASSERT_TRUE(log.ok());
  auto fn = ReadLines(dir + "/final");
  ASSERT_EQ(fn.size(), 1u);
  EXPECT_EQ(fn[0]["count_jump"], "2");
  EXPECT_EQ(fn[0]["count_drift"], "1");
  EXPECT_EQ(fn[0]["ticks"], "40");
  EXPECT_EQ(fn[0]["captures_a"], "7");
  EXPECT_EQ(fn[0]["captures_b"], "9");
}

TEST_F(Fixture, OpenRefusesExistingFiles) {
  for (const char *n : {"events.log", "ticks.log", "captures.log", "final"}) {
    const std::string path = dir + "/" + n;
    { std::ofstream(path) << "run_id=1\n"; }
    StampClockLog log;
    EXPECT_FALSE(log.Open(dir, 2)) << n;
    EXPECT_FALSE(log.ok());
    EXPECT_FALSE(log.error().empty());
    // The previous file is left untouched.
    EXPECT_EQ(ReadLines(path).size(), 1u);
    // A refused Open leaves nothing behind that would block a retry.
    for (const char *m : {"events.log", "ticks.log", "captures.log", "final"})
      EXPECT_EQ(std::string(m) == n, std::ifstream(dir + "/" + m).good()) << m;
    std::remove(path.c_str());
    StampClockLog again;
    EXPECT_TRUE(again.Open(dir, 3)) << n << ": " << again.error();
    again.WriteFinal(FinalRecord{});
    for (const char *m : {"events.log", "ticks.log", "captures.log", "final"})
      std::remove((dir + "/" + m).c_str());
  }
}

TEST_F(Fixture, WriterReportsIoError) {
  StampClockLog log;
  EXPECT_FALSE(log.Open(dir + "/does/not/exist", 1));
  EXPECT_FALSE(log.ok());
  EXPECT_FALSE(log.error().empty());
  // Writes after a failure do nothing and do not throw.
  log.WriteEvent({StampEventType::Jump, 1, 0, 0, 0, 0, 0});
  log.WriteTick(1, 0, 0, 0, 0, 0, MakeInterval());
  log.WriteCapture(CaptureRecord{});
  log.WriteFinal(FinalRecord{});
  EXPECT_FALSE(log.ok());
}

TEST_F(Fixture, FirstErrorIsKept) {
  StampClockLog log;
  EXPECT_FALSE(log.Open(dir + "/nope", 1));
  const std::string first = log.error();
  EXPECT_FALSE(log.Open(dir + "/nope2", 1));
  EXPECT_EQ(log.error(), first);
}

TEST_F(Fixture, WriteBeforeOpenIsIgnored) {
  StampClockLog log;
  log.WriteEvent({StampEventType::Jump, 1, 0, 0, 0, 0, 0});
  log.WriteFinal(FinalRecord{});
  EXPECT_TRUE(log.ok());  // nothing was attempted
}
