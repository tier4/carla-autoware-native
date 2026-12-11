// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <gtest/gtest.h>

#include <carla/ros2/StampClockLog.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace carla::ros2;

namespace {

using KV = std::map<std::string, std::string>;

namespace fs = std::filesystem;

// Creates a unique directory under the temp directory; empty path on failure.
fs::path MakeTempDir() {
  static int counter = 0;
  std::error_code ec;
  const fs::path base = fs::temp_directory_path(ec);
  if (ec) return {};
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  for (int i = 0; i < 100; ++i) {
    const fs::path dir = base / ("stamp_clock_log_" + std::to_string(stamp) + "_" +
                                 std::to_string(counter++));
    if (fs::create_directory(dir, ec) && !ec) return dir;
  }
  return {};
}

// Non-throwing removal of the four log entries (and final.tmp) in dir.
void RemoveLogs(const std::string &dir) {
  std::error_code ec;
  for (const char *m : {"events.log", "ticks.log", "captures.log", "final", "final.tmp"})
    fs::remove(dir + "/" + m, ec);
}

std::string ReadAll(const fs::path &path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::vector<KV> ReadLines(const fs::path &path) {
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

struct StampClockLogTest : ::testing::Test {
  std::string dir;
  fs::path root;
  void SetUp() override {
    root = MakeTempDir();
    ASSERT_FALSE(root.empty()) << "cannot create a temporary directory";
    dir = root.string();
  }
  void TearDown() override {
    if (root.empty()) return;
    std::error_code ec;
    fs::remove_all(root, ec);
  }
};

StampInterval MakeInterval() {
  return StampInterval{77, 2, 5, 1000, 100, 200, 10, 20, false};
}

} // namespace

TEST_F(StampClockLogTest, WritesKeyValueLines) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 77)) << log.error();
  log.WriteEvent({StampEventType::TickNonAdvance, 1, 111, 2, 1000, 200, -5});
  log.WriteTick(9, 2, 111, 222, 200, 1000, MakeInterval());
  log.WriteCapture({2, "lidar_front", 4, 1000, 1, 2, 3, 4, 5, 4294967295u, 7});
  FinalRecord f{};
  f.run_id = 77;
  f.last_event_seq = 1;
  f.counts = {{"tick_nonadvance", 1}};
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
  EXPECT_EQ(ev[0]["event"], "tick_nonadvance");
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
  EXPECT_EQ(cp[0]["lidar"], "lidar_front");
  EXPECT_EQ(cp[0]["capture_id"], "4");
  EXPECT_EQ(cp[0]["frame"], "1000");
  EXPECT_EQ(cp[0]["t_base_ns"], "1");
  EXPECT_EQ(cp[0]["r_lo_ns"], "2");
  EXPECT_EQ(cp[0]["r_hi_ns"], "3");
  EXPECT_EQ(cp[0]["o_c_ns"], "4");
  EXPECT_EQ(cp[0]["k"], "5");
  EXPECT_EQ(cp[0]["udp_seq_first"], "4294967295");
  EXPECT_EQ(cp[0]["udp_seq_count"], "7");
  // The UDP sequence keys come last, after the keys in their original order.
  const std::string raw = ReadAll(dir + "/captures.log");
  EXPECT_NE(raw.find(" o_c_ns=4 k=5 udp_seq_first=4294967295 udp_seq_count=7\n"), std::string::npos) << raw;

  auto fn = ReadLines(dir + "/final");
  ASSERT_EQ(fn.size(), 1u);
  EXPECT_EQ(fn[0]["run_id"], "77");
  EXPECT_EQ(fn[0]["last_event_seq"], "1");
  EXPECT_EQ(fn[0]["ticks"], "1");
  EXPECT_EQ(fn[0]["last_tick_seq"], "9");
  EXPECT_EQ(fn[0]["last_frame"], "1000");
  EXPECT_EQ(fn[0]["last_s_ns"], "200");
  EXPECT_EQ(fn[0]["last_tick_mono_ns"], "111");
  EXPECT_EQ(fn[0]["count_tick_nonadvance"], "1");
  EXPECT_EQ(fn[0]["captures_lidar_front"], "1");
}

TEST_F(StampClockLogTest, NonMonoEventsNameTheirGuard) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 77)) << log.error();
  StampEvent frame{StampEventType::NonMono, 1, 10, 1, 5, 200, -3};
  frame.guard = StampGuard::Frame;
  StampEvent pub{StampEventType::NonMono, 2, 11, 1, 6, 250, -4};
  pub.guard = StampGuard::Publisher;
  pub.publisher_id = 4294967295u;
  log.WriteEvent(frame);
  log.WriteEvent(pub);
  log.WriteEvent({StampEventType::Jump, 3, 12, 1, 7, 300, 60});
  ASSERT_TRUE(log.ok()) << log.error();
  auto ev = ReadLines(dir + "/events.log");
  ASSERT_EQ(ev.size(), 3u);
  EXPECT_EQ(ev[0]["event"], "nonmono");
  EXPECT_EQ(ev[0]["value_ns"], "-3");
  EXPECT_EQ(ev[0]["guard"], "frame");
  EXPECT_EQ(ev[0].count("publisher_id"), 0u);
  EXPECT_EQ(ev[1]["event"], "nonmono");
  EXPECT_EQ(ev[1]["guard"], "publisher");
  EXPECT_EQ(ev[1]["publisher_id"], "4294967295");
  // Other events keep the plain line.
  EXPECT_EQ(ev[2].count("guard"), 0u);
  EXPECT_EQ(ev[2].count("publisher_id"), 0u);
}

TEST_F(StampClockLogTest, AllEventTypeNames) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  const StampEventType types[] = {
      StampEventType::Jump, StampEventType::Drift, StampEventType::WallJump,
      StampEventType::NonMono, StampEventType::TickNonAdvance,
      StampEventType::HistoryMiss, StampEventType::Extrapolated,
      StampEventType::EpisodeChange, StampEventType::EpisodeDrop};
  const char *names[] = {"jump", "drift", "wall_jump", "nonmono", "tick_nonadvance",
                         "history_miss", "extrapolated", "episode_change", "episode_drop"};
  uint64_t seq = 0;
  for (auto t : types) log.WriteEvent({t, ++seq, 0, 0, 0, 0, 0});
  auto ev = ReadLines(dir + "/events.log");
  ASSERT_EQ(ev.size(), 9u);
  for (size_t i = 0; i < 9; ++i) EXPECT_EQ(ev[i]["event"], names[i]);
  EXPECT_STREQ(StampEventTypeName(StampEventType::WallJump), "wall_jump");
}

TEST_F(StampClockLogTest, EventsAreFlushedImmediately) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 5));
  log.WriteEvent({StampEventType::Jump, 1, 10, 0, 1, 2, 3});
  EXPECT_EQ(ReadLines(dir + "/events.log").size(), 1u);
  log.WriteEvent({StampEventType::Drift, 2, 11, 0, 1, 2, 3});
  EXPECT_EQ(ReadLines(dir + "/events.log").size(), 2u);
}

TEST_F(StampClockLogTest, FinalCountsMatchWrites) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 5));
  std::map<std::string, uint64_t> counts, caps;
  uint64_t seq = 0;
  const std::pair<StampEventType, int> evs[] = {{StampEventType::Jump, 3},
                                                {StampEventType::NonMono, 2},
                                                {StampEventType::HistoryMiss, 1}};
  for (const auto &e : evs)
    for (int i = 0; i < e.second; ++i) log.WriteEvent({e.first, ++seq, 0, 0, 0, 0, 0});
  const std::pair<const char *, int> lidars[] = {{"front", 4}, {"rear.left-2", 2}};
  uint64_t id = 0;
  for (const auto &l : lidars)
    for (int i = 0; i < l.second; ++i) {
      CaptureRecord c;
      c.lidar = l.first;
      c.capture_id = ++id;
      c.udp_seq_count = 1;
      log.WriteCapture(c);
    }
  for (int i = 0; i < 6; ++i) log.WriteTick(i + 1, 0, 0, 0, 0, 0, MakeInterval());
  // Count from the logs, not from what the test wrote.
  for (auto e : ReadLines(dir + "/events.log")) ++counts[e["event"]];
  for (auto c : ReadLines(dir + "/captures.log")) ++caps[c["lidar"]];
  FinalRecord f{};
  f.run_id = 5;
  f.last_event_seq = seq;
  f.counts = counts;
  f.ticks = ReadLines(dir + "/ticks.log").size();
  f.captures_per_lidar = caps;
  log.WriteFinal(f);
  ASSERT_TRUE(log.ok()) << log.error();
  auto fn = ReadLines(dir + "/final");
  ASSERT_EQ(fn.size(), 1u);
  EXPECT_EQ(fn[0]["count_jump"], "3");
  EXPECT_EQ(fn[0]["count_nonmono"], "2");
  EXPECT_EQ(fn[0]["count_history_miss"], "1");
  EXPECT_EQ(fn[0]["ticks"], "6");
  EXPECT_EQ(fn[0]["captures_front"], "4");
  EXPECT_EQ(fn[0]["captures_rear.left-2"], "2");
  EXPECT_EQ(fn[0]["last_event_seq"], "6");
}

TEST_F(StampClockLogTest, OpenRefusesExistingFiles) {
  for (const char *n : {"events.log", "ticks.log", "captures.log", "final"}) {
    const std::string path = dir + "/" + n;
    { std::ofstream(path, std::ios::binary) << "run_id=1\n"; }
    {
      StampClockLog log;
      EXPECT_FALSE(log.Open(dir, 2)) << n;
      EXPECT_FALSE(log.ok());
      EXPECT_FALSE(log.error().empty());
    }
    EXPECT_EQ(ReadAll(path), "run_id=1\n");  // untouched, byte for byte
    // A refused Open leaves nothing behind that would block a retry.
    for (const char *m : {"events.log", "ticks.log", "captures.log", "final"})
      EXPECT_EQ(std::string(m) == n, fs::exists(dir + "/" + m)) << m;
    std::error_code rec;
    fs::remove(path, rec);
    {
      StampClockLog again;
      EXPECT_TRUE(again.Open(dir, 3)) << n << ": " << again.error();
      FinalRecord f;
      f.run_id = 3;
      again.WriteFinal(f);
      EXPECT_TRUE(again.ok()) << again.error();
    }
    RemoveLogs(dir);
  }
}

TEST_F(StampClockLogTest, OpenRefusesDanglingSymlinkAndCleansOnlyItsOwnFiles) {
  for (const char *n : {"events.log", "ticks.log", "captures.log", "final"}) {
    std::error_code ec;
    fs::create_symlink(dir + "/missing_target", dir + "/" + n, ec);
    if (ec) GTEST_SKIP() << "symlinks unavailable: " << ec.message();
    // A bystander file that a failed Open must not remove.
    { std::ofstream(dir + "/unrelated.txt") << "x"; }
    {
      StampClockLog log;
      EXPECT_FALSE(log.Open(dir, 2)) << n;
      EXPECT_FALSE(log.ok());
    }
    for (const char *m : {"events.log", "ticks.log", "captures.log", "final"})
      EXPECT_EQ(std::string(m) == n, fs::symlink_status(dir + "/" + m, ec).type() !=
                                         fs::file_type::not_found) << m;
    EXPECT_TRUE(fs::exists(dir + "/unrelated.txt"));
    RemoveLogs(dir);
    fs::remove(dir + "/unrelated.txt", ec);
  }
}

TEST_F(StampClockLogTest, WriterReportsIoError) {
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

TEST_F(StampClockLogTest, FirstErrorIsKept) {
  StampClockLog log;
  EXPECT_FALSE(log.Open(dir + "/nope", 1));
  const std::string first = log.error();
  EXPECT_FALSE(log.Open(dir + "/nope2", 1));
  EXPECT_EQ(log.error(), first);
}

TEST_F(StampClockLogTest, WriteBeforeOpenIsIgnored) {
  StampClockLog log;
  log.WriteEvent({StampEventType::Jump, 1, 0, 0, 0, 0, 0});
  log.WriteFinal(FinalRecord{});
  EXPECT_TRUE(log.ok());  // nothing was attempted
}

TEST_F(StampClockLogTest, TicksAndCapturesAreVisibleBeforeFinal) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 5));
  log.WriteTick(1, 0, 1, 2, 3, 4, MakeInterval());
  EXPECT_EQ(ReadLines(dir + "/ticks.log").size(), 1u);
  CaptureRecord c;
  c.lidar = "front";
  c.udp_seq_count = 1;
  log.WriteCapture(c);
  EXPECT_EQ(ReadLines(dir + "/captures.log").size(), 1u);
  EXPECT_FALSE(fs::exists(dir + "/final"));
}

TEST_F(StampClockLogTest, FinalRunIdMismatchIsAnErrorAndWritesNoFinal) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 3));
  log.WriteFinal(FinalRecord{});  // run_id 0 != 3
  EXPECT_FALSE(log.ok());
  EXPECT_FALSE(log.error().empty());
  EXPECT_FALSE(fs::exists(dir + "/final"));
}

TEST_F(StampClockLogTest, InvalidLidarNameIsAnError) {
  for (const char *bad : {"lidar front", "lidar=front", "", "a/b", "caf\xc3\xa9"}) {
    {
      StampClockLog log;
      ASSERT_TRUE(log.Open(dir, 1));
      CaptureRecord c;
      c.lidar = bad;
      c.udp_seq_count = 1;
      log.WriteCapture(c);
      EXPECT_FALSE(log.ok()) << "[" << bad << "]";
      EXPECT_NE(log.error().find("lidar"), std::string::npos);
      EXPECT_TRUE(ReadLines(dir + "/captures.log").empty());
    }
    RemoveLogs(dir);
  }
}

TEST_F(StampClockLogTest, CaptureWithoutPacketsIsAnError) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  CaptureRecord c;
  c.lidar = "front";
  c.capture_id = 1;
  c.udp_seq_first = 5;
  c.udp_seq_count = 0;  // a capture line names the packets it sent: at least one
  log.WriteCapture(c);
  EXPECT_FALSE(log.ok());
  EXPECT_NE(log.error().find("udp_seq_count"), std::string::npos) << log.error();
  EXPECT_TRUE(ReadLines(dir + "/captures.log").empty());
}

TEST_F(StampClockLogTest, InvalidFinalKeysAreAnErrorAndWriteNoFinal) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  FinalRecord f;
  f.run_id = 1;
  f.captures_per_lidar = {{"lidar front", 1}};
  log.WriteFinal(f);
  EXPECT_FALSE(log.ok());
  EXPECT_FALSE(fs::exists(dir + "/final"));
}

#ifndef NO_SEAM
TEST_F(StampClockLogTest, FinalWriteFailureLeavesNoFinal) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  log.SetFinalWriteFaultForTest([] { return true; });
  FinalRecord f;
  f.run_id = 1;
  log.WriteFinal(f);
  EXPECT_FALSE(log.ok());
  EXPECT_FALSE(log.error().empty());
  EXPECT_FALSE(fs::exists(dir + "/final"));
  for (const auto &e : fs::directory_iterator(dir))
    EXPECT_NE(e.path().filename().string().rfind("final", 0), 0u) << e.path();
}

TEST_F(StampClockLogTest, FinalIsNotOverwrittenWhenItAppearsLate) {
  StampClockLog log;
  ASSERT_TRUE(log.Open(dir, 1));
  { std::ofstream(dir + "/final", std::ios::binary) << "other\n"; }
  FinalRecord f;
  f.run_id = 1;
  log.WriteFinal(f);
  EXPECT_FALSE(log.ok());
  EXPECT_EQ(ReadAll(dir + "/final"), "other\n");
  EXPECT_FALSE(fs::exists(dir + "/final.tmp"));
  EXPECT_NE(log.error().find("cannot publish"), std::string::npos) << log.error();
}
#endif
