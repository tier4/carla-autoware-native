// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <gtest/gtest.h>

#include <carla/ros2/StampClock.h>

#include <limits>
#include <string>
#include <vector>

using namespace carla::ros2;

namespace {

constexpr int64_t kMs = 1'000'000;
constexpr int64_t kSimDomain = int64_t(1) << 52;   // sim time domain
constexpr int64_t kWallDomain = int64_t(1) << 62;  // wall/mono domain
constexpr int64_t kW0 = 1'700'000'000'000'000'000;  // an arbitrary wall time

StampClockConfig WallConfig() {
  StampClockConfig c;
  c.mode = StampMode::Wall;
  return c;
}

// Helper that feeds ticks so that e_before is a chosen value.
struct Rig {
  StampClock clock;
  int64_t s = 1'000'000'000;
  int64_t real = kW0;
  int64_t mono = 5'000'000'000;
  uint64_t frame = 0;
  uint32_t episode = 1;
  int64_t o_hi = 0;  // end offset of the latest interval

  explicit Rig(StampClockConfig c = WallConfig()) : clock(c, 7) {}

  const StampInterval& First() {
    const auto& iv = clock.OnTick(episode, frame++, s, real, mono);
    o_hi = iv.o_hi;
    return iv;
  }

  // Advance by ds with e_before == e (e = s_k + o_hi(k-1) - w).
  const StampInterval& Next(int64_t ds, int64_t e) {
    s += ds;
    real = s + o_hi - e;
    mono += ds;
    const auto& iv = clock.OnTick(episode, frame++, s, real, mono);
    o_hi = iv.o_hi;
    return iv;
  }
};

size_t Count(const std::vector<StampEvent>& ev, StampEventType t) {
  size_t n = 0;
  for (const auto& e : ev) n += (e.type == t) ? 1 : 0;
  return n;
}

}  // namespace

TEST(StampClock, FirstTickAnchorsToWall) {
  StampClock c(WallConfig(), 1);
  const auto& iv = c.OnTick(1, 10, 1'000'000'000, kW0, 0);
  EXPECT_TRUE(iv.lo_unbounded);
  EXPECT_EQ(iv.k, 0u);
  EXPECT_EQ(c.Lookup(1'000'000'000).stamp_ns, kW0);
  const auto early = c.Lookup(-5'000'000);
  EXPECT_EQ(early.k, 0u);
  EXPECT_EQ(early.stamp_ns, kW0 - 1'000'000'000 - 5'000'000);
  EXPECT_TRUE(c.DrainEvents().empty());
}

TEST(StampClock, SlewIsBoundedPerTick) {
  Rig r;
  r.First();
  const auto iv = r.Next(25 * kMs, 10 * kMs);
  EXPECT_EQ(iv.o_hi - iv.o_lo, -25'000);  // 1000 ppm of 25 ms, reduces e
  const auto iv2 = r.Next(25 * kMs, -10 * kMs);
  EXPECT_EQ(iv2.o_hi - iv2.o_lo, 25'000);
}

TEST(StampClock, DeadbandHoldsOffset) {
  Rig r;
  r.First();
  const auto iv = r.Next(25 * kMs, 500'000);
  EXPECT_EQ(iv.o_hi, iv.o_lo);
  const auto iv2 = r.Next(25 * kMs, -500'000);
  EXPECT_EQ(iv2.o_hi, iv2.o_lo);
}

TEST(StampClock, JumpGoesToHeadOfInterval) {
  Rig r;
  r.First();
  const auto prev = r.Next(25 * kMs, 0);
  const int64_t s_prev = r.s;
  const auto iv = r.Next(25 * kMs, -60 * kMs);
  EXPECT_EQ(iv.o_lo, prev.o_hi + 60 * kMs);
  EXPECT_EQ(iv.o_hi, iv.o_lo);
  EXPECT_EQ(r.clock.Lookup(r.s).stamp_ns, r.real);
  EXPECT_EQ(r.clock.Lookup(s_prev).k, prev.k);
  EXPECT_EQ(r.clock.Lookup(s_prev + 1).k, iv.k);
  const auto ev = r.clock.DrainEvents();
  EXPECT_EQ(Count(ev, StampEventType::Jump), 1u);
  EXPECT_EQ(Count(ev, StampEventType::Drift), 0u);
}

TEST(StampClock, NeverJumpsBackward) {
  Rig r;
  r.First();
  const auto iv = r.Next(25 * kMs, 80 * kMs);
  EXPECT_EQ(iv.o_hi - iv.o_lo, -25'000);
  EXPECT_EQ(iv.o_lo, r.clock.Lookup(r.s).stamp_ns - r.s - (iv.o_hi - iv.o_lo));
  EXPECT_EQ(Count(r.clock.DrainEvents(), StampEventType::Jump), 0u);
}

TEST(StampClock, IntervalsAreImmutable) {
  Rig r;
  r.First();
  for (int i = 0; i < 5; ++i) r.Next(25 * kMs, (i % 2 ? -3 : 4) * kMs);
  const auto first = r.clock.DrainNewIntervals();
  ASSERT_EQ(first.size(), 6u);
  for (int i = 0; i < 40; ++i) r.Next(25 * kMs, 2 * kMs);
  const auto later = r.clock.DrainNewIntervals();
  ASSERT_EQ(later.size(), 40u);
  EXPECT_EQ(later.front().k, 6u);
  // Stamps of old sim times are unchanged after many more ticks.
  const auto& a = first[3];
  const auto look = r.clock.Lookup(a.s_hi);
  EXPECT_EQ(look.k, a.k);
  EXPECT_EQ(look.stamp_ns, a.s_hi + a.o_hi);
  EXPECT_TRUE(r.clock.DrainNewIntervals().empty());
}

TEST(StampClock, LookupFutureIsExtrapolatedEvent) {
  Rig r;
  r.First();
  const auto iv = r.Next(25 * kMs, 0);
  r.clock.DrainEvents();
  const auto l = r.clock.Lookup(r.s + 10 * kMs);
  EXPECT_EQ(l.stamp_ns, r.s + 10 * kMs + iv.o_hi);
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].type, StampEventType::Extrapolated);
}

TEST(StampClock, LookupBeforeHistoryIsHistoryMissEvent) {
  auto cfg = WallConfig();
  cfg.history_ns = 100 * kMs;
  Rig r(cfg);
  r.First();
  const int64_t s_start = r.s;
  for (int i = 0; i < 100; ++i) r.Next(25 * kMs, 0);  // 2.5 s >> history
  r.clock.DrainEvents();
  const auto l = r.clock.Lookup(s_start + 1);
  EXPECT_GT(l.k, 0u);
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].type, StampEventType::HistoryMiss);
  // A recent time is still served without an event.
  r.clock.Lookup(r.s - 10 * kMs);
  EXPECT_TRUE(r.clock.DrainEvents().empty());
}

TEST(StampClock, TickNonAdvanceCreatesNoInterval) {
  Rig r;
  r.First();
  r.Next(25 * kMs, 0);
  r.clock.DrainNewIntervals();
  r.clock.DrainEvents();
  r.clock.OnTick(r.episode, r.frame++, r.s, r.real + 25 * kMs, r.mono + 25 * kMs);
  r.clock.OnTick(r.episode, r.frame++, r.s - kMs, r.real + 50 * kMs, r.mono + 50 * kMs);
  EXPECT_TRUE(r.clock.DrainNewIntervals().empty());
  const auto ev = r.clock.DrainEvents();
  EXPECT_EQ(Count(ev, StampEventType::TickNonAdvance), 2u);
}

TEST(StampClock, DriftEventUsesBeforeValue) {
  Rig r;
  r.First();
  r.Next(25 * kMs, -120 * kMs);
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(Count(ev, StampEventType::Drift), 1u);
  for (const auto& e : ev) {
    if (e.type == StampEventType::Drift) { EXPECT_EQ(e.value_ns, -120 * kMs); }
  }
  EXPECT_EQ(Count(ev, StampEventType::Jump), 1u);
}

TEST(StampClock, WallJumpEvent) {
  Rig r;
  r.First();
  r.Next(25 * kMs, 0);
  r.clock.DrainEvents();
  // real advances 7 ms more than mono.
  r.s += 25 * kMs;
  r.mono += 25 * kMs;
  r.real += 25 * kMs + 7 * kMs;
  r.clock.OnTick(r.episode, r.frame++, r.s, r.real, r.mono);
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(Count(ev, StampEventType::WallJump), 1u);
  for (const auto& e : ev) {
    if (e.type == StampEventType::WallJump) { EXPECT_EQ(e.value_ns, 7 * kMs); }
  }
  // 4 ms is below the 5 ms threshold.
  r.s += 25 * kMs;
  r.mono += 25 * kMs;
  r.real += 25 * kMs + 4 * kMs;
  r.clock.OnTick(r.episode, r.frame++, r.s, r.real, r.mono);
  EXPECT_EQ(Count(r.clock.DrainEvents(), StampEventType::WallJump), 0u);
}

TEST(StampClock, MonotonicGuardClampsAndCounts) {
  Rig r;
  r.First();
  EXPECT_EQ(r.clock.CheckMonotonic(1, 100), 100);
  EXPECT_EQ(r.clock.CheckMonotonic(1, 90), 101);
  EXPECT_EQ(r.clock.CheckMonotonic(2, 50), 50);  // independent publisher
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].type, StampEventType::NonMono);
  EXPECT_EQ(ev[0].value_ns, -10);
  // The event names the guard that corrected the stamp.
  EXPECT_EQ(ev[0].guard, StampGuard::Publisher);
  EXPECT_EQ(ev[0].publisher_id, 1u);
}

TEST(StampClock, FrameNonMonoIsAnEventOfTheFrameGuard) {
  Rig r;
  r.First();
  r.clock.DrainEvents();
  r.clock.ReportFrameNonMono(-7);
  const auto ev = r.clock.DrainEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].type, StampEventType::NonMono);
  EXPECT_EQ(ev[0].value_ns, -7);
  EXPECT_EQ(ev[0].guard, StampGuard::Frame);
  EXPECT_EQ(ev[0].s_ns, r.s);  // in the context of the latest tick
  EXPECT_EQ(ev[0].episode, r.episode);
}

TEST(StampClock, EpisodeChangeNeverGoesBack) {
  auto cfg = WallConfig();
  cfg.back_ns = 110 * kMs;
  Rig r(cfg);
  r.episode = 1;
  r.First();
  r.Next(25 * kMs, 0);
  // Old episode published a stamp 30 ms ahead of the wall.
  const int64_t t_old = r.real + 30 * kMs;
  r.clock.NotePublished(t_old);
  r.clock.NotePublished(t_old - 5 * kMs);  // max is kept
  r.clock.DrainEvents();

  const int64_t s0 = 40'000'000'000;
  const int64_t w0 = t_old - 20 * kMs;
  const auto& iv = r.clock.OnTick(2, 500, s0, w0, r.mono + 25 * kMs);
  EXPECT_TRUE(iv.lo_unbounded);
  EXPECT_EQ(iv.episode, 2u);
  EXPECT_EQ(iv.k, 0u);
  EXPECT_GE(r.clock.Lookup(s0 - 110 * kMs).stamp_ns, t_old + 1000);
  EXPECT_TRUE(r.clock.Admit(s0 - 110 * kMs));
  EXPECT_FALSE(r.clock.Admit(s0 - 111 * kMs));
  const auto ev = r.clock.DrainEvents();
  EXPECT_EQ(Count(ev, StampEventType::EpisodeChange), 1u);
  EXPECT_EQ(Count(ev, StampEventType::EpisodeDrop), 1u);
}

TEST(StampClock, EpisodeChangeKeepsWallWhenAlreadyLater) {
  Rig r;
  r.First();
  r.Next(25 * kMs, 0);
  r.clock.NotePublished(r.real - 500 * kMs);
  const int64_t s0 = 9'000'000'000;
  const int64_t w0 = r.real + 100 * kMs;
  r.clock.OnTick(2, 9, s0, w0, r.mono + 100 * kMs);
  EXPECT_EQ(r.clock.Lookup(s0).stamp_ns, w0);
}

TEST(StampClock, Int64RangeNearEpoch) {
  StampClock c(WallConfig(), 1);
  const int64_t s0 = 4'000'000'000'000'000;  // 4e15 ns, inside the sim domain
  const int64_t w0 = 1'700'000'000'000'000'000;
  c.OnTick(1, 0, s0, w0, 0);
  // e_before = +10 ms, slew -25000 ns over 25 ms.
  const int64_t s1 = s0 + 25 * kMs;
  const auto iv = c.OnTick(1, 1, s1, s1 + (w0 - s0) - 10 * kMs, 25 * kMs);
  ASSERT_EQ(iv.o_hi - iv.o_lo, -25'000);
  // Midpoint: floor(-25000 * 12.5e6 / 25e6) = -12500 exactly.
  EXPECT_EQ(c.Lookup(s0 + 12'500'000).stamp_ns, s0 + 12'500'000 + iv.o_lo - 12'500);
  // One ns in: floor(-25000 / 25e6) = -1 (floor, not truncation).
  EXPECT_EQ(c.Lookup(s0 + 1).stamp_ns, s0 + 1 + iv.o_lo - 1);
  // End of interval hits o_hi exactly.
  EXPECT_EQ(c.Lookup(s1).stamp_ns, s1 + iv.o_hi);
  // A long interval: the product (o_hi-o_lo)*(s-s_lo) exceeds int64.
  StampClock d(WallConfig(), 1);
  const int64_t w1 = 100'000'000'000'000'000;
  d.OnTick(1, 0, -s0, w1, 0);
  const int64_t o1 = w1 + s0;
  d.OnTick(1, 1, s0, s0 + o1 - 10 * kMs, 1);
  const auto ivs2 = d.DrainNewIntervals();
  ASSERT_EQ(ivs2.size(), 2u);
  const auto iv2 = ivs2.back();
  ASSERT_EQ(iv2.o_hi - iv2.o_lo, -10 * kMs);  // slew limit 8e12 ns >= 10 ms
  // s - s_lo = 4e15; (-1e7) * 4e15 overflows int64 but not 128 bit.
  EXPECT_EQ(d.Lookup(0).stamp_ns, iv2.o_lo - 5 * kMs);
}

TEST(StampClock, IntermediateSumsAreWidenedBeforeNarrowing) {
  // Inside the domain, (o_hi - o_lo) * (s - s_lo) is about 2^104 and
  // exceeds int64; the stamps themselves are near 2^62.
  const int64_t S = kSimDomain;
  StampClockConfig cfg = WallConfig();
  cfg.slew_ppm = 999'999;
  StampClock c(cfg, 1);
  c.OnTick(1, 0, -S, kWallDomain - S, 0);  // o = 2^62
  const auto iv = c.OnTick(1, 1, S, kWallDomain, 1);  // e_before = 2^52
  ASSERT_EQ(iv.o_lo, kWallDomain);
  ASSERT_EQ(iv.o_hi, kWallDomain - S);
  EXPECT_EQ(c.Lookup(S).stamp_ns, kWallDomain);
  // midpoint s = 0: floor(-2^52 * 2^52 / 2^53) = -2^51
  EXPECT_EQ(c.Lookup(0).stamp_ns, kWallDomain - S / 2);
}

TEST(StampClock, SimTimeBelowZeroIsNotClamped) {
  StampClock c(WallConfig(), 1);
  c.OnTick(1, 0, 0, kW0, 0);
  EXPECT_EQ(c.Lookup(-30 * kMs).stamp_ns, kW0 - 30 * kMs);
  EXPECT_EQ(c.Lookup(-kSimDomain).stamp_ns, kW0 - kSimDomain);
  EXPECT_EQ(c.Lookup(-kSimDomain - 100).stamp_ns, kW0 - kSimDomain);  // clamped
  EXPECT_TRUE(c.DrainEvents().empty());
}

TEST(StampClock, EpisodeLowerBoundWithLargeOutput) {
  auto cfg = WallConfig();
  cfg.back_ns = int64_t(1) << 40;
  StampClock c(cfg, 1);
  c.OnTick(1, 0, 0, kW0, 0);
  const int64_t t_old = kWallDomain;  // 2^62
  c.NotePublished(t_old);
  c.OnTick(2, 1, 0, 0, 1);
  EXPECT_GE(c.Lookup(-cfg.back_ns).stamp_ns, t_old + cfg.quantum_ns);
  EXPECT_TRUE(c.Admit(-cfg.back_ns));
  EXPECT_FALSE(c.Admit(-cfg.back_ns - 1));
}

TEST(StampClock, EpisodeLowerBoundWithBeyondDomainStamp) {
  auto cfg = WallConfig();
  cfg.back_ns = 1000;
  StampClock c(cfg, 1);
  c.OnTick(1, 0, 0, kW0, 0);
  const int64_t t_old = kWallDomain + (int64_t(1) << 60);  // not clamped
  c.NotePublished(t_old);
  c.OnTick(2, 1, 0, 0, 1);
  EXPECT_GE(c.Lookup(-1000).stamp_ns, t_old + cfg.quantum_ns);
}

TEST(StampClock, SlewIsCorrectAtDomainEdge) {
  auto cfg = WallConfig();
  cfg.slew_ppm = 999'999;
  const int64_t S = kSimDomain;
  StampClock c(cfg, 1);
  c.OnTick(1, 0, -S, kWallDomain, 0);  // o = 2^62 + 2^52
  const auto iv = c.OnTick(1, 1, S, 0, 1);  // e_before huge and positive
  const __int128 limit = static_cast<__int128>(999'999) * (2 * S) / 1'000'000;
  EXPECT_EQ(iv.o_lo, kWallDomain + S);
  EXPECT_EQ(static_cast<__int128>(iv.o_hi), static_cast<__int128>(iv.o_lo) - limit);
  // Out-of-domain inputs are clamped to the edge, not wrapped.
  StampClock d(cfg, 1);
  d.OnTick(1, 0, std::numeric_limits<int64_t>::min(), std::numeric_limits<int64_t>::max(), 0);
  const auto iv2 = d.OnTick(1, 1, std::numeric_limits<int64_t>::max(), -5, 1);
  EXPECT_EQ(iv2.s_lo, -S);
  EXPECT_EQ(iv2.s_hi, S);
  EXPECT_EQ(iv2.o_lo, kWallDomain + S);
}

TEST(StampClock, MonotonicGuardAtInt64Max) {
  const int64_t M = std::numeric_limits<int64_t>::max();
  StampClock c(WallConfig(), 1);
  EXPECT_EQ(c.CheckMonotonic(1, M), M);  // output stamps are not clamped
  EXPECT_EQ(c.CheckMonotonic(1, M), M);  // +1 would overflow: saturate
  EXPECT_EQ(c.CheckMonotonic(1, 5), M);
  const auto ev = c.DrainEvents();
  ASSERT_EQ(ev.size(), 2u);
  EXPECT_EQ(ev[0].type, StampEventType::NonMono);
  EXPECT_EQ(ev[1].type, StampEventType::NonMono);
}

TEST(StampClock, HistoryTrimAtLowerDomainEdge) {
  StampClock c(WallConfig(), 1);
  c.OnTick(1, 0, std::numeric_limits<int64_t>::min(), 0, 0);
  for (int i = 1; i < 200; ++i)
    c.OnTick(1, i, -kSimDomain + i * 25 * kMs, i * 25 * kMs, i * 25 * kMs);
  EXPECT_EQ(c.Lookup(-kSimDomain + 199 * 25 * kMs).k, 199u);
}

TEST(StampClock, ConstructorClampsConfig) {
  StampClockConfig cfg = WallConfig();
  cfg.step_ns = -5;
  cfg.slew_ppm = 5'000'000;
  cfg.history_ns = std::numeric_limits<int64_t>::max();
  cfg.back_ns = std::numeric_limits<int64_t>::max();
  cfg.quantum_ns = std::numeric_limits<int64_t>::max();
  StampClock c(cfg, 1);
  c.OnTick(1, 0, 0, kW0, 0);
  c.NotePublished(kW0);
  c.OnTick(2, 1, 1'000'000'000, kW0, 1);  // must not overflow with clamped config
  EXPECT_GE(c.Lookup(1'000'000'000).stamp_ns, kW0);
}

TEST(StampClock, ParseArgsEnforcesTimeUpperBound) {
  std::string err;
  std::vector<std::string> ign;
  const std::vector<std::string> base = {"-ros2-stamp-clock=wall", "-ros2-stamp-log-dir=/x"};
  auto with = [&](const std::string& a) {
    auto v = base;
    v.push_back(a);
    return ParseStampClockArgs(v, &err, &ign);
  };
  EXPECT_TRUE(with("-ros2-stamp-step-ms=1099511"));
  EXPECT_FALSE(with("-ros2-stamp-step-ms=1099512"));
  EXPECT_TRUE(with("-ros2-stamp-max-drift-ms=1099511"));
  EXPECT_FALSE(with("-ros2-stamp-max-drift-ms=1099512"));
  EXPECT_TRUE(with("-ros2-stamp-deadband-us=1099511627"));
  EXPECT_FALSE(with("-ros2-stamp-deadband-us=1099511628"));
}

TEST(StampClock, ParseArgsRejectsBadValues) {
  std::string err;
  std::vector<std::string> ign;
  EXPECT_FALSE(ParseStampClockArgs({"-ros2-stamp-clock=bogus"}, &err, &ign));
  EXPECT_FALSE(err.empty());
  err.clear();
  EXPECT_FALSE(ParseStampClockArgs({"-ros2-stamp-clock=wall", "-ros2-stamp-log-dir=/x",
                                    "-ros2-stamp-slew-ppm=1000000"}, &err, &ign));
  EXPECT_FALSE(err.empty());
  err.clear();
  EXPECT_FALSE(ParseStampClockArgs({"-ros2-stamp-clock=wall", "-ros2-stamp-log-dir=/x",
                                    "-ros2-stamp-step-ms=-5"}, &err, &ign));
  EXPECT_FALSE(err.empty());
  err.clear();
  EXPECT_FALSE(ParseStampClockArgs({"-ros2-stamp-clock=wall", "-ros2-stamp-log-dir=/x",
                                    "-ros2-stamp-deadband-us=abc"}, &err, &ign));
  EXPECT_FALSE(err.empty());
  err.clear();
  // wall needs a log dir.
  EXPECT_FALSE(ParseStampClockArgs({"-ros2-stamp-clock=wall"}, &err, &ign));
  EXPECT_FALSE(err.empty());
}

TEST(StampClock, ParseArgsAcceptsWallAndConvertsUnits) {
  std::string err;
  std::vector<std::string> ign;
  const auto c = ParseStampClockArgs(
      {"--unrelated", "-ros2-stamp-clock=wall", "-ros2-stamp-log-dir=/tmp/x",
       "-ros2-stamp-slew-ppm=500", "-ros2-stamp-step-ms=20",
       "-ros2-stamp-max-drift-ms=80", "-ros2-stamp-deadband-us=250"}, &err, &ign);
  ASSERT_TRUE(c) << err;
  EXPECT_EQ(c->mode, StampMode::Wall);
  EXPECT_EQ(c->slew_ppm, 500);
  EXPECT_EQ(c->step_ns, 20 * kMs);
  EXPECT_EQ(c->max_drift_ns, 80 * kMs);
  EXPECT_EQ(c->deadband_ns, 250'000);
  EXPECT_EQ(c->log_dir, "/tmp/x");
  EXPECT_TRUE(ign.empty());
}

TEST(StampClock, ParseArgsIgnoresTuningInSim) {
  std::string err;
  std::vector<std::string> ign;
  const auto c = ParseStampClockArgs({"-ros2-stamp-slew-ppm=5"}, &err, &ign);
  ASSERT_TRUE(c) << err;
  EXPECT_EQ(c->mode, StampMode::Sim);
  EXPECT_EQ(c->slew_ppm, 1000);
  ASSERT_EQ(ign.size(), 1u);
  EXPECT_EQ(ign[0], "-ros2-stamp-slew-ppm=5");
  // No args at all: Sim, nothing ignored.
  ign.clear();
  const auto d = ParseStampClockArgs({}, &err, &ign);
  ASSERT_TRUE(d);
  EXPECT_EQ(d->mode, StampMode::Sim);
  EXPECT_TRUE(ign.empty());
}

TEST(StampClock, EventSeqIsContiguous) {
  Rig r;
  r.First();
  r.Next(25 * kMs, -120 * kMs);  // drift + jump
  r.clock.CheckMonotonic(1, 10);
  r.clock.CheckMonotonic(1, 5);
  r.clock.Lookup(r.s + kMs);  // extrapolated
  const auto a = r.clock.DrainEvents();
  r.clock.Lookup(r.s + kMs);
  const auto b = r.clock.DrainEvents();
  ASSERT_GE(a.size(), 4u);
  ASSERT_EQ(b.size(), 1u);
  uint64_t expect = 1;
  for (const auto& e : a) EXPECT_EQ(e.seq, expect++);
  EXPECT_EQ(b[0].seq, expect);
  EXPECT_TRUE(r.clock.DrainEvents().empty());
}
