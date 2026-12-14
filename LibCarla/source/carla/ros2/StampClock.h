// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// StampClock maps simulation time s (int64 ns) to the timestamps that leave
// the simulator, so that they follow the wall clock while simulation time
// itself is never changed.
//
// The map P(s) is piecewise linear. Every tick k creates one immutable
// interval (s_{k-1}, s_k] with an offset that moves from o_lo to o_hi. The
// offset only ever jumps forward; otherwise it slews at a bounded rate.
// Header only; depends on neither the game engine nor ROS.
//
// Input domain (values outside are clamped to the nearest bound before use;
// no event is raised):
//   - simulation time (OnTick's s_ns, Lookup's and Admit's s): [-2^52, 2^52] ns
//     (about +-52 days).
//   - wall and monotonic time (OnTick's real_ns, mono_ns): [0, 2^62] ns.
//   - output stamps (NotePublished, CheckMonotonic) are NOT clamped; the whole
//     int64 range is accepted as is.
//   - config durations (step, max_drift, deadband, history, back, quantum):
//     [0, 2^40] ns; slew_ppm: [0, 1e6). ParseStampClockArgs rejects values
//     outside; the constructor clamps them.
//
// Why nothing saturates for inputs produced by this class: an offset is
// o = real - s (a jump sets it to exactly that, a slew moves it towards that
// value without passing it), so o is in [-2^52, 2^62 + 2^52]. A stamp
// P = s + o is at most 2^62 + 2^53, well below 2^63. After an episode change
// o_0 = max(real - s, T_old + q - s_min) with s_min = s_0 - back >= -2^52 - 2^40
// and q <= 2^40, so o_0 <= T_old + 2^53; this is below 2^63 whenever
// T_old < 2^63 - 2^53, which holds for every stamp this class returns
// (<= 2^62 + 2^53). Products such as (o_hi - o_lo) * (s - s_lo) reach about
// 2^115 and are computed in __int128. Everything is evaluated in 128 bit and
// narrowed to int64 only when stored or returned. The remaining saturation
// (Sat) is a safety net that only triggers for a foreign T_old passed to
// NotePublished that is within 2^53 of INT64_MAX (or for event values); it
// prevents undefined behaviour but then the episode lower bound is not
// guaranteed.

#pragma once

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace carla {
namespace ros2 {

enum class StampMode { Sim, Wall };

struct StampClockConfig {
  StampMode mode = StampMode::Sim;
  int64_t slew_ppm = 1000;
  int64_t step_ns = 50'000'000;
  int64_t max_drift_ns = 100'000'000;
  int64_t deadband_ns = 1'000'000;
  int64_t history_ns = 2'000'000'000;
  int64_t back_ns = 0;       // largest span an output may point before s_k
  int64_t quantum_ns = 1000; // coarsest timestamp granularity of any output
  std::string log_dir;
};

namespace stamp_clock_detail {

inline bool ParseInt(const std::string &text, int64_t *out) {
  if (text.empty()) return false;
  errno = 0;
  char *end = nullptr;
  const long long v = std::strtoll(text.c_str(), &end, 10);
  if (errno != 0 || end == text.c_str() || *end != '\0') return false;
  *out = static_cast<int64_t>(v);
  return true;
}

constexpr int64_t kSimDomain = int64_t(1) << 52;
constexpr int64_t kWallDomain = int64_t(1) << 62;
constexpr int64_t kCfgMax = int64_t(1) << 40;

inline int64_t ClampSim(int64_t v) {
  return v > kSimDomain ? kSimDomain : (v < -kSimDomain ? -kSimDomain : v);
}
inline int64_t ClampWall(int64_t v) {
  return v > kWallDomain ? kWallDomain : (v < 0 ? 0 : v);
}
inline int64_t ClampCfg(int64_t v) { return v < 0 ? 0 : (v > kCfgMax ? kCfgMax : v); }

inline int64_t Sat(__int128 v) {
  constexpr __int128 hi = std::numeric_limits<int64_t>::max();
  constexpr __int128 lo = std::numeric_limits<int64_t>::min();
  return static_cast<int64_t>(v > hi ? hi : (v < lo ? lo : v));
}

// Floor division for a signed 128-bit numerator and a positive denominator.
inline __int128 FloorDiv(__int128 num, __int128 den) {
  __int128 q = num / den;
  if ((num % den != 0) && (num < 0)) --q;
  return q;
}

} // namespace stamp_clock_detail

// Parses the `-ros2-stamp-*` options. Arguments that do not start with
// `-ros2-stamp-` are skipped. Returns nullopt and sets *error on a bad value,
// an unknown option, or a wall mode without a log directory. In sim mode the
// tuning options are validated and then ignored; they are appended to
// *ignored (if not null).
inline std::optional<StampClockConfig>
ParseStampClockArgs(const std::vector<std::string> &args, std::string *error,
                    std::vector<std::string> *ignored) {
  using stamp_clock_detail::ParseInt;
  static const std::string prefix = "-ros2-stamp-";
  // 2^40 ns expressed in each unit, rounded down.
  constexpr int64_t kMaxMs = stamp_clock_detail::kCfgMax / 1'000'000;
  constexpr int64_t kMaxUs = stamp_clock_detail::kCfgMax / 1000;
  StampClockConfig cfg;
  std::vector<std::string> tuning;
  bool wall = false;
  auto fail = [&](const std::string &msg) -> std::optional<StampClockConfig> {
    if (error) *error = msg;
    return std::nullopt;
  };
  for (const auto &arg : args) {
    if (arg.compare(0, prefix.size(), prefix) != 0) continue;
    const auto eq = arg.find('=');
    if (eq == std::string::npos) return fail("missing value: " + arg);
    const std::string key = arg.substr(prefix.size(), eq - prefix.size());
    const std::string val = arg.substr(eq + 1);
    int64_t n = 0;
    if (key == "clock") {
      if (val == "sim") wall = false;
      else if (val == "wall") wall = true;
      else return fail("unknown stamp clock mode: " + val);
      continue;
    }
    if (key == "log-dir") {
      cfg.log_dir = val;
      tuning.push_back(arg);
      continue;
    }
    if (!ParseInt(val, &n)) return fail("not an integer: " + arg);
    if (key == "slew-ppm") {
      if (n < 0 || n >= 1'000'000) return fail("slew-ppm out of range [0, 1000000): " + arg);
      cfg.slew_ppm = n;
    } else if (key == "step-ms") {
      if (n < 0 || n > kMaxMs) return fail("step-ms out of range: " + arg);
      cfg.step_ns = n * 1'000'000;
    } else if (key == "max-drift-ms") {
      if (n < 0 || n > kMaxMs) return fail("max-drift-ms out of range: " + arg);
      cfg.max_drift_ns = n * 1'000'000;
    } else if (key == "deadband-us") {
      if (n < 0 || n > kMaxUs) return fail("deadband-us out of range: " + arg);
      cfg.deadband_ns = n * 1000;
    } else {
      return fail("unknown option: " + arg);
    }
    tuning.push_back(arg);
  }
  if (wall) {
    if (cfg.log_dir.empty()) return fail("wall mode requires -ros2-stamp-log-dir");
    cfg.mode = StampMode::Wall;
  } else {
    // Sim mode: tuning has no effect and stays at the defaults.
    cfg = StampClockConfig();
    if (ignored) ignored->insert(ignored->end(), tuning.begin(), tuning.end());
  }
  return cfg;
}

struct StampInterval {
  uint64_t run_id;
  uint32_t episode;
  uint64_t k;
  uint64_t frame;
  int64_t s_lo, s_hi, o_lo, o_hi;
  bool lo_unbounded;
};

enum class StampEventType {
  Jump, Drift, WallJump, NonMono, TickNonAdvance, HistoryMiss, Extrapolated,
  EpisodeChange, EpisodeDrop
};

// The monotonic guard that raised a NonMono event (None for other events).
//   Publisher: CheckMonotonic, per publisher_id (e.g. an IMU stream).
//   Frame: the guard of the frame stamp (/clock and every frame-synchronous
//   output), kept by the caller and reported with ReportFrameNonMono.
enum class StampGuard : uint8_t { None, Publisher, Frame };

// value_ns per type:
//   Jump: size of the forward jump; Drift: e_before (signed);
//   WallJump: (delta real) - (delta mono); NonMono: offending stamp - last stamp;
//   TickNonAdvance: s_k - s_{k-1}; HistoryMiss / Extrapolated: how far the
//   requested time lies outside the stored span; EpisodeChange: how far the
//   new offset was pushed beyond w_0 - s_0; EpisodeDrop: s_min - s_effective.
struct StampEvent {
  StampEventType type;
  uint64_t seq;
  int64_t mono_ns;
  uint32_t episode;
  uint64_t frame;
  int64_t s_ns;
  int64_t value_ns;
  StampGuard guard = StampGuard::None;  // NonMono only
  uint32_t publisher_id = 0;            // guard == Publisher only
};

struct StampLookup {
  int64_t stamp_ns;
  uint64_t k;
};

// Not thread safe: the caller serializes access (one update per tick).
class StampClock {
public:
  StampClock(StampClockConfig config, uint64_t run_id)
      : _cfg(std::move(config)), _run_id(run_id) {
    using stamp_clock_detail::ClampCfg;
    _cfg.slew_ppm = std::max<int64_t>(0, std::min<int64_t>(_cfg.slew_ppm, 999'999));
    _cfg.step_ns = ClampCfg(_cfg.step_ns);
    _cfg.max_drift_ns = ClampCfg(_cfg.max_drift_ns);
    _cfg.deadband_ns = ClampCfg(_cfg.deadband_ns);
    _cfg.history_ns = ClampCfg(_cfg.history_ns);
    _cfg.back_ns = ClampCfg(_cfg.back_ns);
    _cfg.quantum_ns = ClampCfg(_cfg.quantum_ns);
  }

  // Called once per tick, right after simulation time advanced to s_ns.
  // Returns the interval of this tick (the latest one if the tick did not
  // advance and no interval was created).
  const StampInterval &OnTick(uint32_t episode, uint64_t frame, int64_t s_ns,
                              int64_t real_ns, int64_t mono_ns) {
    s_ns = stamp_clock_detail::ClampSim(s_ns);
    real_ns = stamp_clock_detail::ClampWall(real_ns);
    mono_ns = stamp_clock_detail::ClampWall(mono_ns);
    // 1. wall-clock health: real and monotonic clocks must advance alike.
    if (_have_prev) {
      const __int128 d128 = (static_cast<__int128>(real_ns) - _prev_real) -
                            (static_cast<__int128>(mono_ns) - _prev_mono);
      const int64_t d = stamp_clock_detail::Sat(d128);
      if (d > kWallJumpNs || d < -kWallJumpNs) {
        SetContext(episode, frame, s_ns, mono_ns);
        Emit(StampEventType::WallJump, d);
      }
    }
    _prev_real = real_ns;
    _prev_mono = mono_ns;
    _have_prev = true;
    SetContext(episode, frame, s_ns, mono_ns);

    // Episode change: judged by "a different episode than last time".
    if (_intervals.empty() || episode != _episode) {
      const bool first_ever = _intervals.empty() && !_had_episode;
      _episode = episode;
      _had_episode = true;
      _intervals.clear();
      _next_k = 0;
      const int64_t base = stamp_clock_detail::Sat(static_cast<__int128>(real_ns) - s_ns);
      int64_t o0 = base;
      if (!first_ever) {
        _s_min = stamp_clock_detail::Sat(static_cast<__int128>(s_ns) - _cfg.back_ns);
        _has_s_min = true;
        if (_have_published) {
          const __int128 want = static_cast<__int128>(_t_old) + _cfg.quantum_ns - _s_min;
          if (want > o0) o0 = stamp_clock_detail::Sat(want);
        }
        Emit(StampEventType::EpisodeChange,
             stamp_clock_detail::Sat(static_cast<__int128>(o0) - base));
      }
      Push(frame, s_ns, s_ns, o0, o0, /*unbounded=*/true);
      return _intervals.back();
    }

    const StampInterval &prev = _intervals.back();
    if (s_ns <= prev.s_hi) {
      Emit(StampEventType::TickNonAdvance,
           stamp_clock_detail::Sat(static_cast<__int128>(s_ns) - prev.s_hi));
      return prev;
    }

    // 2. error before correction.
    const __int128 ds = static_cast<__int128>(s_ns) - prev.s_hi;
    const __int128 e128 = static_cast<__int128>(s_ns) + prev.o_hi - real_ns;
    const int64_t e_before = stamp_clock_detail::Sat(e128);
    int64_t o_lo, o_hi;
    if (e_before > _cfg.max_drift_ns || e_before < -_cfg.max_drift_ns)
      Emit(StampEventType::Drift, e_before);
    if (e_before < -_cfg.step_ns) {
      // Jump forward only, at the head of the interval.
      const __int128 J128 = -e128;
      const int64_t J = stamp_clock_detail::Sat(J128);
      o_lo = stamp_clock_detail::Sat(static_cast<__int128>(prev.o_hi) + J128);
      o_hi = o_lo;
      Emit(StampEventType::Jump, J);
    } else {
      o_lo = prev.o_hi;
      int64_t delta = 0;
      const __int128 ae = e128 < 0 ? -e128 : e128;
      if (ae > _cfg.deadband_ns) {
        const __int128 limit = static_cast<__int128>(_cfg.slew_ppm) * ds / 1'000'000;
        const __int128 want = -e128;
        const __int128 d = want < -limit ? -limit : (want > limit ? limit : want);
        delta = stamp_clock_detail::Sat(d);
      }
      o_hi = stamp_clock_detail::Sat(static_cast<__int128>(o_lo) + delta);
    }
    Push(frame, prev.s_hi, s_ns, o_lo, o_hi, false);
    return _intervals.back();
  }

  // Maps s to a stamp using the stored intervals of the current episode.
  StampLookup Lookup(int64_t s_ns) {
    s_ns = stamp_clock_detail::ClampSim(s_ns);
    if (_intervals.empty()) return {s_ns, 0};
    const StampInterval &last = _intervals.back();
    if (s_ns > last.s_hi) {
      Emit(StampEventType::Extrapolated,
           stamp_clock_detail::Sat(static_cast<__int128>(s_ns) - last.s_hi));
      return {stamp_clock_detail::Sat(static_cast<__int128>(s_ns) + last.o_hi), last.k};
    }
    const StampInterval &first = _intervals.front();
    if (!first.lo_unbounded && s_ns <= first.s_lo) {
      Emit(StampEventType::HistoryMiss,
           stamp_clock_detail::Sat(static_cast<__int128>(first.s_lo) - s_ns));
      return {stamp_clock_detail::Sat(static_cast<__int128>(s_ns) + first.o_lo), first.k};
    }
    // First interval whose s_hi >= s_ns.
    auto it = std::lower_bound(
        _intervals.begin(), _intervals.end(), s_ns,
        [](const StampInterval &iv, int64_t s) { return iv.s_hi < s; });
    return {Eval(*it, s_ns), it->k};
  }

  // False when s_eff lies before s_min of the current episode (only set after
  // an episode change); such outputs must be dropped. Counts EpisodeDrop.
  bool Admit(int64_t s_eff_ns) {
    s_eff_ns = stamp_clock_detail::ClampSim(s_eff_ns);
    if (!_has_s_min || s_eff_ns >= _s_min) return true;
    Emit(StampEventType::EpisodeDrop,
         stamp_clock_detail::Sat(static_cast<__int128>(_s_min) - s_eff_ns));
    return false;
  }

  // Records a stamp that was actually emitted (keeps the maximum).
  void NotePublished(int64_t stamp_ns) {
    if (!_have_published || stamp_ns > _t_old) _t_old = stamp_ns;
    _have_published = true;
  }

  // Per-publisher monotonic guard: returns the stamp to publish.
  int64_t CheckMonotonic(uint32_t publisher_id, int64_t stamp_ns) {
    auto it = _last_stamp.find(publisher_id);
    if (it == _last_stamp.end()) {
      _last_stamp[publisher_id] = stamp_ns;
      return stamp_ns;
    }
    if (stamp_ns <= it->second) {
      Emit(StampEventType::NonMono,
           stamp_clock_detail::Sat(static_cast<__int128>(stamp_ns) - it->second));
      _events.back().guard = StampGuard::Publisher;
      _events.back().publisher_id = publisher_id;
      // +1 in 128 bit; saturates at INT64_MAX (still reported as NonMono).
      stamp_ns = stamp_clock_detail::Sat(static_cast<__int128>(it->second) + 1);
    }
    it->second = stamp_ns;
    return stamp_ns;
  }

  // Raises a NonMono event for a correction made by the caller's guard of
  // the frame stamp (value_ns = offending stamp - last stamp), in the context
  // of the latest tick.
  void ReportFrameNonMono(int64_t value_ns) {
    Emit(StampEventType::NonMono, value_ns);
    _events.back().guard = StampGuard::Frame;
  }

  std::vector<StampEvent> DrainEvents() {
    std::vector<StampEvent> out;
    out.swap(_events);
    return out;
  }

  // Read only: the kept intervals (the lookup history of the current
  // episode) after interval k of `episode`, oldest first; all of them when
  // `after` is false or `episode` is not the current one. Unlike
  // DrainNewIntervals it takes nothing away, so any number of readers can
  // follow the map with their own (after, episode, k).
  std::vector<StampInterval> KeptIntervalsAfter(bool after, uint32_t episode, uint64_t k) const {
    std::vector<StampInterval> out;
    for (const StampInterval &iv : _intervals) {
      if (after && iv.episode == episode && iv.k <= k) continue;
      out.push_back(iv);
    }
    return out;
  }

  std::vector<StampInterval> DrainNewIntervals() {
    std::vector<StampInterval> out;
    out.swap(_new_intervals);
    return out;
  }

private:
  static constexpr int64_t kWallJumpNs = 5'000'000;

  static int64_t Eval(const StampInterval &iv, int64_t s) {
    const __int128 base = static_cast<__int128>(s) + iv.o_lo;
    if (iv.lo_unbounded || iv.o_hi == iv.o_lo) return stamp_clock_detail::Sat(base);
    const __int128 num = (static_cast<__int128>(iv.o_hi) - iv.o_lo) *
                         (static_cast<__int128>(s) - iv.s_lo);
    const __int128 add = stamp_clock_detail::FloorDiv(
        num, static_cast<__int128>(iv.s_hi) - iv.s_lo);
    return stamp_clock_detail::Sat(base + add);
  }

  void SetContext(uint32_t episode, uint64_t frame, int64_t s_ns, int64_t mono_ns) {
    _ctx_episode = episode;
    _ctx_frame = frame;
    _ctx_s = s_ns;
    _ctx_mono = mono_ns;
  }

  void Emit(StampEventType type, int64_t value) {
    _events.push_back({type, ++_seq, _ctx_mono, _ctx_episode, _ctx_frame, _ctx_s, value});
  }

  void Push(uint64_t frame, int64_t s_lo, int64_t s_hi, int64_t o_lo, int64_t o_hi,
            bool unbounded) {
    StampInterval iv{_run_id, _episode, _next_k++, frame, s_lo, s_hi, o_lo, o_hi, unbounded};
    _intervals.push_back(iv);
    _new_intervals.push_back(iv);
    // Keep at least history_ns of simulation time (and always one interval).
    while (_intervals.size() > 1 && static_cast<__int128>(_intervals[1].s_lo) <
               static_cast<__int128>(s_hi) - _cfg.history_ns)
      _intervals.pop_front();
  }

  StampClockConfig _cfg;
  uint64_t _run_id;
  std::deque<StampInterval> _intervals;
  std::vector<StampInterval> _new_intervals;
  std::vector<StampEvent> _events;
  std::map<uint32_t, int64_t> _last_stamp;
  uint64_t _seq = 0;
  uint64_t _next_k = 0;
  uint32_t _episode = 0;
  bool _had_episode = false;
  bool _have_prev = false;
  int64_t _prev_real = 0, _prev_mono = 0;
  bool _have_published = false;
  int64_t _t_old = 0;
  bool _has_s_min = false;
  int64_t _s_min = 0;
  uint32_t _ctx_episode = 0;
  uint64_t _ctx_frame = 0;
  int64_t _ctx_s = 0, _ctx_mono = 0;
};

} // namespace ros2
} // namespace carla
