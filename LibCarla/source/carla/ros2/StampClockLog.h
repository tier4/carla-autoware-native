// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Writes the StampClock records to a directory: events.log, ticks.log,
// captures.log and final. Every line is a sequence of space separated
// key=value pairs and carries run_id=. String values never contain white space
// (it is replaced by '_').
//
// Header only. Not thread safe: all calls must come from one thread.
// I/O failures never throw: after the first failure every write is ignored,
// ok() is false and error() holds the reason of the first failure.

#pragma once

#include "carla/ros2/StampClock.h"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

namespace carla {
namespace ros2 {

struct CaptureRecord {
  uint32_t episode = 0;
  std::string lidar;
  uint64_t capture_id = 0;
  uint64_t frame = 0;
  int64_t t_base_ns = 0, r_lo_ns = 0, r_hi_ns = 0, o_c_ns = 0;
  uint64_t k = 0;
};

struct FinalRecord {
  uint64_t run_id = 0;
  uint64_t last_event_seq = 0;
  std::map<std::string, uint64_t> counts;  // per event type name
  uint64_t ticks = 0;
  uint64_t last_tick_seq = 0;
  uint64_t last_frame = 0;
  int64_t last_s_ns = 0;
  int64_t last_tick_mono_ns = 0;
  std::map<std::string, uint64_t> captures_per_lidar;
};

inline const char *StampEventTypeName(StampEventType t) {
  switch (t) {
    case StampEventType::Jump: return "jump";
    case StampEventType::Drift: return "drift";
    case StampEventType::WallJump: return "wall_jump";
    case StampEventType::NonMono: return "non_mono";
    case StampEventType::TickNonAdvance: return "tick_non_advance";
    case StampEventType::HistoryMiss: return "history_miss";
    case StampEventType::Extrapolated: return "extrapolated";
    case StampEventType::EpisodeChange: return "episode_change";
    case StampEventType::EpisodeDrop: return "episode_drop";
  }
  return "unknown";
}

class StampClockLog {
public:
  StampClockLog() = default;
  StampClockLog(const StampClockLog &) = delete;
  StampClockLog &operator=(const StampClockLog &) = delete;
  ~StampClockLog() {
    Close(&_events);
    Close(&_ticks);
    Close(&_captures);
  }

  // Creates the three streaming files in `dir` (which must exist). Fails, and
  // leaves everything untouched, if any of the four files already exists.
  bool Open(const std::string &dir, uint64_t run_id) {
    if (!_ok) return false;
    if (_events || _ticks || _captures) return Fail("log already open");
    _dir = dir;
    _run_id = run_id;
    for (const char *name : {"events.log", "ticks.log", "captures.log", "final"}) {
      const std::string path = Path(name);
      if (std::FILE *f = std::fopen(path.c_str(), "r")) {
        std::fclose(f);
        return Fail("refusing to overwrite existing file: " + path);
      }
    }
    if (!Create("events.log", &_events) || !Create("ticks.log", &_ticks) ||
        !Create("captures.log", &_captures)) {
      Close(&_events);
      Close(&_ticks);
      Close(&_captures);
      return false;
    }
    return true;
  }

  // Flushed immediately.
  void WriteEvent(const StampEvent &e) {
    if (!_ok || !_events) return;
    Print(_events, "event=%s run_id=%llu episode=%u seq=%llu mono_ns=%lld frame=%llu "
                   "s_ns=%lld value_ns=%lld\n",
          StampEventTypeName(e.type), U(_run_id), e.episode, U(e.seq), S(e.mono_ns),
          U(e.frame), S(e.s_ns), S(e.value_ns));
    Flush(_events);
  }

  void WriteTick(uint64_t seq, uint32_t episode, int64_t mono_ns, int64_t real_ns,
                 int64_t s_ns, uint64_t frame, const StampInterval &iv) {
    if (!_ok || !_ticks) return;
    Print(_ticks, "run_id=%llu seq=%llu episode=%u mono_ns=%lld real_ns=%lld s_ns=%lld "
                  "frame=%llu k=%llu o_lo=%lld o_hi=%lld s_lo=%lld s_hi=%lld unbounded=%d\n",
          U(_run_id), U(seq), episode, S(mono_ns), S(real_ns), S(s_ns), U(frame), U(iv.k),
          S(iv.o_lo), S(iv.o_hi), S(iv.s_lo), S(iv.s_hi), iv.lo_unbounded ? 1 : 0);
  }

  void WriteCapture(const CaptureRecord &c) {
    if (!_ok || !_captures) return;
    Print(_captures, "run_id=%llu episode=%u lidar=%s capture_id=%llu frame=%llu "
                     "t_base_ns=%lld r_lo_ns=%lld r_hi_ns=%lld o_c_ns=%lld k=%llu\n",
          U(_run_id), c.episode, Token(c.lidar).c_str(), U(c.capture_id), U(c.frame),
          S(c.t_base_ns), S(c.r_lo_ns), S(c.r_hi_ns), S(c.o_c_ns), U(c.k));
  }

  // Flushes and closes the streaming files, then writes `final` (one line).
  // Call once at the end; an existing `final` makes it fail.
  void WriteFinal(const FinalRecord &f) {
    if (!_ok || !_events) return;
    Flush(_events);
    Flush(_ticks);
    Flush(_captures);
    Close(&_events);
    Close(&_ticks);
    Close(&_captures);
    if (!_ok) return;
    std::string line = "run_id=" + std::to_string(f.run_id) +
                       " last_event_seq=" + std::to_string(f.last_event_seq) +
                       " ticks=" + std::to_string(f.ticks) +
                       " last_tick_seq=" + std::to_string(f.last_tick_seq) +
                       " last_frame=" + std::to_string(f.last_frame) +
                       " last_s_ns=" + std::to_string(f.last_s_ns) +
                       " last_tick_mono_ns=" + std::to_string(f.last_tick_mono_ns);
    for (const auto &kv : f.counts)
      line += " count_" + Token(kv.first) + "=" + std::to_string(kv.second);
    for (const auto &kv : f.captures_per_lidar)
      line += " captures_" + Token(kv.first) + "=" + std::to_string(kv.second);
    line += "\n";
    std::FILE *out = nullptr;
    if (!Create("final", &out)) return;
    if (std::fputs(line.c_str(), out) < 0) FailErrno("write failed: " + Path("final"));
    Close(&out);
  }

  bool ok() const { return _ok; }
  std::string error() const { return _error; }

private:
  static unsigned long long U(uint64_t v) { return static_cast<unsigned long long>(v); }
  static long long S(int64_t v) { return static_cast<long long>(v); }

  std::string Path(const char *name) const { return _dir + "/" + name; }

  // White space and '=' would break the key=value format.
  static std::string Token(const std::string &s) {
    if (s.empty()) return "_";
    std::string out = s;
    for (char &c : out)
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '=') c = '_';
    return out;
  }

  bool Fail(const std::string &msg) {
    if (_ok) {
      _ok = false;
      _error = msg;
    }
    return false;
  }

  bool FailErrno(const std::string &msg) {
    return Fail(msg + ": " + std::strerror(errno));
  }

  bool Create(const char *name, std::FILE **out) {
    const std::string path = Path(name);
    *out = std::fopen(path.c_str(), "wx");  // exclusive: never mixes with an older run
    if (!*out) return FailErrno("cannot create " + path);
    return true;
  }

  template <typename... Args>
  void Print(std::FILE *f, const char *fmt, Args... args) {
    if (std::fprintf(f, fmt, args...) < 0) FailErrno("write failed");
  }

  void Flush(std::FILE *f) {
    if (f && std::fflush(f) != 0) FailErrno("flush failed");
  }

  void Close(std::FILE **f) {
    if (*f && std::fclose(*f) != 0) FailErrno("close failed");
    *f = nullptr;
  }

  std::FILE *_events = nullptr;
  std::FILE *_ticks = nullptr;
  std::FILE *_captures = nullptr;
  std::string _dir;
  uint64_t _run_id = 0;
  bool _ok = true;
  std::string _error;
};

} // namespace ros2
} // namespace carla
