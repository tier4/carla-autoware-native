// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Writes the StampClock records to a directory: events.log, ticks.log,
// captures.log and final. Every line is a sequence of space separated
// key=value pairs and carries run_id= (the one given to Open). Names (LiDAR
// names, event count keys) may contain only [A-Za-z0-9_.-] and must not be
// empty; anything else is an error and nothing is written for it.
// events, ticks and captures are flushed on every write so that a watcher can
// follow a running log; final is published atomically (temp file, then a
// link that never replaces an existing file).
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
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace carla {
namespace ros2 {

struct CaptureRecord {
  uint32_t episode = 0;
  std::string lidar;
  uint64_t capture_id = 0;
  uint64_t frame = 0;
  int64_t t_base_ns = 0, r_lo_ns = 0, r_hi_ns = 0, o_c_ns = 0;
  uint64_t k = 0;
  // UDP sequence numbers of the packets the capture sent: [udp_seq_first,
  // udp_seq_first + udp_seq_count) modulo 2^32. udp_seq_count >= 1.
  uint32_t udp_seq_first = 0;
  uint64_t udp_seq_count = 0;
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
    case StampEventType::NonMono: return "nonmono";
    case StampEventType::TickNonAdvance: return "tick_nonadvance";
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
  // leaves everything untouched, if any of the four entries already exists
  // (a dangling symbolic link counts as existing).
  bool Open(const std::string &dir, uint64_t run_id) {
    if (!_ok) return false;
    if (_events || _ticks || _captures) return Fail("log already open");
    _dir = dir;
    _run_id = run_id;
    namespace fsys = std::filesystem;
    for (const char *name : kFiles) {
      std::error_code ec;
      const auto st = fsys::symlink_status(Path(name), ec);
      if (!ec && st.type() != fsys::file_type::not_found)
        return Fail("refusing to overwrite existing file: " + Path(name));
    }
    std::vector<std::string> created;
    std::FILE **streams[] = {&_events, &_ticks, &_captures};
    const char *names[] = {"events.log", "ticks.log", "captures.log"};
    for (int i = 0; i < 3; ++i) {
      if (!Create(names[i], streams[i])) {
        // Close first (an open file cannot be removed everywhere), then remove
        // only what this call created.
        for (int j = 0; j < i; ++j) {
          std::fclose(*streams[j]);
          *streams[j] = nullptr;
        }
        for (const auto &c : created) {
          std::error_code ec;
          fsys::remove(c, ec);
          if (ec) _error += "; also cannot remove " + c + ": " + ec.message();
        }
        return false;
      }
      created.push_back(Path(names[i]));
    }
    return true;
  }

  // Flushed immediately. A nonmono event also names the guard that raised it:
  // " guard=frame", or " guard=publisher publisher_id=<id>".
  void WriteEvent(const StampEvent &e) {
    if (!_ok || !_events) return;
    Print(_events, "event=%s run_id=%llu episode=%u seq=%llu mono_ns=%lld frame=%llu "
                   "s_ns=%lld value_ns=%lld",
          StampEventTypeName(e.type), U(_run_id), e.episode, U(e.seq), S(e.mono_ns),
          U(e.frame), S(e.s_ns), S(e.value_ns));
    if (e.guard == StampGuard::Frame) {
      Print(_events, "%s", " guard=frame");
    } else if (e.guard == StampGuard::Publisher) {
      Print(_events, " guard=publisher publisher_id=%u", static_cast<unsigned>(e.publisher_id));
    }
    Print(_events, "%s", "\n");
    Flush(_events);
  }

  void WriteTick(uint64_t seq, uint32_t episode, int64_t mono_ns, int64_t real_ns,
                 int64_t s_ns, uint64_t frame, const StampInterval &iv) {
    if (!_ok || !_ticks) return;
    Print(_ticks, "run_id=%llu seq=%llu episode=%u mono_ns=%lld real_ns=%lld s_ns=%lld "
                  "frame=%llu k=%llu o_lo=%lld o_hi=%lld s_lo=%lld s_hi=%lld unbounded=%d\n",
          U(_run_id), U(seq), episode, S(mono_ns), S(real_ns), S(s_ns), U(frame), U(iv.k),
          S(iv.o_lo), S(iv.o_hi), S(iv.s_lo), S(iv.s_hi), iv.lo_unbounded ? 1 : 0);
    Flush(_ticks);
  }

  void WriteCapture(const CaptureRecord &c) {
    if (!_ok || !_captures) return;
    if (!ValidName(c.lidar)) {
      Fail("invalid lidar name (allowed: [A-Za-z0-9_.-], non-empty): " + c.lidar);
      return;
    }
    // A capture line names the packets it sent; a capture that sent none
    // (or is not known to have sent them) has no line.
    if (c.udp_seq_count == 0 || c.udp_seq_count > (uint64_t{1} << 32)) {
      Fail("invalid udp_seq_count " + std::to_string(c.udp_seq_count) + " of capture " +
           std::to_string(c.capture_id) + " of " + c.lidar + " (allowed: 1..2^32)");
      return;
    }
    Print(_captures, "run_id=%llu episode=%u lidar=%s capture_id=%llu frame=%llu "
                     "t_base_ns=%lld r_lo_ns=%lld r_hi_ns=%lld o_c_ns=%lld k=%llu "
                     "udp_seq_first=%u udp_seq_count=%llu\n",
          U(_run_id), c.episode, c.lidar.c_str(), U(c.capture_id), U(c.frame),
          S(c.t_base_ns), S(c.r_lo_ns), S(c.r_hi_ns), S(c.o_c_ns), U(c.k),
          static_cast<unsigned>(c.udp_seq_first), U(c.udp_seq_count));
    Flush(_captures);
  }

  // Flushes and closes the streaming files, then publishes `final` (one
  // line). Call once at the end. Fails if f.run_id differs from Open's, if a
  // key is invalid, or if `final` already exists; no final is left behind then.
  void WriteFinal(const FinalRecord &f) {
    if (!_ok || !_events) return;
    Flush(_events);
    Flush(_ticks);
    Flush(_captures);
    Close(&_events);
    Close(&_ticks);
    Close(&_captures);
    if (!_ok) return;
    if (f.run_id != _run_id) {
      Fail("final run_id " + std::to_string(f.run_id) + " differs from the opened run_id " +
           std::to_string(_run_id));
      return;
    }
    std::string line = "run_id=" + std::to_string(f.run_id) +
                       " last_event_seq=" + std::to_string(f.last_event_seq) +
                       " ticks=" + std::to_string(f.ticks) +
                       " last_tick_seq=" + std::to_string(f.last_tick_seq) +
                       " last_frame=" + std::to_string(f.last_frame) +
                       " last_s_ns=" + std::to_string(f.last_s_ns) +
                       " last_tick_mono_ns=" + std::to_string(f.last_tick_mono_ns);
    for (const auto &kv : f.counts) {
      if (!ValidName(kv.first)) {
        Fail("invalid count key: " + kv.first);
        return;
      }
      line += " count_" + kv.first + "=" + std::to_string(kv.second);
    }
    for (const auto &kv : f.captures_per_lidar) {
      if (!ValidName(kv.first)) {
        Fail("invalid lidar name: " + kv.first);
        return;
      }
      line += " captures_" + kv.first + "=" + std::to_string(kv.second);
    }
    line += "\n";
    Publish(line);
  }

  // Test seam: when the hook returns true the write of the temporary final
  // file is reported as failed. Production code never sets it.
  void SetFinalWriteFaultForTest(std::function<bool()> hook) { _final_fault = std::move(hook); }

  bool ok() const { return _ok; }
  std::string error() const { return _error; }

private:
  static unsigned long long U(uint64_t v) { return static_cast<unsigned long long>(v); }
  static long long S(int64_t v) { return static_cast<long long>(v); }

  std::string Path(const char *name) const { return _dir + "/" + name; }

  static bool ValidName(const std::string &s) {
    if (s.empty()) return false;
    for (char c : s) {
      const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                      (c >= '0' && c <= '9') || c == '_' || c == '.' || c == '-';
      if (!ok) return false;
    }
    return true;
  }

  // Writes `line` to a temporary file next to final, then links it to final
  // (link never replaces an existing file), then removes the temporary file.
  void Publish(const std::string &line) {
    namespace fsys = std::filesystem;
    const std::string tmp = Path("final.tmp");
    const std::string dst = Path("final");
    std::FILE *out = nullptr;
    if (!Create("final.tmp", &out)) return;
    bool good = std::fputs(line.c_str(), out) >= 0;
    if (_final_fault && _final_fault()) good = false;
    if (std::fflush(out) != 0) good = false;
    if (std::fclose(out) != 0) good = false;
    std::error_code ec;
    if (!good) {
      Fail("write failed: " + tmp);
      fsys::remove(tmp, ec);
      return;
    }
    fsys::create_hard_link(tmp, dst, ec);
    if (ec) {
      // No fallback that could replace an existing final: fail instead.
      Fail("cannot publish " + dst + ": " + ec.message());
      std::error_code ec2;
      fsys::remove(tmp, ec2);
      if (ec2) _error += "; also cannot remove " + tmp + ": " + ec2.message();
      return;
    }
    fsys::remove(tmp, ec);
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

  static constexpr const char *kFiles[] = {"events.log", "ticks.log", "captures.log", "final"};

  std::function<bool()> _final_fault;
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
