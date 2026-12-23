// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// The StampClock of one simulator run in wall mode (-ros2-stamp-clock=wall),
// together with its records (StampClockLog). It exists only in wall mode; in
// the default sim mode no instance is created and every output keeps its
// simulation-time stamp.
//
// Users:
//   - the episode, once per tick right after simulation time advanced to s_k
//     (OnTick), before anything of frame k is output;
//   - the native ROS 2 outputs (IMU samples: ImuStampNs, then NotePublished
//     once a sample was actually sent);
//   - other output paths (e.g. the LiDAR UDP packets) through WithClock and
//     WriteCapture;
//   - consumers of the stamp map itself (e.g. raw sink libraries): each one
//     registered with AddMapConsumer is handed the new intervals on every
//     tick, from OnTick, whatever its own output rate (TakeMapIntervals is
//     the same with a cursor the caller keeps and polls).
// All calls are serialized by one mutex. Events raised by the clock are
// written to events.log right after the call that raised them.
//
// Failures never throw. A log write failure is kept (TakeLogError reports it
// once) and the final record is then not written. A condition the run cannot
// honour (an unsupported output in wall mode, a stamp outside the ROS time
// range, a tick longer than supported) is fatal: the first one is kept, the
// fatal handler (if set) is called at once, outside the lock, from the thread
// that raised it, and the final record is never written.

#pragma once

#include "carla/ros2/Ros2StampNs.h"
#include "carla/ros2/StampClock.h"
#include "carla/ros2/StampClockLog.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace carla {
namespace ros2 {

/// A run id that is very unlikely to repeat (random bits mixed with the wall
/// clock); never 0, which the start line uses for "no run" (sim mode).
inline uint64_t NewStampRunId() {
  std::random_device rd;
  uint64_t v = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd());
  v ^= static_cast<uint64_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  static std::mutex m;
  static uint64_t last = 0;
  std::lock_guard<std::mutex> lock(m);
  if (v == 0 || v == last) v = last + 1;
  if (v == 0) v = 1;
  last = v;
  return v;
}

class StampClockRuntime {
public:
  /// Count key (in final) of the frame stamps held at the previous frame
  /// stamp + 1 ns. The frame stamp (/clock and every frame-synchronous
  /// output) has its own guard here, apart from the per-publisher guard of
  /// the StampClock (keyed by stream id). Every correction is also written
  /// as a nonmono event with guard=frame (so count_nonmono includes these;
  /// this key counts the frame guard's share). Within an episode P is
  /// strictly increasing over advancing ticks, so the guard acts on a tick
  /// that does not advance and on the first ticks after such a stall that
  /// have not yet passed the stamp handed out. It starts afresh at every episode
  /// change: across episodes the order is kept by the episode lower bound
  /// (the new episode starts strictly after every stamp actually sent); a
  /// guard over the episodes would move the first frame stamp away from
  /// P(s_0) whenever nothing of the old episode was sent.
  static constexpr const char *kFrameNonMonoKey = "frame_nonmono";

  /// Count key (in final) of the outputs that were prepared but dropped when
  /// their output stopped (a paced IMU queue at an episode change, a sensor
  /// destroyed, or the end of the run).
  static constexpr const char *kPendingDroppedKey = "episode_pending_dropped";

  /// Count key (in final) of the LiDAR captures that were given a capture_id
  /// but whose output failed (no captures.log line; the id is a gap).
  static constexpr const char *kCaptureFailedKey = "capture_failed";

  using FatalHandler = std::function<void(const std::string &)>;
  using FinishHook = std::function<void()>;

  StampClockRuntime(StampClockConfig config, uint64_t run_id)
      : _config(config), _clock(std::move(config), run_id), _run_id(run_id) {
    // Every count key appears in final, also with a count of 0.
    for (StampEventType t : {StampEventType::Jump, StampEventType::Drift,
                             StampEventType::WallJump, StampEventType::NonMono,
                             StampEventType::TickNonAdvance, StampEventType::HistoryMiss,
                             StampEventType::Extrapolated, StampEventType::EpisodeChange,
                             StampEventType::EpisodeDrop}) {
      _counts[StampEventTypeName(t)] = 0;
    }
    _counts[kPendingDroppedKey] = 0;
    _counts[kFrameNonMonoKey] = 0;
    _counts[kCaptureFailedKey] = 0;
  }

  /// Runs the finish hook if Finish never did (see SetFinishHook).
  ~StampClockRuntime() {
    FinishHook hook;
    {
      std::lock_guard<std::mutex> lock(_mutex);
      hook.swap(_finish_hook);
    }
    if (hook) hook();
  }

  StampClockRuntime(const StampClockRuntime &) = delete;
  StampClockRuntime &operator=(const StampClockRuntime &) = delete;

  uint64_t run_id() const { return _run_id; }
  const StampClockConfig &config() const { return _config; }

  /// Called once with the reason of the first fatal error. Set it before the
  /// run starts; it may be called from any thread that raises the error.
  void SetFatalHandler(FatalHandler handler) {
    std::lock_guard<std::mutex> lock(_mutex);
    _fatal_handler = std::move(handler);
  }

  /// One hook (nullptr clears it) that runs once, outside the lock, at the
  /// start of Finish, or on destruction if Finish never ran. An output with
  /// records still in flight (e.g. LiDAR captures whose packets are sent
  /// asynchronously) writes them there and stops using this object.
  void SetFinishHook(FinishHook hook) {
    std::lock_guard<std::mutex> lock(_mutex);
    _finish_hook = std::move(hook);
  }

  /// The next capture_id of `lidar` in this run: 1, 2, 3, ... Taking an id
  /// uses it up; a capture that then fails leaves a gap in captures.log
  /// (and is counted with CountCaptureFailed).
  uint64_t NextCaptureId(const std::string &lidar) {
    std::lock_guard<std::mutex> lock(_mutex);
    return ++_capture_ids[lidar];
  }

  /// The UDP sequence number of the first packet of the next capture of
  /// `lidar` (a destination) in this run, which takes the next `packets`
  /// numbers: 1, then continuing, modulo 2^32. One numbering per destination
  /// for the whole run, whatever node sends there; numbers taken by a capture
  /// that then fails are not given again.
  uint32_t TakeUdpSequence(const std::string &lidar, uint32_t packets) {
    std::lock_guard<std::mutex> lock(_mutex);
    auto it = _udp_sequences.try_emplace(lidar, 1u).first;
    const uint32_t first = it->second;
    it->second = static_cast<uint32_t>(first + packets);
    return first;
  }

  /// Counts a capture whose output failed after it took its capture_id.
  void CountCaptureFailed() {
    std::lock_guard<std::mutex> lock(_mutex);
    ++_counts[kCaptureFailedKey];
  }

  /// Creates the log directory if needed and opens the records. False (with
  /// the reason) if the directory cannot be created or holds records already.
  bool Start(std::string *error) {
    std::lock_guard<std::mutex> lock(_mutex);
    std::error_code ec;
    std::filesystem::create_directories(_config.log_dir, ec);
    if (ec) {
      if (error) *error = "cannot create " + _config.log_dir + ": " + ec.message();
      return false;
    }
    if (!_log.Open(_config.log_dir, _run_id)) {
      if (error) *error = _log.error();
      return false;
    }
    _started = true;
    return true;
  }

  /// Once per tick, right after simulation time advanced to s_ns (int64 ns).
  /// Reads the wall (CLOCK_REALTIME) and monotonic clocks. Returns the stamp
  /// of every frame-synchronous output of this frame (e.g. /clock): P(s_ns),
  /// held strictly increasing over the frames. nullopt on a fatal error (the
  /// frame must then output nothing).
  std::optional<int64_t> OnTick(uint32_t episode, uint64_t frame, int64_t s_ns,
                                bool bounded_samples = false) {
    const int64_t real_ns = static_cast<int64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    const int64_t mono_ns = static_cast<int64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    return OnTickAt(episode, frame, s_ns, real_ns, mono_ns, bounded_samples);
  }

  /// OnTick with given clock readings (tests).
  std::optional<int64_t> OnTickAt(uint32_t episode, uint64_t frame, int64_t s_ns,
                                  int64_t real_ns, int64_t mono_ns,
                                  bool bounded_samples = false) {
    std::unique_lock<std::mutex> lock(_mutex);
    if (!_fatal.empty()) return std::nullopt;
    // Stock sensors can point back one whole tick. An independent solver may
    // advance during a long render stall. That host bounds sample age at
    // the source instead, and still records the actual frame interval.
    const bool same_episode = _have_tick && episode == _tick_episode;
    const int64_t prev_s_ns = same_episode ? _frame_s_ns : 0;
    const bool too_long = !bounded_samples && static_cast<__int128>(s_ns) - prev_s_ns > kStampMaxTickNs;
    const StampInterval iv = _clock.OnTick(episode, frame, s_ns, real_ns, mono_ns);
    // The interval of this tick is written below. The consumers of the map
    // read it from the StampClock's kept intervals (KeptIntervalsAfter).
    _clock.DrainNewIntervals();
    ++_ticks;
    _log.WriteTick(_ticks, episode, mono_ns, real_ns, s_ns, frame, iv);
    _last_frame = frame;
    _last_s_ns = s_ns;
    _last_tick_mono_ns = mono_ns;
    _frame_s_ns = s_ns;
    _have_tick = true;
    _tick_episode = episode;
    int64_t stamp = _clock.Lookup(s_ns).stamp_ns;
    // A tick that does not advance must not move the frame stamp back.
    // Each correction is also a nonmono event (guard=frame in events.log,
    // counted in count_nonmono): the recovery tick after a stall advances
    // (no tick_nonadvance) and may still be corrected.
    if (same_episode && _have_last_frame_out && stamp <= _last_frame_out) {
      _clock.ReportFrameNonMono(
          stamp_clock_detail::Sat(static_cast<__int128>(stamp) - _last_frame_out));
      stamp = stamp_clock_detail::Sat(static_cast<__int128>(_last_frame_out) + 1);
      ++_counts[kFrameNonMonoKey];
    }
    _last_frame_out = stamp;
    _have_last_frame_out = true;
    DrainLocked();
    _frame_stamp_valid = false;
    RosStamp unused;
    if (too_long) {
      return FailLocked(lock, "tick of " + std::to_string(s_ns - prev_s_ns) +
                                  " ns exceeds the supported tick length of " +
                                  std::to_string(kStampMaxTickNs) + " ns");
    }
    if (!SplitStampNs(stamp, &unused)) {
      return FailLocked(lock, "stamp " + std::to_string(stamp) +
                                  " ns is outside the ROS time range (int32 seconds)");
    }
    _frame_stamp = stamp;
    _frame_stamp_valid = true;
    _frame_stamp_noted = false;
    lock.unlock();
    // Every registered consumer gets this tick's interval now, before any
    // output of the frame (see AddMapConsumer).
    DeliverMap();
    if (HasFatal()) return std::nullopt;
    return stamp;
  }

  /// Records the stamp of the latest frame as sent, once per frame: called
  /// when any frame-synchronous output of the frame (/clock, GNSS, vehicle
  /// status, their transforms, ...) actually went out.
  void NoteFrameSent() {
    std::lock_guard<std::mutex> lock(_mutex);
    if (!_frame_stamp_valid || _frame_stamp_noted) return;
    _clock.NotePublished(_frame_stamp);
    _frame_stamp_noted = true;
  }

  /// Simulation time (ns) of the latest tick.
  int64_t FrameSimNs() const {
    std::lock_guard<std::mutex> lock(_mutex);
    return _frame_s_ns;
  }

  /// Frame number of the latest tick (as given to OnTick).
  uint64_t FrameNumber() const {
    std::lock_guard<std::mutex> lock(_mutex);
    return _last_frame;
  }

  /// Stamp of an IMU sample taken lag_ns before the latest tick, for the
  /// publisher `publisher_id`: P(s_k - lag), held strictly increasing per
  /// publisher. nullopt when the sample must not be output: it lies before
  /// the lower bound of a new episode (counted as episode_drop), or the run
  /// failed (fatal). Call NotePublished once the sample was actually sent.
  std::optional<int64_t> ImuStampNs(uint32_t publisher_id, int64_t lag_ns) {
    std::unique_lock<std::mutex> lock(_mutex);
    if (!_fatal.empty()) return std::nullopt;
    const int64_t s_eff = stamp_clock_detail::Sat(static_cast<__int128>(_frame_s_ns) - lag_ns);
    if (!_clock.Admit(s_eff)) {
      DrainLocked();
      return std::nullopt;
    }
    int64_t stamp = ImuSampleStampNs(&_clock, _frame_s_ns, lag_ns);
    stamp = _clock.CheckMonotonic(publisher_id, stamp);
    DrainLocked();
    RosStamp unused;
    if (!SplitStampNs(stamp, &unused)) {
      return FailLocked(lock, "IMU stamp " + std::to_string(stamp) +
                                  " ns is outside the ROS time range (int32 seconds)");
    }
    return stamp;
  }

  /// Records a stamp that was actually sent (the episode change starts the
  /// next episode strictly after the largest one).
  void NotePublished(int64_t stamp_ns) {
    std::lock_guard<std::mutex> lock(_mutex);
    _clock.NotePublished(stamp_ns);
  }

  /// Counts outputs that were prepared but dropped when their output stopped.
  void AddPendingDropped(uint64_t count) {
    std::lock_guard<std::mutex> lock(_mutex);
    _counts[kPendingDroppedKey] += count;
  }

  /// Runs f(StampClock &) under the lock and writes the events it raised.
  /// For output paths that need Lookup, Admit, NotePublished or
  /// CheckMonotonic (e.g. the LiDAR capture offset). f must not call back into
  /// this object.
  template <typename F>
  decltype(auto) WithClock(F &&f) {
    std::lock_guard<std::mutex> lock(_mutex);
    struct DrainOnExit {
      StampClockRuntime *self;
      ~DrainOnExit() { self->DrainLocked(); }
    } drain{this};
    return f(_clock);
  }

  /// Where one consumer of the stamp map stands: the last interval it was
  /// given. A new cursor has been given nothing.
  struct MapCursor {
    bool started = false;
    uint32_t episode = 0;
    uint64_t k = 0;
  };

  /// The intervals `cursor` was not given yet, oldest first, read from the
  /// StampClock's kept intervals (the current episode, the last history_ns
  /// of simulation time); the cursor moves past them. A cursor that was
  /// given nothing gets every kept interval. A cursor whose next interval is
  /// no longer kept (it was not polled for longer than the history, or not
  /// across the start of a new episode) is a fatal error: false, nothing is
  /// handed out and the cursor stays.
  bool TakeMapIntervals(MapCursor *cursor, std::vector<StampInterval> *out) {
    if (out != nullptr) out->clear();
    if (cursor == nullptr || out == nullptr) return false;
    std::unique_lock<std::mutex> lock(_mutex);
    std::string reason;
    if (!CollectMapLocked(*cursor, out, &reason)) {
      out->clear();
      FailLocked(lock, reason);
      return false;
    }
    AdvanceCursor(cursor, *out);
    return true;
  }

  /// What a map consumer did with the intervals it was handed.
  enum class MapDelivery {
    Taken,     ///< it holds them now
    Rejected,  ///< a fatal error (the reason is set)
    Gone       ///< the consumer stopped: it is removed and not called again
  };

  /// Called with the intervals a consumer has not had yet (never empty),
  /// oldest first. It must not call back into this object.
  using MapConsumer =
      std::function<MapDelivery(const std::vector<StampInterval> &, std::string *reason)>;

  /// Registers a consumer of the map (e.g. the hand-over to a raw sink) and
  /// hands it the kept intervals at once. From then on OnTick hands it each
  /// new interval right after the tick, so its intervals never depend on
  /// how often its owner runs. False (with the reason; the consumer is not
  /// kept) if it rejected them (a fatal error) or the run failed already.
  /// Use from the thread that calls OnTick; a consumer that stops returns
  /// Gone on its next call.
  bool AddMapConsumer(MapConsumer consumer, std::string *error) {
    std::lock_guard<std::mutex> delivery(_delivery_mutex);
    if (HasFatal()) {
      if (error) *error = "the run failed already";
      return false;
    }
    _consumers.push_back({std::move(consumer), MapCursor{}});
    std::string reason;
    if (DeliverToLocked(_consumers.back(), &reason) == MapDelivery::Rejected) {
      _consumers.pop_back();
      if (error) *error = reason;
      return false;
    }
    if (_consumers.back().gone) _consumers.pop_back();
    return true;
  }

  /// Number of registered map consumers (tests).
  size_t MapConsumerCount() const {
    std::lock_guard<std::mutex> delivery(_delivery_mutex);
    return _consumers.size();
  }

  /// Writes one captures.log line and counts it for its LiDAR in final.
  void WriteCapture(const CaptureRecord &record) {
    std::lock_guard<std::mutex> lock(_mutex);
    _log.WriteCapture(record);
    if (_log.ok()) ++_captures[record.lidar];
    NoteLogLocked();
  }

  /// Records a fatal error (the first one is kept) and calls the fatal
  /// handler for the first one.
  void RaiseFatal(const std::string &reason) {
    std::unique_lock<std::mutex> lock(_mutex);
    FailLocked(lock, reason);
  }

  /// True once, with the reason, after the first fatal error.
  bool TakeFatal(std::string *reason) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_fatal.empty() || _fatal_taken) return false;
    _fatal_taken = true;
    if (reason) *reason = _fatal;
    return true;
  }

  bool HasFatal() const {
    std::lock_guard<std::mutex> lock(_mutex);
    return !_fatal.empty();
  }

  /// True once, with the reason, after the first log write failure.
  bool TakeLogError(std::string *reason) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_log_error.empty() || _log_error_taken) return false;
    _log_error_taken = true;
    if (reason) *reason = _log_error;
    return true;
  }

  /// Writes the final record (once). False, with the reason, if the run
  /// failed (fatal), the log failed at any time, was never started, or final
  /// was written already; no final is left behind then.
  bool Finish(std::string *error) {
    FinishHook hook;
    {
      std::lock_guard<std::mutex> lock(_mutex);
      hook.swap(_finish_hook);
    }
    if (hook) hook();
    std::lock_guard<std::mutex> lock(_mutex);
    if (_finished) {
      if (error) *error = "final already written";
      return false;
    }
    _finished = true;
    if (!_fatal.empty()) {
      if (error) *error = "run failed: " + _fatal;
      return false;
    }
    if (!_started) {
      if (error) *error = "log not started";
      return false;
    }
    DrainLocked();
    FinalRecord f;
    f.run_id = _run_id;
    f.last_event_seq = _last_event_seq;
    f.counts = _counts;
    f.ticks = _ticks;
    f.last_tick_seq = _ticks;
    f.last_frame = _last_frame;
    f.last_s_ns = _last_s_ns;
    f.last_tick_mono_ns = _last_tick_mono_ns;
    f.captures_per_lidar = _captures;
    _log.WriteFinal(f);
    NoteLogLocked();
    if (!_log.ok()) {
      if (error) *error = _log.error();
      return false;
    }
    return true;
  }

private:
  // Keeps the first fatal reason; for that first one, unlocks and calls the
  // handler. Always returns nullopt (for the callers' convenience).
  std::nullopt_t FailLocked(std::unique_lock<std::mutex> &lock, const std::string &reason) {
    if (!_fatal.empty()) return std::nullopt;
    _fatal = reason.empty() ? std::string("unspecified") : reason;
    FatalHandler handler = _fatal_handler;
    const std::string copy = _fatal;
    lock.unlock();
    if (handler) handler(copy);
    return std::nullopt;
  }

  void DrainLocked() {
    for (const StampEvent &e : _clock.DrainEvents()) {
      _log.WriteEvent(e);
      ++_counts[StampEventTypeName(e.type)];
      if (e.seq > _last_event_seq) _last_event_seq = e.seq;
    }
    NoteLogLocked();
  }

  // The kept intervals after `cursor`; false (with the reason) when the
  // next interval the cursor needs is no longer kept.
  bool CollectMapLocked(const MapCursor &cursor, std::vector<StampInterval> *out,
                        std::string *reason) const {
    *out = _clock.KeptIntervalsAfter(cursor.started, cursor.episode, cursor.k);
    if (!cursor.started || out->empty()) return true;
    const StampInterval &first = out->front();
    const bool same_episode = first.episode == cursor.episode;
    const uint64_t want = same_episode ? cursor.k + 1 : 0;
    if (first.k == want) return true;
    if (reason) {
      *reason = "a stamp map consumer missed intervals: it needs episode " +
                std::to_string(same_episode ? cursor.episode : first.episode) + " k " +
                std::to_string(want) + ", the oldest kept is k " + std::to_string(first.k);
    }
    return false;
  }

  static void AdvanceCursor(MapCursor *cursor, const std::vector<StampInterval> &given) {
    if (given.empty()) return;
    cursor->started = true;
    cursor->episode = given.back().episode;
    cursor->k = given.back().k;
  }

  struct MapConsumerEntry {
    MapConsumer consumer;
    MapCursor cursor;
    bool gone = false;
  };

  // Hands one consumer its new intervals (outside _mutex). Caller holds
  // _delivery_mutex. A rejection or a missed interval raises the fatal error.
  MapDelivery DeliverToLocked(MapConsumerEntry &entry, std::string *reason) {
    std::vector<StampInterval> intervals;
    {
      std::unique_lock<std::mutex> lock(_mutex);
      if (!_fatal.empty()) return MapDelivery::Gone;
      if (!CollectMapLocked(entry.cursor, &intervals, reason)) {
        FailLocked(lock, *reason);
        return MapDelivery::Rejected;
      }
    }
    if (intervals.empty()) return MapDelivery::Taken;
    std::string why;
    const MapDelivery result = entry.consumer(intervals, &why);
    if (result == MapDelivery::Taken) {
      AdvanceCursor(&entry.cursor, intervals);
    } else if (result == MapDelivery::Gone) {
      entry.gone = true;
    } else {
      *reason = why.empty() ? std::string("a stamp map consumer rejected the intervals") : why;
      RaiseFatal(*reason);
    }
    return result;
  }

  // Hands every registered consumer its new intervals; drops the consumers
  // that are gone or failed.
  void DeliverMap() {
    std::lock_guard<std::mutex> delivery(_delivery_mutex);
    for (MapConsumerEntry &entry : _consumers) {
      if (entry.gone) continue;
      std::string reason;
      if (DeliverToLocked(entry, &reason) == MapDelivery::Rejected) entry.gone = true;
      if (HasFatal()) break;
    }
    _consumers.erase(std::remove_if(_consumers.begin(), _consumers.end(),
                                    [](const MapConsumerEntry &e) { return e.gone; }),
                     _consumers.end());
  }

  void NoteLogLocked() {
    if (!_log.ok() && _log_error.empty()) {
      _log_error = _log.error().empty() ? std::string("log write failed") : _log.error();
    }
  }

  mutable std::mutex _mutex;
  const StampClockConfig _config;
  StampClock _clock;
  StampClockLog _log;
  const uint64_t _run_id;
  FatalHandler _fatal_handler;
  FinishHook _finish_hook;
  std::map<std::string, uint64_t> _capture_ids;
  std::map<std::string, uint32_t> _udp_sequences;
  // Lock order: _delivery_mutex, then _mutex. The consumers are called
  // with _delivery_mutex held and _mutex free.
  mutable std::mutex _delivery_mutex;
  std::vector<MapConsumerEntry> _consumers;
  bool _started = false;
  bool _finished = false;
  bool _have_tick = false;
  uint32_t _tick_episode = 0;
  uint64_t _ticks = 0;
  uint64_t _last_frame = 0;
  int64_t _last_s_ns = 0;
  int64_t _last_tick_mono_ns = 0;
  int64_t _frame_s_ns = 0;
  int64_t _frame_stamp = 0;
  int64_t _last_frame_out = 0;
  bool _have_last_frame_out = false;
  bool _frame_stamp_valid = false;
  bool _frame_stamp_noted = false;
  uint64_t _last_event_seq = 0;
  std::map<std::string, uint64_t> _counts;
  std::map<std::string, uint64_t> _captures;
  std::string _fatal;
  bool _fatal_taken = false;
  std::string _log_error;
  bool _log_error_taken = false;
};

}  // namespace ros2
}  // namespace carla
