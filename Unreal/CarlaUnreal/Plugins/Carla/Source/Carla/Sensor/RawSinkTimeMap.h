// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Wall stamp mode (-ros2-stamp-clock=wall) for the raw sink libraries (the
// IMU and GNSS raw sinks): hands each sink the intervals of the run's stamp
// map through the library's optional export
//   int <prefix>_set_time_map_v1(void *sink, const carla_stamp_interval_v1 *, size_t n)
// (0 = taken). The sink's output does not depend on the map; it keeps it so
// that its records can be read against the simulator's stamps.
//
//   - Sim mode (no StampClock): nothing is looked up and nothing is handed
//     over; the sink works exactly as before.
//   - Wall mode: a library without the export is refused before its sink is
//     created (a fatal error of the run). Once the sink exists it is
//     registered with the run's StampClock (AddMapConsumer): it is handed the
//     kept intervals at once, and then every new interval right after each
//     world tick, before any output of the frame, however seldom its sensor
//     ticks (sensor_tick). Each sink has its own cursor, so every sink gets
//     every interval once, in order (k increasing within an episode, a new
//     episode from its interval 0), as the export expects. A rejected call,
//     or a sink that fell behind the kept intervals, is a fatal error.
//   - The sink is reached only through its RawSinkExit::FSink entry (Use):
//     nothing is handed over once the entry is being destroyed or the
//     outputs were stopped by a fatal error. Detach when the sensor stops it.
//
// Plain C++ on top of LibCarla (no engine calls), so that the logic is
// testable on its own. Include it between disable-ue4-macros and
// enable-ue4-macros, in builds with ROS 2 only. Use from the game thread
// (the thread that ticks the StampClock).

#pragma once

#include "Carla/Sensor/carla_stamp_map.h"
#include "Carla/Sensor/RawSinkExit.h"

#include <carla/ros2/StampClockRuntime.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace RawSinkTimeMap
{

using FSetTimeMapFn = int (*)(void *Sink, const carla_stamp_interval_v1 *Intervals, size_t N);

/// The C form of one interval of the stamp map.
inline carla_stamp_interval_v1 ToC(const carla::ros2::StampInterval &Iv)
{
  carla_stamp_interval_v1 Out{};
  Out.episode = Iv.episode;
  Out.k = Iv.k;
  Out.s_lo_ns = Iv.s_lo;
  Out.s_hi_ns = Iv.s_hi;
  Out.o_lo_ns = Iv.o_lo;
  Out.o_hi_ns = Iv.o_hi;
  Out.lo_unbounded = Iv.lo_unbounded ? 1u : 0u;
  return Out;
}

/// The stamp map hand-over of one sink.
class FFeed
{
public:
  FFeed() = default;
  FFeed(const FFeed &) = delete;
  FFeed &operator=(const FFeed &) = delete;
  ~FFeed() { Detach(); }

  /// Once, after the sink library was loaded and before its sink is
  /// created. Clock: the run's StampClock (nullptr in sim mode). Find(name)
  /// returns the library's export of that name, or nullptr.
  ///   - Sim mode: Find is never called, the feed stays inactive; true.
  ///   - Wall mode: looks up Symbol. Missing: raises the run's fatal error,
  ///     sets Error and returns false (the sink must not be created).
  template <typename FindExport>
  bool Start(carla::ros2::StampClockRuntime *Clock, const std::string &Who,
             const char *Symbol, FindExport &&Find, std::string *Error)
  {
    Detach();
    Fn = nullptr;
    if (Clock == nullptr)
    {
      return true;
    }
    Fn = reinterpret_cast<FSetTimeMapFn>(Find(Symbol));
    if (Fn == nullptr)
    {
      const std::string Reason = Who + ": the raw sink library has no " + Symbol +
                                 ", which -ros2-stamp-clock=wall requires";
      if (Error != nullptr) *Error = Reason;
      Clock->RaiseFatal(Reason);
      return false;
    }
    return true;
  }

  /// True in wall mode once Start found the export.
  bool IsActive() const { return Fn != nullptr; }

  /// Once the sink exists and is registered (wall mode; a no-op returning
  /// true otherwise): registers it with Clock and hands it the kept
  /// intervals now. False (with the reason) when the sink rejected them,
  /// which is a fatal error of the run: stop using the sink.
  bool Attach(carla::ros2::StampClockRuntime *Clock, std::shared_ptr<RawSinkExit::FSink> Sink,
              const std::string &Who, std::string *Error)
  {
    Detach();
    if (Fn == nullptr || Clock == nullptr || !Sink)
    {
      return true;
    }
    auto NewSlot = std::make_shared<FSlot>();
    NewSlot->Fn = Fn;
    NewSlot->Sink = std::move(Sink);
    NewSlot->Who = Who;
    Slot = NewSlot;
    if (!Clock->AddMapConsumer(
            [NewSlot](const std::vector<carla::ros2::StampInterval> &New, std::string *Reason)
            {
              return NewSlot->Deliver(New, Reason);
            },
            Error))
    {
      Slot.reset();
      Fn = nullptr;
      return false;
    }
    return true;
  }

  /// When the sensor stops the sink: it is never handed anything again (the
  /// StampClock drops the consumer on its next tick).
  void Detach()
  {
    if (Slot)
    {
      Slot->Sink.reset();
      Slot.reset();
    }
  }

private:
  // Shared with the StampClock's consumer; Sink is empty once detached.
  struct FSlot
  {
    FSetTimeMapFn Fn = nullptr;
    std::shared_ptr<RawSinkExit::FSink> Sink;
    std::string Who;
    std::vector<carla_stamp_interval_v1> Buffer;

    carla::ros2::StampClockRuntime::MapDelivery Deliver(
        const std::vector<carla::ros2::StampInterval> &New, std::string *Reason)
    {
      using Delivery = carla::ros2::StampClockRuntime::MapDelivery;
      if (!Sink || Fn == nullptr)
      {
        return Delivery::Gone;
      }
      Buffer.clear();
      Buffer.reserve(New.size());
      for (const carla::ros2::StampInterval &Iv : New)
      {
        Buffer.push_back(ToC(Iv));
      }
      int Rc = 0;
      if (!Sink->Use([&](void *Handle) { Rc = Fn(Handle, Buffer.data(), Buffer.size()); }))
      {
        Sink.reset();  // destroyed, or the outputs stopped: never again
        return Delivery::Gone;
      }
      if (Rc == 0)
      {
        return Delivery::Taken;
      }
      if (Reason != nullptr)
      {
        *Reason = Who + ": the raw sink rejected the stamp map (code " + std::to_string(Rc) +
                  ", episode " + std::to_string(Buffer.front().episode) + ", k " +
                  std::to_string(Buffer.front().k) + ".." + std::to_string(Buffer.back().k) + ")";
      }
      Sink.reset();  // never called again
      return Delivery::Rejected;
    }
  };

  FSetTimeMapFn Fn = nullptr;
  std::shared_ptr<FSlot> Slot;
};

}  // namespace RawSinkTimeMap
