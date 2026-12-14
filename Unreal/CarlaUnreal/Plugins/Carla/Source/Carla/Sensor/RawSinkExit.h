// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// The raw sinks of the process (IMU and GNSS raw sink libraries) and what a
// fatal error does with them before the process exits.
//
// The registry is the only owner of a sink's destruction, from before the
// sink is created to after it is destroyed. A sensor reserves an entry
// (Reserve) before it creates its sink, then either activates it with the
// created sink (Activate) or abandons it (RemoveSink); from then on it hands
// the sink data only through FSink::Use and stops it only through
// RemoveSink. A fatal error calls FatalStop:
//   (a) every output stops at once, before anything else (even the error's
//       log lines): StopOutputs sets a flag, then waits, for a short bounded
//       time, until no output that passed its check before the flag is still
//       counted in flight. Once it returned with none left, no output to any
//       sink starts any more. A sink call that does not return is left
//       behind at the bound (reported as stuck), so the rest always goes on;
//       from then on Use refuses every new output without waiting for the
//       sink's lock,
//   (b) on a worker thread every entry is waited for (an output still
//       running, an entry still being created until it is activated or
//       abandoned) and every sink destroyed (which finishes and publishes
//       its record); only then is every library shut down (e.g.
//       carla_gnss_raw_sink_shutdown_all, which waits for every record).
//       (b) is waited for at most a given time, all of it included; the
//       caller then exits the process anyway (a record that was not
//       finished by then is not published, and the run fails).
// A sink is destroyed exactly once, whoever comes first (the sensor's normal
// stop, the fatal error, or its own activation after the outputs stopped);
// a later caller waits until it is done. The data the sink's callbacks use
// (e.g. the log callback's user data) belongs to the entry and is released
// only after the destroy completed.
//
// Plain C++ (no engine calls), testable on its own. Thread safe.

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace RawSinkExit
{

/// One sink, from its reservation to its destroy.
class FSink
{
public:
  using FDestroyFn = std::function<void(void *Handle)>;

  FSink(const std::atomic<bool> *InStopped, std::atomic<int> *InInFlight)
    : Stopped(InStopped), InFlight(InInFlight)
  {
  }

  FSink(const FSink &) = delete;
  FSink &operator=(const FSink &) = delete;

  /// Runs F(handle) while the sink is alive and the outputs are not stopped;
  /// false (F not run) otherwise. Once the outputs are stopped it returns at
  /// once, without waiting for an F still running elsewhere. The destroy
  /// waits for a running F. F must not call back into this object.
  template <typename F>
  bool Use(F &&Fn)
  {
    // Counted in flight before the flag is checked (both seq_cst): once
    // StopOutputs saw no output in flight after setting the flag, every
    // later Use sees the flag and refuses.
    InFlight->fetch_add(1);
    struct FLeave
    {
      std::atomic<int> *Count;
      ~FLeave() { Count->fetch_sub(1); }
    } Leave{InFlight};
    if (Stopped->load())
    {
      return false;
    }
    std::lock_guard<std::mutex> Lock(Mutex);
    if (State != EState::Alive || Stopped->load())
    {
      return false;
    }
    Fn(Handle);
    return true;
  }

  /// Destroys the sink exactly once (then releases its data). An entry still
  /// being created is waited for until it is activated or abandoned. A
  /// caller that finds the destroy running waits until it is done; after
  /// that it is a no-op.
  void Destroy()
  {
    {
      std::unique_lock<std::mutex> Lock(Mutex);
      Changed.wait(Lock, [this] { return State != EState::Creating; });
      if (State == EState::Destroying)
      {
        Changed.wait(Lock, [this] { return State == EState::Done; });
        return;
      }
      if (State == EState::Done)
      {
        return;
      }
      State = EState::Destroying;  // no Use runs from here on
    }
    if (DestroyFn) DestroyFn(Handle);
    if (Release) Release();
    {
      std::lock_guard<std::mutex> Lock(Mutex);
      State = EState::Done;
      DestroyFn = nullptr;
      Release = nullptr;
    }
    Changed.notify_all();
  }

  bool IsDone() const
  {
    std::lock_guard<std::mutex> Lock(Mutex);
    return State == EState::Done;
  }

private:
  friend class FRegistry;

  enum class EState { Creating, Alive, Destroying, Done };

  // The created sink takes the entry over. False when the outputs were
  // stopped meanwhile: the sink is then destroyed here (exactly once).
  bool Activate(void *InHandle, FDestroyFn InDestroy, std::function<void()> InRelease)
  {
    bool bStopped = false;
    {
      std::unique_lock<std::mutex> Lock(Mutex);
      if (State != EState::Creating)
      {
        // Abandoned already (not expected): the late sink is not wanted.
        Lock.unlock();
        if (InDestroy) InDestroy(InHandle);
        if (InRelease) InRelease();
        return false;
      }
      Handle = InHandle;
      DestroyFn = std::move(InDestroy);
      Release = std::move(InRelease);
      State = EState::Alive;
      bStopped = Stopped->load();
    }
    Changed.notify_all();
    if (bStopped)
    {
      Destroy();  // exactly once, also if the fatal worker got here first
      return false;
    }
    return true;
  }

  // The sink was not created (or never will be): the entry is done.
  void Abandon()
  {
    {
      std::lock_guard<std::mutex> Lock(Mutex);
      if (State != EState::Creating) return;
      State = EState::Done;
    }
    Changed.notify_all();
  }

  bool IsCreating() const
  {
    std::lock_guard<std::mutex> Lock(Mutex);
    return State == EState::Creating;
  }

  const std::atomic<bool> *Stopped;
  std::atomic<int> *InFlight;
  void *Handle = nullptr;
  FDestroyFn DestroyFn;
  std::function<void()> Release;
  mutable std::mutex Mutex;
  std::condition_variable Changed;
  EState State = EState::Creating;
};

struct FFinishResult
{
  int StuckOutputs = 0;  ///< outputs still in flight when StopOutputs gave up waiting
  size_t Sinks = 0;      ///< entries done (destroyed or abandoned) by the worker
  size_t Libraries = 0;  ///< libraries shut down
  bool bTimedOut = false;
};

class FRegistry
{
public:
  /// Before a sink is created: an entry the fatal error will wait for.
  /// nullptr when the outputs are stopped already (create no sink then).
  std::shared_ptr<FSink> Reserve()
  {
    std::lock_guard<std::mutex> Lock(Mutex);
    // Read under the lock: FinishAll takes its snapshot under it after the
    // flag was set, so a reservation is either in the snapshot or refused.
    if (Stopped.load())
    {
      return nullptr;
    }
    auto Sink = std::make_shared<FSink>(&Stopped, &InFlight);
    Sinks.push_back(Sink);
    return Sink;
  }

  /// The sink was created: Destroy(handle) destroys it; Release frees the
  /// data its callbacks use, after the destroy. False when the outputs were
  /// stopped meanwhile: the sink was destroyed already (do not use it).
  bool Activate(const std::shared_ptr<FSink> &Sink, void *Handle, FSink::FDestroyFn Destroy,
                std::function<void()> Release)
  {
    if (!Sink)
    {
      if (Destroy) Destroy(Handle);
      if (Release) Release();
      return false;
    }
    return Sink->Activate(Handle, std::move(Destroy), std::move(Release));
  }

  /// Reserve + Activate (a sink created already). nullptr when the outputs
  /// were stopped (the sink was destroyed then).
  std::shared_ptr<FSink> AddSink(void *Handle, FSink::FDestroyFn Destroy,
                                 std::function<void()> Release)
  {
    std::shared_ptr<FSink> Sink = Reserve();
    if (!Activate(Sink, Handle, std::move(Destroy), std::move(Release)))
    {
      return nullptr;
    }
    return Sink;
  }

  /// The normal stop of an entry: abandons it if its sink was never
  /// activated, else destroys the sink (or waits for the destroy someone
  /// else started); then forgets it. Returns once it is done.
  void RemoveSink(const std::shared_ptr<FSink> &Sink)
  {
    if (!Sink) return;
    if (Sink->IsCreating())
    {
      Sink->Abandon();
    }
    Sink->Destroy();  // no-op once abandoned or destroyed
    std::lock_guard<std::mutex> Lock(Mutex);
    for (size_t i = 0; i < Sinks.size(); ++i)
    {
      if (Sinks[i] == Sink)
      {
        Sinks.erase(Sinks.begin() + static_cast<std::ptrdiff_t>(i));
        break;
      }
    }
  }

  /// Registers a library's shutdown (run by FinishAll only, once).
  void AddLibrary(std::function<void()> Shutdown)
  {
    std::lock_guard<std::mutex> Lock(Mutex);
    Libraries.push_back({std::move(Shutdown), false});
  }

  /// (a) of a fatal error: sets the flag, then waits at most Limit until no
  /// output is in flight. Returns how many still are (0: no output to any
  /// sink runs, and none starts from now on; more: sink calls that did not
  /// return in time, left behind). No entry can be reserved after it. The
  /// destroy in (b) waits for an output still running.
  int StopOutputs(std::chrono::milliseconds Limit = std::chrono::milliseconds(100))
  {
    Stopped.store(true);
    const auto Deadline = std::chrono::steady_clock::now() + Limit;
    int Left = InFlight.load();
    while (Left > 0 && std::chrono::steady_clock::now() < Deadline)
    {
      std::this_thread::sleep_for(std::chrono::microseconds(50));
      Left = InFlight.load();
    }
    return Left;
  }

  bool OutputsStopped() const { return Stopped.load(); }

  /// (b) of a fatal error (also does (a)): on a worker thread waits for every
  /// entry (an output still running, an entry being created) and destroys
  /// every sink, then shuts every library down. Waits for all of (b) at most
  /// Limit; past it bTimedOut is set and the worker goes on alone (the
  /// caller exits anyway).
  FFinishResult FinishAll(std::chrono::milliseconds Limit)
  {
    const auto Start = std::chrono::steady_clock::now();
    const int Stuck = StopOutputs(std::min(Limit, kStopWait));
    Limit -= std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - Start);
    if (Limit.count() < 0) Limit = std::chrono::milliseconds(0);
    struct FShared
    {
      std::mutex Mutex;
      std::condition_variable Cv;
      bool bDone = false;
      FFinishResult Result;
    };
    auto Shared = std::make_shared<FShared>();
    std::thread([this, Shared]() {
      FFinishResult R;
      std::vector<std::shared_ptr<FSink>> All;
      {
        std::lock_guard<std::mutex> Lock(Mutex);
        All = Sinks;
      }
      for (const std::shared_ptr<FSink> &Sink : All)
      {
        Sink->Destroy();  // waits for a creation or a destroy in progress
        ++R.Sinks;
      }
      std::vector<std::function<void()>> Run;
      {
        std::lock_guard<std::mutex> Lock(Mutex);
        for (FLibrary &L : Libraries)
        {
          if (!L.bRan)
          {
            L.bRan = true;
            Run.push_back(L.Shutdown);
          }
        }
      }
      for (const std::function<void()> &Shutdown : Run)
      {
        if (Shutdown) Shutdown();
        ++R.Libraries;
      }
      {
        std::lock_guard<std::mutex> Lock(Shared->Mutex);
        Shared->Result = R;
        Shared->bDone = true;
      }
      Shared->Cv.notify_all();
    }).detach();
    std::unique_lock<std::mutex> Lock(Shared->Mutex);
    if (!Shared->Cv.wait_for(Lock, Limit, [&] { return Shared->bDone; }))
    {
      FFinishResult R;
      R.bTimedOut = true;
      R.StuckOutputs = Stuck;
      return R;
    }
    FFinishResult R = Shared->Result;
    R.StuckOutputs = Stuck;
    return R;
  }

  /// A fatal error, in this order: (a) StopOutputs (bounded by 100 ms),
  /// then StopOthers (the other outputs, e.g. ROS 2), then Log (the error's
  /// lines), then (b) FinishAll with what is left of Limit. All of it takes
  /// at most Limit plus StopOthers and Log, so the caller always gets to
  /// exit the process. StuckOutputs reports the outputs of (a) left behind.
  FFinishResult FatalStop(const std::function<void()> &StopOthers,
                          const std::function<void()> &Log, std::chrono::milliseconds Limit)
  {
    const auto Start = std::chrono::steady_clock::now();
    const int Stuck = StopOutputs(std::min(Limit, kStopWait));
    if (StopOthers) StopOthers();
    if (Log) Log();
    auto Left = Limit - std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - Start);
    if (Left.count() < 0) Left = std::chrono::milliseconds(0);
    FFinishResult R = FinishAll(Left);
    R.StuckOutputs = Stuck;
    return R;
  }

  /// The longest StopOutputs waits for outputs in flight within a fatal error.
  static constexpr std::chrono::milliseconds kStopWait{100};

private:
  struct FLibrary
  {
    std::function<void()> Shutdown;
    bool bRan;
  };

  std::atomic<bool> Stopped{false};
  std::atomic<int> InFlight{0};
  std::mutex Mutex;
  std::vector<std::shared_ptr<FSink>> Sinks;
  std::vector<FLibrary> Libraries;
};

/// The process's registry (one per module that includes this header; only
/// the Carla module does). Never freed: the worker of FinishAll may outlive
/// every caller.
inline FRegistry &Registry()
{
  static FRegistry *Instance = new FRegistry();
  return *Instance;
}

}  // namespace RawSinkExit
