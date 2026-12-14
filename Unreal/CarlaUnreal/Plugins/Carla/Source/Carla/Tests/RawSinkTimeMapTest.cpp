// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// The stamp map hand-over to the raw sink libraries (Sensor/RawSinkTimeMap.h),
// with two stub libraries: one that exports set_time_map_v1 and one that
// does not. The stubs check the export's rules (k increasing within an
// episode across calls, a new episode from k = 0 or later) like the real
// sinks. And the finishing of the raw sinks before an immediate exit on a
// fatal error (Sensor/RawSinkExit.h).

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_ROS2)

#include <util/disable-ue4-macros.h>
#include "Carla/Sensor/RawSinkTimeMap.h"
#include <util/enable-ue4-macros.h>

#include "Carla/Sensor/RawSinkExit.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <thread>
#include <string>
#include <vector>

namespace RawSinkTimeMapTest
{

constexpr int64_t kSec = 1'000'000'000;
constexpr const char *kImuSymbol = "carla_imu_raw_sink_set_time_map_v1";
constexpr const char *kGnssSymbol = "carla_gnss_raw_sink_set_time_map_v1";

// One sink of a stub library: keeps what it was given, refuses what a real
// sink refuses, or every call when Rc is set.
struct FStubSink
{
  std::vector<carla_stamp_interval_v1> Got;
  int Calls = 0;
  int Rc = 0;
  bool bRuleBroken = false;
};

int StubSetTimeMap(void *Sink, const carla_stamp_interval_v1 *Intervals, size_t N)
{
  FStubSink &S = *static_cast<FStubSink *>(Sink);
  ++S.Calls;
  if (S.Rc != 0)
  {
    return S.Rc;
  }
  for (size_t i = 0; i < N; ++i)
  {
    const carla_stamp_interval_v1 &V = Intervals[i];
    if (!S.Got.empty())
    {
      const carla_stamp_interval_v1 &L = S.Got.back();
      if (V.episode < L.episode || (V.episode == L.episode && V.k <= L.k))
      {
        S.bRuleBroken = true;
        return 2;
      }
    }
    if (!V.lo_unbounded && V.s_hi_ns <= V.s_lo_ns)
    {
      S.bRuleBroken = true;
      return 2;
    }
    S.Got.push_back(V);
  }
  return 0;
}

// A stub library: its exports by name, and how often it was searched.
struct FStubLibrary
{
  std::map<std::string, void *> Exports;
  int Lookups = 0;

  void *Find(const char *Name)
  {
    ++Lookups;
    const auto It = Exports.find(Name);
    return It == Exports.end() ? nullptr : It->second;
  }
};

FStubLibrary LibraryWith(const char *Symbol)
{
  FStubLibrary L;
  L.Exports[Symbol] = reinterpret_cast<void *>(&StubSetTimeMap);
  return L;
}

FStubLibrary LibraryWithout()
{
  FStubLibrary L;
  L.Exports["carla_imu_raw_sink_push"] = reinterpret_cast<void *>(&StubSetTimeMap);
  return L;
}

carla::ros2::StampClockConfig WallConfig()
{
  carla::ros2::StampClockConfig Cfg;
  Cfg.mode = carla::ros2::StampMode::Wall;
  Cfg.log_dir = "unused";  // the records are not opened in these tests
  Cfg.back_ns = 100'000'000;
  return Cfg;
}

// A tick of 25 ms (40 Hz), the wall clock in step with simulation time.
bool Tick(carla::ros2::StampClockRuntime &Clock, uint32_t Episode, uint64_t Frame)
{
  const int64_t S = static_cast<int64_t>(Frame) * 25'000'000;
  return Clock.OnTickAt(Episode, Frame, S, 100 * kSec + S, 1 * kSec + S).has_value();
}

// The registry entry of a stub sink (a registry of the tests' own, never
// finished; the stub needs no destroy).
std::shared_ptr<RawSinkExit::FSink> Entry(FStubSink *Sink)
{
  static RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();
  return Registry->AddSink(Sink, nullptr, nullptr);
}

bool Same(const carla_stamp_interval_v1 &A, const carla_stamp_interval_v1 &B)
{
  return A.episode == B.episode && A.k == B.k && A.s_lo_ns == B.s_lo_ns &&
         A.s_hi_ns == B.s_hi_ns && A.o_lo_ns == B.o_lo_ns && A.o_hi_ns == B.o_hi_ns &&
         A.lo_unbounded == B.lo_unbounded;
}

}  // namespace RawSinkTimeMapTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkTimeMapWallWithoutExportTest,
    "Carla.RawSinkTimeMap.WallWithoutExportIsFatal",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkTimeMapWallWithoutExportTest::RunTest(const FString & /*Parameters*/)
{
  carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 1);
  int Handled = 0;
  std::string HandledReason;
  Clock.SetFatalHandler([&](const std::string &Reason) { ++Handled; HandledReason = Reason; });

  RawSinkTimeMapTest::FStubLibrary Lib = RawSinkTimeMapTest::LibraryWithout();
  RawSinkTimeMap::FFeed Feed;
  std::string Error;
  const bool bStarted = Feed.Start(&Clock, "imu", RawSinkTimeMapTest::kImuSymbol,
      [&](const char *Export) { return Lib.Find(Export); }, &Error);
  TestFalse(TEXT("refused: the sink must not be created"), bStarted);
  TestFalse(TEXT("feed inactive"), Feed.IsActive());
  TestEqual(TEXT("the export was searched once"), static_cast<int64>(Lib.Lookups), static_cast<int64>(1));
  TestTrue(TEXT("the run failed"), Clock.HasFatal());
  TestEqual(TEXT("fatal handler called once"), static_cast<int64>(Handled), static_cast<int64>(1));
  TestTrue(TEXT("the reason names the export"),
      HandledReason.find(RawSinkTimeMapTest::kImuSymbol) != std::string::npos && Error == HandledReason);
  // A GNSS library without its own export is refused the same way (the
  // first fatal error is kept).
  RawSinkTimeMapTest::FStubLibrary Gnss = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
  RawSinkTimeMap::FFeed GnssFeed;
  TestFalse(TEXT("GNSS library without its own export refused"),
      GnssFeed.Start(&Clock, "gnss", RawSinkTimeMapTest::kGnssSymbol, [&](const char *Export) { return Gnss.Find(Export); }, &Error));
  TestEqual(TEXT("still one fatal call"), static_cast<int64>(Handled), static_cast<int64>(1));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkTimeMapWallWithExportTest,
    "Carla.RawSinkTimeMap.WallWithExportDelivers",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkTimeMapWallWithExportTest::RunTest(const FString & /*Parameters*/)
{
  carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 3);
  int Handled = 0;
  Clock.SetFatalHandler([&](const std::string &) { ++Handled; });

  // Two sinks (IMU and GNSS) on the same run, created after the first tick.
  RawSinkTimeMapTest::FStubLibrary ImuLib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
  RawSinkTimeMapTest::FStubLibrary GnssLib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kGnssSymbol);
  RawSinkTimeMap::FFeed ImuFeed, GnssFeed;
  std::string Error;
  TestTrue(TEXT("IMU feed started"), ImuFeed.Start(&Clock, "imu", RawSinkTimeMapTest::kImuSymbol,
      [&](const char *Export) { return ImuLib.Find(Export); }, &Error));
  TestTrue(TEXT("GNSS feed started"), GnssFeed.Start(&Clock, "gnss", RawSinkTimeMapTest::kGnssSymbol,
      [&](const char *Export) { return GnssLib.Find(Export); }, &Error));
  TestTrue(TEXT("both active"), ImuFeed.IsActive() && GnssFeed.IsActive());

  RawSinkTimeMapTest::FStubSink Imu, Gnss;
  TestTrue(TEXT("tick 1"), RawSinkTimeMapTest::Tick(Clock, 1, 1));
  TestTrue(TEXT("IMU attached"), ImuFeed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Imu), "imu", &Error));
  TestTrue(TEXT("GNSS attached"), GnssFeed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Gnss), "gnss", &Error));
  TestEqual(TEXT("IMU got the kept interval at once"), static_cast<int64>(Imu.Got.size()), static_cast<int64>(1));
  // From now on the clock's ticks hand the intervals over; the sensors do nothing.
  for (uint64_t Frame = 2; Frame <= 8; ++Frame)
  {
    TestTrue(TEXT("tick"), RawSinkTimeMapTest::Tick(Clock, 1, Frame));
  }
  TestEqual(TEXT("IMU: one call at attach + one per tick"), static_cast<int64>(Imu.Calls), static_cast<int64>(8));
  TestEqual(TEXT("IMU got every interval"), static_cast<int64>(Imu.Got.size()), static_cast<int64>(8));
  TestEqual(TEXT("GNSS got every interval"), static_cast<int64>(Gnss.Got.size()), static_cast<int64>(8));
  bool bSame = Imu.Got.size() == 8 && Gnss.Got.size() == 8;
  for (size_t i = 0; bSame && i < Imu.Got.size(); ++i)
  {
    bSame = RawSinkTimeMapTest::Same(Imu.Got[i], Gnss.Got[i]) && Imu.Got[i].k == i &&
            Imu.Got[i].episode == 1u;
  }
  TestTrue(TEXT("both sinks got the run's intervals, the same ones, in order"), bSame);
  TestTrue(TEXT("interval 0 is unbounded"), !Imu.Got.empty() && Imu.Got[0].lo_unbounded == 1u);
  TestTrue(TEXT("interval 1 is bounded and follows 0"),
      Imu.Got.size() > 1 && Imu.Got[1].lo_unbounded == 0u && Imu.Got[1].s_lo_ns == Imu.Got[0].s_hi_ns);
  // The C values come from the StampClock's intervals one to one.
  std::vector<carla::ros2::StampInterval> Kept;
  carla::ros2::StampClockRuntime::MapCursor Fresh;
  TestTrue(TEXT("read the kept intervals"), Clock.TakeMapIntervals(&Fresh, &Kept));
  TestTrue(TEXT("C values match"), Kept.size() == 8 && Kept[3].s_lo == Imu.Got[3].s_lo_ns &&
      Kept[3].s_hi == Imu.Got[3].s_hi_ns && Kept[3].o_lo == Imu.Got[3].o_lo_ns &&
      Kept[3].o_hi == Imu.Got[3].o_hi_ns && Kept[3].k == Imu.Got[3].k);

  // A sink attached later gets the kept intervals first, then the new ones.
  RawSinkTimeMapTest::FStubLibrary LateLib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
  RawSinkTimeMap::FFeed LateFeed;
  TestTrue(TEXT("late feed started"), LateFeed.Start(&Clock, "imu2", RawSinkTimeMapTest::kImuSymbol,
      [&](const char *Export) { return LateLib.Find(Export); }, &Error));
  RawSinkTimeMapTest::FStubSink Late;
  TestTrue(TEXT("late attached"), LateFeed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Late), "imu2", &Error));
  TestEqual(TEXT("late sink got the kept intervals"), static_cast<int64>(Late.Got.size()), static_cast<int64>(8));

  // A new episode: every sink starts over from its interval 0.
  TestTrue(TEXT("episode 2"), Clock.OnTickAt(2, 9, 50'000'000, 101 * RawSinkTimeMapTest::kSec, 2 * RawSinkTimeMapTest::kSec).has_value());
  TestTrue(TEXT("IMU: episode 2 starts at k 0"),
      Imu.Got.size() == 9 && Imu.Got.back().episode == 2u && Imu.Got.back().k == 0u &&
      Imu.Got.back().lo_unbounded == 1u);
  TestTrue(TEXT("GNSS: same"), Gnss.Got.size() == 9 && RawSinkTimeMapTest::Same(Gnss.Got.back(), Imu.Got.back()));
  TestTrue(TEXT("late: same"), Late.Got.size() == 9 && RawSinkTimeMapTest::Same(Late.Got.back(), Imu.Got.back()));

  // A detached sink (destroyed by its sensor) is never called again.
  ImuFeed.Detach();
  const int ImuCalls = Imu.Calls;
  TestTrue(TEXT("tick after detach"),
      Clock.OnTickAt(2, 10, 75'000'000, 101 * RawSinkTimeMapTest::kSec + 25'000'000,
                     2 * RawSinkTimeMapTest::kSec + 25'000'000).has_value());
  TestEqual(TEXT("detached sink not called"), static_cast<int64>(Imu.Calls), static_cast<int64>(ImuCalls));
  TestEqual(TEXT("GNSS still fed"), static_cast<int64>(Gnss.Got.size()), static_cast<int64>(10));
  TestFalse(TEXT("no sink saw a broken rule"), Imu.bRuleBroken || Gnss.bRuleBroken || Late.bRuleBroken);
  TestEqual(TEXT("no fatal"), static_cast<int64>(Handled), static_cast<int64>(0));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkTimeMapSlowSensorTest,
    "Carla.RawSinkTimeMap.SlowSensorStillGetsEveryInterval",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkTimeMapSlowSensorTest::RunTest(const FString & /*Parameters*/)
{
  // sensor_tick = 3 s: the sensor runs once per 120 world ticks of 25 ms,
  // longer than the 2 s history. Its sink still gets every interval.
  carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 5);
  RawSinkTimeMapTest::FStubLibrary Lib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kGnssSymbol);
  RawSinkTimeMap::FFeed Feed;
  std::string Error;
  TestTrue(TEXT("started"), Feed.Start(&Clock, "gnss", RawSinkTimeMapTest::kGnssSymbol,
      [&](const char *Export) { return Lib.Find(Export); }, &Error));
  RawSinkTimeMapTest::FStubSink Sink;
  TestTrue(TEXT("tick 1"), RawSinkTimeMapTest::Tick(Clock, 1, 1));
  TestTrue(TEXT("attached"), Feed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Sink), "gnss", &Error));
  for (uint64_t Frame = 2; Frame <= 400; ++Frame)
  {
    TestTrue(TEXT("tick"), RawSinkTimeMapTest::Tick(Clock, 1, Frame));
  }
  bool bContiguous = Sink.Got.size() == 400;
  for (size_t i = 0; bContiguous && i < Sink.Got.size(); ++i) bContiguous = Sink.Got[i].k == i;
  TestTrue(TEXT("all 400 intervals, k 0..399"), bContiguous);
  TestFalse(TEXT("no fatal"), Clock.HasFatal());
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkTimeMapSimTest,
    "Carla.RawSinkTimeMap.SimLooksNothingUp",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkTimeMapSimTest::RunTest(const FString & /*Parameters*/)
{
  // Sim mode: no StampClock. Neither library is searched, the sink is
  // created as before and is never called.
  RawSinkTimeMapTest::FStubLibrary Without = RawSinkTimeMapTest::LibraryWithout();
  RawSinkTimeMapTest::FStubLibrary With = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
  RawSinkTimeMap::FFeed A, B;
  std::string Error;
  TestTrue(TEXT("library without the export: started"),
      A.Start(nullptr, "imu", RawSinkTimeMapTest::kImuSymbol, [&](const char *Export) { return Without.Find(Export); }, &Error));
  TestTrue(TEXT("library with the export: started"),
      B.Start(nullptr, "imu", RawSinkTimeMapTest::kImuSymbol, [&](const char *Export) { return With.Find(Export); }, &Error));
  TestEqual(TEXT("nothing searched"), static_cast<int64>(Without.Lookups + With.Lookups), static_cast<int64>(0));
  TestFalse(TEXT("inactive"), A.IsActive() || B.IsActive());
  RawSinkTimeMapTest::FStubSink Sink;
  TestTrue(TEXT("attach is a no-op"), A.Attach(nullptr, RawSinkTimeMapTest::Entry(&Sink), "imu", &Error) && B.Attach(nullptr, RawSinkTimeMapTest::Entry(&Sink), "imu", &Error));
  TestEqual(TEXT("sink never called"), static_cast<int64>(Sink.Calls), static_cast<int64>(0));
  TestTrue(TEXT("no error"), Error.empty());
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkTimeMapRejectedTest,
    "Carla.RawSinkTimeMap.RejectedMapIsFatal",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkTimeMapRejectedTest::RunTest(const FString & /*Parameters*/)
{
  // Rejected when attached: the sink must be stopped, the run failed.
  {
    carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 4);
    int Handled = 0;
    Clock.SetFatalHandler([&](const std::string &) { ++Handled; });
    RawSinkTimeMapTest::FStubLibrary Lib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kGnssSymbol);
    RawSinkTimeMap::FFeed Feed;
    std::string Error;
    TestTrue(TEXT("started"), Feed.Start(&Clock, "gnss", RawSinkTimeMapTest::kGnssSymbol,
        [&](const char *Export) { return Lib.Find(Export); }, &Error));
    RawSinkTimeMapTest::FStubSink Sink;
    Sink.Rc = 2;
    TestTrue(TEXT("tick"), RawSinkTimeMapTest::Tick(Clock, 1, 1));
    TestFalse(TEXT("rejected at attach"), Feed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Sink), "gnss", &Error));
    TestTrue(TEXT("the run failed"), Clock.HasFatal());
    TestEqual(TEXT("fatal handler called once"), static_cast<int64>(Handled), static_cast<int64>(1));
    TestTrue(TEXT("the reason has the code"), Error.find("code 2") != std::string::npos);
    TestFalse(TEXT("feed stopped"), Feed.IsActive());
    TestEqual(TEXT("one call only"), static_cast<int64>(Sink.Calls), static_cast<int64>(1));
  }
  // Rejected on a later tick: that tick outputs nothing, the run failed.
  {
    carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 6);
    int Handled = 0;
    Clock.SetFatalHandler([&](const std::string &) { ++Handled; });
    RawSinkTimeMapTest::FStubLibrary Lib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
    RawSinkTimeMap::FFeed Feed;
    std::string Error;
    TestTrue(TEXT("started"), Feed.Start(&Clock, "imu", RawSinkTimeMapTest::kImuSymbol,
        [&](const char *Export) { return Lib.Find(Export); }, &Error));
    RawSinkTimeMapTest::FStubSink Sink;
    TestTrue(TEXT("tick 1"), RawSinkTimeMapTest::Tick(Clock, 1, 1));
    TestTrue(TEXT("attached"), Feed.Attach(&Clock, RawSinkTimeMapTest::Entry(&Sink), "imu", &Error));
    Sink.Rc = 3;
    TestFalse(TEXT("tick 2 fails"), RawSinkTimeMapTest::Tick(Clock, 1, 2));
    TestTrue(TEXT("the run failed"), Clock.HasFatal());
    TestEqual(TEXT("fatal handler called once"), static_cast<int64>(Handled), static_cast<int64>(1));
    TestFalse(TEXT("tick 3 fails too"), RawSinkTimeMapTest::Tick(Clock, 1, 3));
    TestEqual(TEXT("not called again"), static_cast<int64>(Sink.Calls), static_cast<int64>(2));
  }
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitStopAndFatalTest,
    "Carla.RawSinkTimeMap.StopAndFatalDestroyOnce",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitStopAndFatalTest::RunTest(const FString & /*Parameters*/)
{
  // The sensor's normal stop (one thread) and a fatal error (another thread)
  // at the same time, in varying order: the sink is destroyed exactly once,
  // the log callback's data lives until that destroy is done, the normal
  // stop returns only once it is done, and the library is shut down after it.
  struct FProbe
  {
    std::atomic<int> DestroyCalls{0};
    std::atomic<bool> NameAlive{true};
    std::atomic<bool> DestroyDone{false};
    std::atomic<bool> UsedFreedName{false};
    std::atomic<bool> ReleasedEarly{false};
    std::atomic<bool> ShutdownBeforeDestroy{false};
    std::atomic<int> Shutdowns{0};
    std::atomic<bool> StopReturnedEarly{false};
  };
  int Bad = 0;
  for (int i = 0; i < 40; ++i)
  {
    // Never freed: FinishAll's worker may outlive the call.
    RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();
    auto *Probe = new FProbe();
    Registry->AddLibrary([Probe]() {
      if (!Probe->DestroyDone.load()) Probe->ShutdownBeforeDestroy = true;
      ++Probe->Shutdowns;
    });
    auto Sink = Registry->AddSink(
        Probe,
        [](void *Handle) {
          FProbe *P = static_cast<FProbe *>(Handle);
          ++P->DestroyCalls;
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          // The library's log callback may use the name until its destroy returns.
          if (!P->NameAlive.load()) P->UsedFreedName = true;
          P->DestroyDone = true;
        },
        [Probe]() {
          if (!Probe->DestroyDone.load()) Probe->ReleasedEarly = true;
          Probe->NameAlive = false;
        });
    std::thread Stop([&, i]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(i % 3));
      Registry->RemoveSink(Sink);
      if (!Sink->IsDone()) Probe->StopReturnedEarly = true;
    });
    std::thread Fatal([&, i]() {
      std::this_thread::sleep_for(std::chrono::milliseconds((i + 1) % 3));
      const RawSinkExit::FFinishResult R = Registry->FinishAll(std::chrono::milliseconds(2000));
      if (R.bTimedOut || R.Libraries != 1u) ++Bad;
    });
    Stop.join();
    Fatal.join();
    if (Probe->DestroyCalls.load() != 1 || Probe->UsedFreedName || Probe->ReleasedEarly ||
        Probe->ShutdownBeforeDestroy || Probe->Shutdowns.load() != 1 || Probe->StopReturnedEarly ||
        Probe->NameAlive.load())
    {
      ++Bad;
    }
  }
  TestEqual(TEXT("40 races: one destroy, name alive until done, shutdown after"),
      static_cast<int64>(Bad), static_cast<int64>(0));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitNoOutputTest,
    "Carla.RawSinkTimeMap.NoOutputAfterFatal",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitNoOutputTest::RunTest(const FString & /*Parameters*/)
{
  // A "game thread" keeps ticking the clock (which hands the stamp map to
  // the sink) and pushing samples, while another thread raises the fatal
  // error. From the moment the outputs are stopped, through the whole wait
  // for the records (the destroy takes 200 ms), nothing reaches the sink.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  carla::ros2::StampClockRuntime Clock(RawSinkTimeMapTest::WallConfig(), 12);
  RawSinkTimeMapTest::FStubLibrary Lib = RawSinkTimeMapTest::LibraryWith(RawSinkTimeMapTest::kImuSymbol);
  RawSinkTimeMap::FFeed Feed;
  std::string Error;
  TestTrue(TEXT("started"), Feed.Start(&Clock, "imu", RawSinkTimeMapTest::kImuSymbol,
      [&](const char *Export) { return Lib.Find(Export); }, &Error));
  RawSinkTimeMapTest::FStubSink Map;  // receives the stamp map
  std::atomic<int> Pushes{0};
  std::atomic<int> AtDestroyBegin{-1};
  std::atomic<int> MapCallsAtDestroyBegin{-1};
  std::atomic<int> AtDestroyEnd{-1};
  std::atomic<int> MapCallsAtDestroyEnd{-1};
  std::atomic<int> MapCalls{0};
  auto Sink = Registry->AddSink(&Map,
      [&](void *) {
        AtDestroyBegin = Pushes.load();
        MapCallsAtDestroyBegin = MapCalls.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        AtDestroyEnd = Pushes.load();
        MapCallsAtDestroyEnd = MapCalls.load();
      },
      nullptr);
  // The feed hands the map through the same entry; count its calls.
  TestTrue(TEXT("tick 1"), RawSinkTimeMapTest::Tick(Clock, 1, 1));
  TestTrue(TEXT("attached"), Feed.Attach(&Clock, Sink, "imu", &Error));
  std::atomic<bool> Quit{false};
  std::atomic<int> TicksAfterStop{0};
  std::thread Game([&]() {
    uint64_t Frame = 1;
    while (!Quit.load())
    {
      const bool bStopped = Registry->OutputsStopped();
      RawSinkTimeMapTest::Tick(Clock, 1, ++Frame);
      MapCalls = Map.Calls;
      Sink->Use([&](void *) { ++Pushes; });
      if (bStopped) ++TicksAfterStop;
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  const RawSinkExit::FFinishResult R = Registry->FinishAll(std::chrono::milliseconds(2000));
  const int PushesAfterFinish = Pushes.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  Quit = true;
  Game.join();
  TestFalse(TEXT("finished in time"), R.bTimedOut);
  TestTrue(TEXT("pushes before the fatal"), AtDestroyBegin.load() > 0);
  TestEqual(TEXT("no push during the wait"), static_cast<int64>(AtDestroyEnd.load()),
      static_cast<int64>(AtDestroyBegin.load()));
  TestEqual(TEXT("no push after it"), static_cast<int64>(Pushes.load()),
      static_cast<int64>(PushesAfterFinish));
  TestEqual(TEXT("no push after the destroy"), static_cast<int64>(PushesAfterFinish),
      static_cast<int64>(AtDestroyBegin.load()));
  TestTrue(TEXT("the stamp map was handed over before"), MapCallsAtDestroyBegin.load() > 1);
  TestEqual(TEXT("no stamp map during the wait or after"), static_cast<int64>(Map.Calls),
      static_cast<int64>(MapCallsAtDestroyBegin.load()));
  TestTrue(TEXT("the game thread went on ticking meanwhile"), TicksAfterStop.load() > 10);
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitBoundedTest,
    "Carla.RawSinkTimeMap.FatalWaitIsBounded",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitBoundedTest::RunTest(const FString & /*Parameters*/)
{
  // A destroy that takes longer than the limit: FinishAll returns at the
  // limit (the caller exits anyway); the worker finishes on its own.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  auto *Shutdowns = new std::atomic<int>(0);
  Registry->AddLibrary([Shutdowns]() { ++*Shutdowns; });
  Registry->AddSink(nullptr,
      [](void *) { std::this_thread::sleep_for(std::chrono::milliseconds(600)); }, nullptr);
  const auto T0 = std::chrono::steady_clock::now();
  const RawSinkExit::FFinishResult R = Registry->FinishAll(std::chrono::milliseconds(100));
  const auto Ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - T0).count();
  TestTrue(TEXT("timed out"), R.bTimedOut);
  TestTrue(TEXT("returned at the limit"), Ms >= 90 && Ms < 500);
  TestEqual(TEXT("library not yet shut down"), static_cast<int64>(Shutdowns->load()), static_cast<int64>(0));
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  TestEqual(TEXT("the worker finished later"), static_cast<int64>(Shutdowns->load()), static_cast<int64>(1));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitStopFirstTest,
    "Carla.RawSinkTimeMap.FatalStopsOutputsBeforeLogging",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitStopFirstTest::RunTest(const FString & /*Parameters*/)
{
  // The fatal error's order: the outputs stop before anything else. While
  // its log lines are written (slowly here), the "game thread" that keeps
  // pushing gets nothing through; neither during the wait for the records.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  std::atomic<int> Pushes{0};
  auto Sink = Registry->AddSink(nullptr, [](void *) {}, nullptr);
  TestTrue(TEXT("registered"), Sink != nullptr);
  std::atomic<bool> Quit{false};
  std::thread Game([&]() {
    while (!Quit.load())
    {
      Sink->Use([&](void *) { ++Pushes; });
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  std::vector<std::string> Order;
  int AtOthers = -1, AtLogBegin = -1, AtLogEnd = -1;
  bool bStoppedAtLog = false;
  const RawSinkExit::FFinishResult R = Registry->FatalStop(
      [&]() { Order.push_back("ros2"); AtOthers = Pushes.load(); },
      [&]() {
        Order.push_back("log");
        bStoppedAtLog = Registry->OutputsStopped();
        AtLogBegin = Pushes.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // a slow log
        AtLogEnd = Pushes.load();
      },
      std::chrono::milliseconds(2000));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  Quit = true;
  Game.join();
  TestFalse(TEXT("finished in time"), R.bTimedOut);
  TestTrue(TEXT("outputs stopped, then ROS 2, then the log"),
      Order.size() == 2 && Order[0] == "ros2" && Order[1] == "log" && bStoppedAtLog);
  TestTrue(TEXT("pushes before the fatal"), AtOthers > 0);
  TestEqual(TEXT("stop waited for the outputs in flight"), static_cast<int64>(R.StuckOutputs), static_cast<int64>(0));
  // StopOutputs returned before ROS 2 stopped: no push after that point.
  TestEqual(TEXT("no push while ROS 2 stops and the log is written"),
      static_cast<int64>(AtLogEnd), static_cast<int64>(AtOthers));
  TestEqual(TEXT("no push at the log's start either"), static_cast<int64>(AtLogBegin), static_cast<int64>(AtOthers));
  TestEqual(TEXT("no push afterwards"), static_cast<int64>(Pushes.load()), static_cast<int64>(AtOthers));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitNoPushAfterStopTest,
    "Carla.RawSinkTimeMap.NoPushStartsAfterStopOutputs",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitNoPushAfterStopTest::RunTest(const FString & /*Parameters*/)
{
  // A "game thread" that passed every check of Use and is held just before
  // the sink call (here: the call begins with a pause of 0..5 ms before it
  // pushes) is counted in flight: StopOutputs returns only after that push,
  // so no push happens after it returned. 20 runs with a continuously
  // pushing game thread.
  int Bad = 0;
  for (int i = 0; i < 20; ++i)
  {
    // Never freed: shared with the threads and the registry's worker.
    RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();
    struct FState
    {
      std::atomic<bool> StopReturned{false};
      std::atomic<int> PushesAfterStop{0};
      std::atomic<int> Pushes{0};
      std::atomic<bool> Quit{false};
    };
    auto State = std::make_shared<FState>();
    auto Sink = Registry->AddSink(nullptr, [](void *) {}, nullptr);
    std::thread Game([Sink, State, i]() {
      while (!State->Quit.load())
      {
        Sink->Use([&](void *) {
          std::this_thread::sleep_for(std::chrono::microseconds(1000 * (i % 6)));  // held before the push
          if (State->StopReturned.load()) ++State->PushesAfterStop;
          ++State->Pushes;
        });
        std::this_thread::yield();
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const int Left = Registry->StopOutputs(std::chrono::milliseconds(200));
    State->StopReturned = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    State->Quit = true;
    Game.join();
    if (Left != 0 || State->PushesAfterStop.load() != 0 || State->Pushes.load() == 0) ++Bad;
  }
  TestEqual(TEXT("20 runs: no push after StopOutputs returned"), static_cast<int64>(Bad), static_cast<int64>(0));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitStopBoundedTest,
    "Carla.RawSinkTimeMap.StopOutputsWaitIsBounded",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitStopBoundedTest::RunTest(const FString & /*Parameters*/)
{
  // An output that takes longer than the bound: StopOutputs returns at the
  // bound with it counted as stuck; a new output is refused at once (it does
  // not wait for the running one); the destroy waits for the running output.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  struct FState
  {
    std::atomic<bool> InFlight{false};
    std::atomic<bool> Entered{false};
    std::atomic<bool> InFlightAtDestroy{true};
  };
  auto State = std::make_shared<FState>();  // outlives the registry's worker
  auto Sink = Registry->AddSink(nullptr,
      [State](void *) { State->InFlightAtDestroy = State->InFlight.load(); }, nullptr);
  std::thread Game([Sink, State]() {
    Sink->Use([&](void *) {
      State->InFlight = true;
      State->Entered = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      State->InFlight = false;
    });
  });
  while (!State->Entered.load()) std::this_thread::yield();
  const auto T0 = std::chrono::steady_clock::now();
  const int Left = Registry->StopOutputs(std::chrono::milliseconds(50));
  const auto StopMs = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - T0).count();
  const auto T1 = std::chrono::steady_clock::now();
  int Ran = 0;
  const bool bUsed = Sink->Use([&](void *) { ++Ran; });
  const auto UseMs = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - T1).count();
  TestEqual(TEXT("one output left behind"), static_cast<int64>(Left), static_cast<int64>(1));
  TestTrue(TEXT("stop returned at the bound"), StopMs >= 45 && StopMs < 150);
  TestTrue(TEXT("the output is still running"), State->InFlight.load());
  TestFalse(TEXT("a new output is refused"), bUsed);
  TestTrue(TEXT("refused at once"), UseMs < 20);
  TestEqual(TEXT("not run"), static_cast<int64>(Ran), static_cast<int64>(0));
  TestTrue(TEXT("no new reservation"), Registry->Reserve() == nullptr);
  const RawSinkExit::FFinishResult R = Registry->FinishAll(std::chrono::milliseconds(2000));
  Game.join();
  TestFalse(TEXT("finished in time"), R.bTimedOut);
  TestFalse(TEXT("the destroy came after the running output"), State->InFlightAtDestroy.load());
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitStuckSinkTest,
    "Carla.RawSinkTimeMap.StuckSinkDoesNotHoldTheExit",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitStuckSinkTest::RunTest(const FString & /*Parameters*/)
{
  // A sink call that does not return (here until released, 3 s at most):
  // the fatal error still stops ROS 2 at once, writes its log, and returns
  // within the limit (the caller then exits), with bTimedOut set.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  auto *Release = new std::atomic<bool>(false);                     // never freed
  auto Sink = Registry->AddSink(nullptr, [](void *) {}, nullptr);
  auto *Entered = new std::atomic<bool>(false);
  std::thread Game([Sink, Release, Entered]() {
    Sink->Use([&](void *) {
      *Entered = true;
      const auto Until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (!Release->load() && std::chrono::steady_clock::now() < Until)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    });
  });
  while (!Entered->load()) std::this_thread::yield();
  const auto T0 = std::chrono::steady_clock::now();
  long long RosMs = -1, LogMs = -1;
  const RawSinkExit::FFinishResult R = Registry->FatalStop(
      [&]() {
        RosMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - T0).count();
      },
      [&]() {
        LogMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - T0).count();
      },
      std::chrono::milliseconds(300));
  const long long ExitMs = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - T0).count();
  // ROS 2 stops after the bounded wait for the raw sink outputs (100 ms).
  TestTrue(TEXT("ROS 2 stopped after the bounded wait"), RosMs >= 90 && RosMs < 200);
  TestTrue(TEXT("log right after"), LogMs >= RosMs && LogMs < 200);
  TestEqual(TEXT("the stuck output is reported"), static_cast<int64>(R.StuckOutputs), static_cast<int64>(1));
  TestTrue(TEXT("timed out"), R.bTimedOut);
  TestTrue(TEXT("the exit is reached within the limit"), ExitMs >= 290 && ExitMs < 800);
  *Release = true;  // let the stuck call and the worker end
  Game.join();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRawSinkExitWhileCreatingTest,
    "Carla.RawSinkTimeMap.FatalWhileASinkIsCreated",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRawSinkExitWhileCreatingTest::RunTest(const FString & /*Parameters*/)
{
  // A sensor reserves its entry, creates its sink (20 ms), and activates it,
  // while another thread raises the fatal error at varying times (before,
  // during or after the creation). The library is shut down only after the
  // new sink was destroyed, exactly once; a creation that fails is waited
  // for too; a reservation after the stop is refused.
  int Bad = 0;
  for (int i = 0; i < 30; ++i)
  {
    RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
    struct FProbe
    {
      std::atomic<int> Destroys{0};
      std::atomic<bool> DestroyDone{false};
      std::atomic<bool> ShutdownEarly{false};
      std::atomic<int> Shutdowns{0};
      std::atomic<bool> Reserved{false};
      std::atomic<bool> Created{false};
    };
    auto *Probe = new FProbe();
    const bool bCreateFails = (i % 5) == 4;
    Registry->AddLibrary([Probe]() {
      // A sink that was created must be destroyed (completely) by now.
      if (Probe->Created.load() && !Probe->DestroyDone.load()) Probe->ShutdownEarly = true;
      ++Probe->Shutdowns;
    });
    std::atomic<bool> bLibraryBeforeDestroy{false};
    std::thread Sensor([&, i]() {
      auto Entry = Registry->Reserve();
      Probe->Reserved = true;
      if (!Entry) return;  // the fatal came first: no sink
      std::this_thread::sleep_for(std::chrono::milliseconds(20));  // Create
      if (bCreateFails)
      {
        Registry->RemoveSink(Entry);  // abandoned
        return;
      }
      Probe->Created = true;
      const bool bActive = Registry->Activate(Entry, Probe,
          [&](void *Handle) {
            FProbe *P = static_cast<FProbe *>(Handle);
            ++P->Destroys;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            P->DestroyDone = true;
          },
          nullptr);
      (void)bActive;
      (void)i;
      Registry->RemoveSink(Entry);
    });
    std::thread Fatal([&, i]() {
      while (i % 3 != 0 && !Probe->Reserved.load()) std::this_thread::yield();
      std::this_thread::sleep_for(std::chrono::milliseconds((i % 3) * 12));
      const RawSinkExit::FFinishResult R = Registry->FinishAll(std::chrono::milliseconds(2000));
      if (R.bTimedOut || R.Libraries != 1u) ++Bad;
      // When the library shut down, any sink that was created is destroyed.
      if (Probe->Destroys.load() > 0 && !Probe->DestroyDone.load()) bLibraryBeforeDestroy = true;
    });
    Sensor.join();
    Fatal.join();
    if (Probe->Destroys.load() > 1 || (Probe->Created.load() && Probe->Destroys.load() != 1) ||
        Probe->ShutdownEarly || Probe->Shutdowns.load() != 1 || bLibraryBeforeDestroy)
    {
      ++Bad;
    }
  }
  TestEqual(TEXT("30 runs: shutdown after the new sink's destroy, one destroy"),
      static_cast<int64>(Bad), static_cast<int64>(0));
  // The plain case, step by step: the fatal error waits for the entry being
  // created; the activation then finds the outputs stopped and destroys.
  RawSinkExit::FRegistry *Registry = new RawSinkExit::FRegistry();  // never freed
  std::atomic<bool> Destroyed{false};
  std::atomic<bool> ShutdownSawDestroyed{false};
  Registry->AddLibrary([&]() { ShutdownSawDestroyed = Destroyed.load(); });
  auto Entry = Registry->Reserve();
  std::atomic<bool> FinishReturned{false};
  RawSinkExit::FFinishResult R;
  std::thread Fatal([&]() {
    R = Registry->FinishAll(std::chrono::milliseconds(2000));
    FinishReturned = true;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  TestFalse(TEXT("the fatal error waits for the sink being created"), FinishReturned.load());
  TestFalse(TEXT("activation after the stop destroys"),
      Registry->Activate(Entry, nullptr, [&](void *) { Destroyed = true; }, nullptr));
  Fatal.join();
  TestTrue(TEXT("destroyed"), Destroyed.load());
  TestTrue(TEXT("shut down after it"), ShutdownSawDestroyed.load());
  TestFalse(TEXT("in time"), R.bTimedOut);
  TestTrue(TEXT("no reservation after the stop"), Registry->Reserve() == nullptr);
  return true;
}

#endif  // WITH_DEV_AUTOMATION_TESTS && WITH_ROS2
