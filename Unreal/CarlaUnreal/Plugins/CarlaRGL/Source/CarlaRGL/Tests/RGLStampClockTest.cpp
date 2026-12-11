// Copyright (c) 2026 RGL Integration for CARLA.
// Wall stamp mode of the UDP packets (RGLUdpStamp.h, FRGLBackendImpl).
// Logic (no world, no GPU): the span follows the ray count, capture ids belong to the run and run on across a jump
// of the stamp map, a dropped capture takes no id, a failed one leaves a gap and is counted, and the wall checks.
// Backend (game world, RGL library with the UDP extension): CreateSession refuses an older library (no UDP
// extension; or the UDP extension without the time offset API: a stub built with cc, or named by RGL_OLD_UDP_STUB)
// and a second output to the same destination; two sensors ticked in one frame take the frame's scene time, set
// their offsets before their graphs run, share k and o_c, and are recorded only once their runs are settled.

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_RGL)

#include <util/disable-ue4-macros.h>
#include "../RGLUdpStamp.h"
#include <util/enable-ue4-macros.h>

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <unistd.h>

namespace RGLStampClockTests
{
namespace fs = std::filesystem;

constexpr int64_t kSec = 1'000'000'000;
constexpr int64_t kMs = 1'000'000;
constexpr int64_t kW0 = 100 * kSec;   // wall clock of the first tick
constexpr int64_t kM0 = 1 * kSec;     // monotonic clock of the first tick

struct FTempDir
{
    fs::path Path;
    FTempDir()
    {
        static std::atomic<int> Counter{0};
        const fs::path Root = fs::temp_directory_path();
        for (int i = 0; i < 1000 && Path.empty(); ++i)
        {
            const fs::path P = Root / ("rgl_stamp_clock_test_" + std::to_string(::getpid()) + "_" +
                                       std::to_string(++Counter));
            std::error_code Ec;
            if (fs::create_directory(P, Ec)) Path = P;
        }
    }
    ~FTempDir()
    {
        std::error_code Ec;
        if (!Path.empty()) fs::remove_all(Path, Ec);
    }
};

static carla::ros2::StampClockConfig WallConfig(const fs::path& Dir)
{
    carla::ros2::StampClockConfig Cfg;
    Cfg.mode = carla::ros2::StampMode::Wall;
    Cfg.log_dir = Dir.string();
    Cfg.back_ns = 100'001'000;
    return Cfg;
}

static std::vector<std::string> ReadLines(const fs::path& P)
{
    std::ifstream In(P);
    std::vector<std::string> Out;
    std::string Line;
    while (std::getline(In, Line)) Out.push_back(Line);
    return Out;
}

static bool Has(const std::string& S, const std::string& Part) { return S.find(Part) != std::string::npos; }

// A stand-in for an older RGL library: the UDP extension is there (rgl_get_extension_info reports it), the time
// offset API (rgl_node_points_udp_publish_set_time_offset) is not.
static const char* const kOldUdpStubSource =
    "#include <stdint.h>\n"
    "int rgl_get_extension_info(int extension, int32_t* out_available)\n"
    "{ (void)extension; if (out_available) *out_available = 1; return 0; }\n"
    "int rgl_node_points_udp_publish(void** node, const void* model, int mode, const char* d, const char* s,\n"
    "                                int port) { (void)node; (void)model; (void)mode; (void)d; (void)s; (void)port;\n"
    "                                return 0; }\n";

// The older-library stub as a shared object: the file named by RGL_OLD_UDP_STUB when it is set, otherwise built
// from kOldUdpStubSource with the C compiler ($CC, or cc) into Dir. Empty, with the reason in Why, when there is
// none (the caller fails the test; it never passes without the stub).
[[maybe_unused]] static std::string OldUdpStub(const fs::path& Dir, std::string& Why)
{
    if (const char* Given = std::getenv("RGL_OLD_UDP_STUB"); Given && *Given)
    {
        std::error_code Ec;
        if (!fs::is_regular_file(Given, Ec))
        {
            Why = std::string("RGL_OLD_UDP_STUB=") + Given + " is not a file";
            return {};
        }
        return Given;
    }
    const fs::path Src = Dir / "rgl_udp_ext_without_time_offset.c";
    const fs::path So = Dir / "librgl_udp_ext_without_time_offset.so";
    const fs::path Log = Dir / "rgl_udp_ext_without_time_offset.log";
    {
        std::ofstream Out(Src);
        Out << kOldUdpStubSource;
        if (!Out)
        {
            Why = "cannot write " + Src.string();
            return {};
        }
    }
    const char* Cc = std::getenv("CC");
    const std::string Cmd = std::string(Cc && *Cc ? Cc : "cc") + " -shared -fPIC -o '" + So.string() + "' '" +
                            Src.string() + "' > '" + Log.string() + "' 2>&1";
    const int Rc = std::system(Cmd.c_str());
    std::error_code Ec;
    if (Rc != 0 || !fs::is_regular_file(So, Ec))
    {
        std::ifstream In(Log);
        const std::string Out((std::istreambuf_iterator<char>(In)), std::istreambuf_iterator<char>());
        Why = "could not build the older-library stub (" + Cmd + ", status " + std::to_string(Rc) +
              "); set RGL_OLD_UDP_STUB to a prebuilt one: " + Out;
        return {};
    }
    return So.string();
}

// The first model of the table, dual return (the usual configuration): 1800 packets for 1800 x 128 rays.
static RGLUdpStamp::FPacketTiming Timing128Dual() { return *RGLUdpStamp::FindTiming("HesaiPandar128E4X", true); }
constexpr int64_t kRays128 = 128 * 1800;

static RGLUdpStamp::FWallUdpRequest GoodRequest()
{
    RGLUdpStamp::FWallUdpRequest Q;
    Q.bExtensionAvailable = true;
    Q.bOffsetApiAvailable = true;
    Q.Model = "HesaiPandar128E4X";
    Q.ReturnModeLower = "last_strongest";
    Q.bFov360 = true;
    Q.bReturnModeSupported = true;
    Q.bDualEffective = true;
    Q.Port = 2321;
    return Q;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSpanFollowsTheRayCountTest, "CarlaRGL.StampClock.SpanFollowsTheRayCount",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FSpanFollowsTheRayCountTest::RunTest(const FString& Parameters)
{
    // The nominal configurations give the table of the packet times (min/max of d + f).
    const RGLUdpStamp::FSpan A = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128);
    TestEqual(TEXT("128 dual: min d"), static_cast<int64>(A.MinD), static_cast<int64>(0));
    TestEqual(TEXT("128 dual: min d+f"), static_cast<int64>(A.MinDF), static_cast<int64>(45'724));
    TestEqual(TEXT("128 dual: max d+f"), static_cast<int64>(A.MaxDF), static_cast<int64>(100'040'126));
    const RGLUdpStamp::FSpan B = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiPandar128E4X", false), kRays128);
    TestEqual(TEXT("128 single: min d"), static_cast<int64>(B.MinD), static_cast<int64>(55'556));
    TestEqual(TEXT("128 single: min d+f"), static_cast<int64>(B.MinDF), static_cast<int64>(45'724));
    TestEqual(TEXT("128 single: max d+f"), static_cast<int64>(B.MaxDF), static_cast<int64>(100'040'126));
    const RGLUdpStamp::FSpan C = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiQT128C2X", true), 96 * 900);
    TestEqual(TEXT("second model dual: max d+f"), static_cast<int64>(C.MaxDF), static_cast<int64>(100'052'965));
    const RGLUdpStamp::FSpan D = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiQT128C2X", false), 96 * 900);
    TestEqual(TEXT("second model single: max d+f"), static_cast<int64>(D.MaxDF), static_cast<int64>(99'997'410));
    const RGLUdpStamp::FSpan E =
        *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiPandar128E4XHighRes", true), 96 * 3600);
    TestEqual(TEXT("high resolution dual: max d+f"), static_cast<int64>(E.MaxDF), static_cast<int64>(100'040'126));
    // Half the rays (e.g. twice the azimuth step): half the packets, the span ends about 50 ms earlier.
    const RGLUdpStamp::FSpan H = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128 / 2);
    TestEqual(TEXT("900 packets: max d+f"), static_cast<int64>(H.MaxDF), static_cast<int64>(899 * 55'556 + 94'882));
    TestFalse(TEXT("no rays: no span"), RGLUdpStamp::SpanFor(Timing128Dual(), 0).has_value());
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCaptureIdsRunOnAcrossAJumpTest, "CarlaRGL.StampClock.CaptureIdsRunOnAcrossAJump",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FCaptureIdsRunOnAcrossAJumpTest::RunTest(const FString& Parameters)
{
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 12);
    std::string Error;
    if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
    const RGLUdpStamp::FSpan Span = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128);
    const std::string Name = "udp-127.0.0.1-2321";

    auto Sent = [&](int64_t TBase) {
        const RGLUdpStamp::FCapture C = RGLUdpStamp::Prepare(Rt, 1, Name, TBase, Span);
        RGLUdpStamp::Commit(Rt, C);
        return C;
    };
    TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 1, 50 * kMs, kW0, kM0).has_value());
    const RGLUdpStamp::FCapture C1 = Sent(50 * kMs);
    // The wall clock is 200 ms ahead at tick 2 (more than the 50 ms step): a forward jump at the head of interval 2.
    TestTrue(TEXT("tick 2"), Rt.OnTickAt(1, 2, 75 * kMs, kW0 + 225 * kMs, kM0 + 25 * kMs).has_value());
    const RGLUdpStamp::FCapture C2 = Sent(75 * kMs);
    TestTrue(TEXT("tick 3"), Rt.OnTickAt(1, 3, 100 * kMs, kW0 + 250 * kMs, kM0 + 50 * kMs).has_value());
    // A capture whose output failed after it took its id: no line, a gap, counted.
    const RGLUdpStamp::FCapture Failed = RGLUdpStamp::Prepare(Rt, 1, Name, 100 * kMs, Span);
    RGLUdpStamp::Fail(Rt, Failed);
    const RGLUdpStamp::FCapture C4 = Sent(100 * kMs);
    TestTrue(TEXT("all sent"), C1.bSend && C2.bSend && Failed.bSend && C4.bSend);
    TestEqual(TEXT("o_c after the jump = o_c before + 200 ms"), static_cast<int64>(C2.OffsetNs),
              static_cast<int64>(C1.OffsetNs + 200 * kMs));
    TestEqual(TEXT("the failed capture took id 3"), static_cast<int64>(Failed.Record.capture_id), static_cast<int64>(3));

    // A new episode: simulation time restarts at 50 ms, so s_min = 50 ms - back_ns < 0. A capture based before
    // s_min is dropped (episode_drop) and takes no id; the next one continues the ids.
    TestTrue(TEXT("tick 4 (episode 2)"), Rt.OnTickAt(2, 4, 50 * kMs, kW0 + 275 * kMs, kM0 + 75 * kMs).has_value());
    const RGLUdpStamp::FCapture Dropped = RGLUdpStamp::Prepare(Rt, 2, Name, -60 * kMs, Span);
    TestFalse(TEXT("capture before s_min is not sent"), Dropped.bSend);
    RGLUdpStamp::Commit(Rt, Dropped);   // no-op for a dropped capture
    RGLUdpStamp::Fail(Rt, Dropped);     // no-op as well
    const RGLUdpStamp::FCapture C5 = RGLUdpStamp::Prepare(Rt, 2, Name, 50 * kMs, Span);
    TestTrue(TEXT("capture at s_0 is sent"), C5.bSend);
    RGLUdpStamp::Commit(Rt, C5);
    // The new episode starts strictly after the latest point time sent in the old one.
    TestTrue(TEXT("after the old episode"), 50 * kMs + C5.OffsetNs > 100 * kMs + C4.OffsetNs + Span.MaxDF);

    TestTrue(TEXT("finish"), Rt.Finish(&Error));
    const std::vector<std::string> Captures = ReadLines(Dir.Path / "captures.log");
    TestEqual(TEXT("captures.log lines"), static_cast<int32>(Captures.size()), 4);
    const int Ids[] = {1, 2, 4, 5};
    for (size_t i = 0; i < Captures.size() && i < 4; ++i)
    {
        TestTrue(*FString::Printf(TEXT("line %d: capture_id %d"), static_cast<int32>(i), Ids[i]),
                 Has(Captures[i], " capture_id=" + std::to_string(Ids[i]) + " "));
    }
    const std::vector<std::string> Final = ReadLines(Dir.Path / "final");
    TestEqual(TEXT("final"), static_cast<int32>(Final.size()), 1);
    if (Final.size() == 1u)
    {
        TestTrue(TEXT("one jump"), Has(Final[0], " count_jump=1"));
        TestTrue(TEXT("one episode_drop"), Has(Final[0], " count_episode_drop=1"));
        TestTrue(TEXT("one capture_failed"), Has(Final[0], " count_capture_failed=1"));
        TestTrue(TEXT("four captures"), Has(Final[0], " captures_udp-127.0.0.1-2321=4"));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FWallChecksTest, "CarlaRGL.StampClock.WallChecks",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FWallChecksTest::RunTest(const FString& Parameters)
{
    TestTrue(TEXT("supported request: accepted"), RGLUdpStamp::CheckWallSupport(GoodRequest()).empty());
    RGLUdpStamp::FWallUdpRequest Q = GoodRequest();
    Q.bExtensionAvailable = false;
    TestFalse(TEXT("no UDP extension: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.bOffsetApiAvailable = false;
    TestFalse(TEXT("no time offset API: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.Model = "";
    TestFalse(TEXT("no model: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.bFov360 = false;
    TestFalse(TEXT("not 360 deg: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.bReturnModeSupported = false;
    TestFalse(TEXT("unsupported return mode: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.Model = "VelodyneVLP16";
    Q.ReturnModeLower = "strongest";
    TestFalse(TEXT("model without packet timing: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.bDestinationInUse = true;
    TestFalse(TEXT("second output to one destination: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q = GoodRequest();
    Q.Model = "HesaiQT128C2X";
    Q.ReturnModeLower = "";
    Q.bDualEffective = false;
    TestTrue(TEXT("second model, default return mode: accepted"), RGLUdpStamp::CheckWallSupport(Q).empty());
    // A dual mode that runs as single (no beam divergence) is judged by the mode it runs with.
    Q = GoodRequest();
    Q.Model = "HesaiPandar128E4XHighRes";
    Q.bDualEffective = true;
    TestTrue(TEXT("high resolution, dual: accepted"), RGLUdpStamp::CheckWallSupport(Q).empty());
    Q.bDualEffective = false;
    TestFalse(TEXT("high resolution, dual falling back to single: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
    // The sender keeps the low 16 bits of the port: only 1..65535 names the port the packets go to.
    for (const int32_t Port : {0, -1, 65536, 67857})
    {
        Q = GoodRequest();
        Q.Port = Port;
        TestFalse(*FString::Printf(TEXT("port %d: refused"), static_cast<int32>(Port)),
                  RGLUdpStamp::CheckWallSupport(Q).empty());
    }
    for (const int32_t Port : {1, 65535})
    {
        Q = GoodRequest();
        Q.Port = Port;
        TestTrue(*FString::Printf(TEXT("port %d: accepted"), static_cast<int32>(Port)),
                 RGLUdpStamp::CheckWallSupport(Q).empty());
    }
    return true;
}
}  // namespace RGLStampClockTests

// ---- Backend: CreateSession and the tick path (needs the game world and RGL with the UDP extension) ----
// RGL_STAMP_CLOCK_TEST_LOGIC_ONLY: builds only the logic tests above (outside the engine).
#if !defined(RGL_STAMP_CLOCK_TEST_LOGIC_ONLY)

#include <util/ue-header-guard-begin.h>
#include "Engine/World.h"
#include <util/ue-header-guard-end.h>

#include "../RGLBackendImpl.h"
#include "../RGLDynLoader.h"
#include "../RGLSceneManager.h"
#include "RGLSceneTestUtil.h"

namespace RGLStampClockTests
{
constexpr int32 kFirings = 1799;   // odd: the dual and the single packet counts give different R_hi

// A 128-channel lidar with UDP output (kFirings firings per 0.1 s revolution), sending to 127.0.0.1:Port. Dual
// return (last_strongest) runs as dual only with beam divergence; without it RGL falls back to single.
static FRGLSessionConfig UdpConfig(int32 Port, bool bBeamDivergence = true)
{
    FRGLSessionConfig Config;
    FLidarDescription& D = Config.LidarDesc;
    D.Channels = 128;
    D.Range = 5000.f;
    D.PointsPerSecond = 128 * kFirings * 10;
    D.RotationFrequency = 10.f;
    D.UpperFovLimit = 15.f;
    D.LowerFovLimit = -25.f;
    D.HorizontalFov = 360.f;
    D.BeamDivergenceH = bBeamDivergence ? 0.1f : 0.f;
    D.BeamDivergenceV = bBeamDivergence ? 0.1f : 0.f;
    D.RglLidarModelName = TEXT("HesaiPandar128E4X");
    D.ReturnMode = TEXT("last_strongest");
    D.UdpEnabled = true;
    D.UdpSourceIp = TEXT("127.0.0.1");
    D.UdpDestIp = TEXT("127.0.0.1");
    D.UdpDestPort = Port;
    return Config;
}

// Resolves the UDP extension's entry points from another shared object for the test's scope.
struct FUdpSymbolsFrom
{
    bool bOk;
    explicit FUdpSymbolsFrom(const char* LibPath) : bOk(RGLDynLoader::UseUdpSymbolsFromForTest(LibPath)) {}
    ~FUdpSymbolsFrom() { RGLDynLoader::UseUdpSymbolsFromForTest(nullptr); }
};

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCreateSessionRefusesTest, "CarlaRGL.StampClock.CreateSessionRefuses",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FCreateSessionRefusesTest::RunTest(const FString& Parameters)
{
    UWorld* World = RGLSceneTestUtil::GetGameWorld();
    if (!TestNotNull(TEXT("game world"), World)) return false;
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    // The refusals below are logged as errors: no UDP extension, no time offset API, port, second output to one
    // destination.
    AddExpectedErrorPlain(TEXT("refused in wall stamp mode"), EAutomationExpectedErrorFlags::Contains, 4);
    // Sim mode with the older library keeps today's warning.
    AddExpectedErrorPlain(TEXT("RGL_EXTENSION_UDP not present"), EAutomationExpectedErrorFlags::Contains, 1);

    // An older library: the entry points resolved, by the loader's own resolution, from a real shared object that
    // has neither of them (the C library).
    {
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 21);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
        FRGLBackendImpl Backend;
        FUdpSymbolsFrom Old("libc.so.6");
        if (!TestTrue(TEXT("libc opened"), Old.bOk)) return false;
        TestFalse(TEXT("older library: no time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable());
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(47201), World);
        TestTrue(*FString::Printf(TEXT("older library: fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())),
                 Has(Fatal, "no UDP extension"));
        if (H)
        {
            TestFalse(TEXT("older library: no UDP node"), static_cast<FRGLSession*>(H)->bUdpActive);
            Backend.DestroySession(H);
        }
        Backend.SetStampClock(nullptr, 0);
    }

    // An older library with the UDP extension but without the time offset API: a real shared object loaded by the
    // loader's own resolution; the wall start is refused for the missing offset API.
    {
        std::string Why;
        const std::string Stub = OldUdpStub(Dir.Path, Why);
        if (Stub.empty())
        {
            AddError(FString::Printf(TEXT("older library stub unavailable: %s"), UTF8_TO_TCHAR(Why.c_str())));
            return false;
        }
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 24);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why2) { Fatal = Why2; });
        FRGLBackendImpl Backend;
        FUdpSymbolsFrom Old(Stub.c_str());
        if (!TestTrue(*FString::Printf(TEXT("stub opened (%s)"), UTF8_TO_TCHAR(Stub.c_str())), Old.bOk)) return false;
        int32_t UdpAvailable = 0;
        TestTrue(TEXT("stub: UDP extension reported"),
                 rgl_get_extension_info(RGL_EXTENSION_UDP, &UdpAvailable) == RGL_SUCCESS && UdpAvailable != 0);
        TestFalse(TEXT("stub: no time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable());
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(47204), World);
        TestTrue(*FString::Printf(TEXT("no offset API: fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())),
                 Has(Fatal, "no rgl_node_points_udp_publish_set_time_offset"));
        TestFalse(TEXT("no offset API: not refused for the extension"), Has(Fatal, "no UDP extension"));
        if (H)
        {
            TestFalse(TEXT("no offset API: no UDP node"), static_cast<FRGLSession*>(H)->bUdpActive);
            TestFalse(TEXT("no offset API: not in wall stamp mode"), static_cast<FRGLSession*>(H)->bUdpWallStamp);
            Backend.DestroySession(H);
        }
        Backend.SetStampClock(nullptr, 0);
    }

    // Sim mode (no StampClock): an older library keeps today's behaviour (a warning, no fatal).
    {
        FRGLBackendImpl Backend;
        FUdpSymbolsFrom Old("libc.so.6");
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(47202), World);
        TestNotNull(TEXT("sim: session created"), H);
        if (H) Backend.DestroySession(H);
    }

    // The library as loaded must have the UDP extension with the offset API for the rest.
    if (!TestTrue(TEXT("library has the UDP time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable())) return false;

    // A port outside 1..65535 (the sender would use its low 16 bits: 67857 -> 2321).
    {
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 22);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
        FRGLBackendImpl Backend;
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(67857), World);
        TestTrue(*FString::Printf(TEXT("port 67857: fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())),
                 Has(Fatal, "outside 1..65535"));
        if (H) Backend.DestroySession(H);
        Backend.SetStampClock(nullptr, 0);
    }

    // A second wall output to the same destination is refused (the receiver cannot tell them apart).
    {
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 23);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
        FRGLBackendImpl Backend;
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionHandle H1 = Backend.CreateSession(UdpConfig(47203), World);
        TestTrue(TEXT("first output: accepted"), Fatal.empty() && H1 && static_cast<FRGLSession*>(H1)->bUdpWallStamp);
        FRGLSessionHandle H2 = Backend.CreateSession(UdpConfig(47203), World);
        TestTrue(*FString::Printf(TEXT("second output: fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())),
                 Has(Fatal, "same address and port"));
        if (H2) Backend.DestroySession(H2);
        if (H1) Backend.DestroySession(H1);
        Backend.SetStampClock(nullptr, 0);
    }
    return true;
}

// max(d + f) of a capture of Rays rays of the 128-channel model, from the return count the graph runs with.
static int64_t ExpectedMaxDF(int64_t Rays, bool bDual)
{
    if (bDual)
    {
        const int64_t Packets = (Rays * 2 + 255) / 256;   // one firing per packet
        return (Packets - 1) * 55'556 + 94'882;
    }
    const int64_t Packets = (Rays + 255) / 256;           // two firings per packet
    return 55'556 + (Packets - 1) * 111'112 + 94'882;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwoSensorsShareTheFrameTest, "CarlaRGL.StampClock.TwoSensorsShareTheFrame",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTwoSensorsShareTheFrameTest::RunTest(const FString& Parameters)
{
    UWorld* World = RGLSceneTestUtil::GetGameWorld();
    if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("library has the UDP time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable())) return false;
    // The single variant's two sessions fall back from dual to single (no beam divergence).
    AddExpectedErrorPlain(TEXT("Falling back to single return"), EAutomationExpectedErrorFlags::Contains, 2);

    struct FStep { std::string Step; int64_t A; int64_t B; };
    for (const bool bDual : {true, false})
    {
        const FString V = bDual ? TEXT("dual") : TEXT("single");
        FTempDir Dir;
        if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), bDual ? 31 : 32);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
        std::string Error;
        if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
        // Tick 2 with the wall clock 10 ms ahead: the offset slews within interval 1 = (50 ms, 75 ms].
        TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 10, 50 * kMs, kW0, kM0).has_value());
        TestTrue(TEXT("tick 2"), Rt.OnTickAt(1, 11, 75 * kMs, kW0 + 35 * kMs, kM0 + 25 * kMs).has_value());

        std::vector<FStep> Steps;
        // Every real scene time setting (rgl_scene_set_time), with its value.
        RGLDynLoader::SetSceneTimeTraceForTest([&](uint64_t Ns) { Steps.push_back({"scene_set", static_cast<int64_t>(Ns), 0}); });
        int64_t Rays = 0;
        {
            FRGLBackendImpl Backend;   // destroyed before Rt
            Backend.SetUdpStampTraceForTest([&](const char* Step, int64_t A, int64_t B) { Steps.push_back({Step, A, B}); });
            Backend.SetStampClock(&Rt, 1);
            FRGLSessionHandle H1 = Backend.CreateSession(UdpConfig(bDual ? 47211 : 47221, bDual), World);
            FRGLSessionHandle H2 = Backend.CreateSession(UdpConfig(bDual ? 47212 : 47222, bDual), World);
            if (!TestTrue(*(V + TEXT(": two wall UDP sessions")), H1 && H2 && Fatal.empty()))
            {
                RGLDynLoader::SetSceneTimeTraceForTest(nullptr);
                return false;
            }
            FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
            const FTransform Tf1(FRotator::ZeroRotator, FVector(-100000.f, -380000.f, RGLSceneTestUtil::kZ));
            const FTransform Tf2(FRotator::ZeroRotator, FVector(-100000.f, -380500.f, RGLSceneTestUtil::kZ));
            float Angle1 = 0.f, Angle2 = 0.f;

            // Frame 1: the first sensor's Update sets the scene time; the second sensor is given another simulation
            // time but, in the same frame, must reuse the first one's (and not set the scene time again).
            Steps.clear();
            SM.AllowUpdateThisFrame_ForTest();
            Backend.SetSimulationTime(0.0625);
            Backend.Tick(H1, Tf1, 0.1f, Angle1, false, false);
            Backend.SetSimulationTime(0.0700);
            Backend.Tick(H2, Tf2, 0.1f, Angle2, false, false);
            const std::vector<FStep> Frame1 = Steps;
            TestTrue(*(V + TEXT(": not recorded before the runs are settled")),
                     ReadLines(Dir.Path / "captures.log").empty());

            // Frame 2 (the frame guard released as a new frame would): the captures of frame 1 are settled before
            // the scene time is set again.
            Steps.clear();
            SM.AllowUpdateThisFrame_ForTest();
            Backend.SetSimulationTime(0.0725);
            Backend.Tick(H1, Tf1, 0.1f, Angle1, false, false);
            Backend.Tick(H2, Tf2, 0.1f, Angle2, false, false);
            const std::vector<FStep> Frame2 = Steps;
            Backend.FlushUdpCaptures();
            Rays = static_cast<FRGLSession*>(H1)->CachedTotalRays;

            // Frame 1: exactly one scene time setting, 62.5 ms; both sensors use it; offset before run. (A commit of
            // sensor 1's capture may come in between if something synchronizes all graphs; it is counted below.)
            const int64_t T1 = 62'500'000;
            std::vector<std::string> Names1;
            std::vector<FStep> Frame1NoCommit;
            int32 Commits = 0;
            for (const FStep& S : Frame1)
            {
                if (S.Step == "commit") { ++Commits; continue; }
                Names1.push_back(S.Step);
                Frame1NoCommit.push_back(S);
            }
            const std::vector<std::string> Want1 = {"scene_set", "scene_time", "offset", "run", "scene_time", "offset", "run"};
            TestTrue(*(V + TEXT(": frame 1 steps (one scene_set, then scene_time/offset/run per sensor)")), Names1 == Want1);
            if (Names1 == Want1)
            {
                const std::vector<FStep>& F1 = Frame1NoCommit;
                TestEqual(*(V + TEXT(": scene_set value")), static_cast<int64>(F1[0].A), static_cast<int64>(T1));
                TestEqual(*(V + TEXT(": sensor 1 base")), static_cast<int64>(F1[1].A), static_cast<int64>(T1));
                TestEqual(*(V + TEXT(": sensor 2 base = sensor 1's")), static_cast<int64>(F1[4].A), static_cast<int64>(T1));
                const carla::ros2::StampLookup L =
                    Rt.WithClock([&](carla::ros2::StampClock& C) { return C.Lookup(T1); });
                TestEqual(*(V + TEXT(": k")), static_cast<int64>(F1[2].A), static_cast<int64>(L.k));
                TestEqual(*(V + TEXT(": k of sensor 2")), static_cast<int64>(F1[5].A), static_cast<int64>(L.k));
                TestEqual(*(V + TEXT(": o_c")), static_cast<int64>(F1[2].B), static_cast<int64>(L.stamp_ns - T1));
                TestEqual(*(V + TEXT(": o_c of sensor 2")), static_cast<int64>(F1[5].B), static_cast<int64>(F1[2].B));
                TestEqual(*(V + TEXT(": interval 1 (with the slew)")), static_cast<int64>(L.k), static_cast<int64>(1));
            }
            // Frame 2: both frame-1 captures are committed before the scene time is set again.
            size_t SceneSet2 = Frame2.size();
            for (size_t i = 0; i < Frame2.size(); ++i)
            {
                if (Frame2[i].Step == "scene_set" && SceneSet2 == Frame2.size()) SceneSet2 = i;
                if (Frame2[i].Step == "commit" && i < SceneSet2) ++Commits;
            }
            TestTrue(*(V + TEXT(": frame 2 sets the scene time")), SceneSet2 < Frame2.size());
            TestEqual(*(V + TEXT(": frame-1 captures committed before frame 2's scene_set")), static_cast<int32>(Commits), 2);

            Backend.DestroySession(H1);
            Backend.DestroySession(H2);
            Backend.SetStampClock(nullptr, 0);
        }
        RGLDynLoader::SetSceneTimeTraceForTest(nullptr);

        TestEqual(*(V + TEXT(": rays")), static_cast<int64>(Rays), static_cast<int64>(128 * kFirings));
        const std::vector<std::string> Captures = ReadLines(Dir.Path / "captures.log");
        TestEqual(*(V + TEXT(": captures.log lines")), static_cast<int32>(Captures.size()), 4);
        const int32 P1 = bDual ? 47211 : 47221;
        const std::string R1 = " r_hi_ns=" + std::to_string(62'500'000 + ExpectedMaxDF(Rays, bDual)) + " ";
        bool bFound = false;
        for (const std::string& Line : Captures)
        {
            if (Has(Line, " lidar=udp-127.0.0.1-" + std::to_string(P1) + " capture_id=1 "))
            {
                bFound = true;
                TestTrue(*(V + TEXT(": R_hi from the packets the graph sends (") + UTF8_TO_TCHAR(Line.c_str()) + TEXT(")")),
                         Has(Line, R1));
            }
        }
        TestTrue(*(V + TEXT(": sensor 1, capture 1 recorded")), bFound);
        TestTrue(*(V + FString::Printf(TEXT(": no fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str()))), Fatal.empty());
    }
    return true;
}
}  // namespace RGLStampClockTests
#endif  // !RGL_STAMP_CLOCK_TEST_LOGIC_ONLY
#endif
