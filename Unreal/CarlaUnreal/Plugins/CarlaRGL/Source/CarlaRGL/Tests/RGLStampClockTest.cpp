// Copyright (c) 2026 RGL Integration for CARLA.
// Wall stamp mode of the UDP packets (RGLUdpStamp.h, FRGLBackendImpl).
// Logic (no world, no GPU): the span follows the ray count, capture ids belong to the run and run on across a jump
// of the stamp map, a dropped capture takes no id, a failed one leaves a gap and is counted, a capture line names the
// UDP sequence numbers of its packets (only those of its own capture, at least one), and the wall checks.
// Backend (game world, RGL library with the UDP extension): CreateSession refuses an older library (no UDP
// extension; the UDP extension without the time offset API; or with it but without the sequence range API: stubs
// built with cc, or named by RGL_OLD_UDP_STUB / RGL_OLD_UDP_STUB_NO_SEQUENCE) and a second output to the same
// destination; two sensors ticked in one frame take the frame's scene time, set their offsets before their graphs
// run, share k and o_c, are recorded only once their runs are settled, and their lines name consecutive ranges of
// UDP sequence numbers, one per packet sent; a sensor spawned again to the same destination continues the numbering.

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
static bool EndsWith(const std::string& S, const std::string& Tail)
{
    return S.size() >= Tail.size() && S.compare(S.size() - Tail.size(), Tail.size(), Tail) == 0;
}

// A stand-in for an older RGL library: the UDP extension is there (rgl_get_extension_info reports it), the time
// offset API (rgl_node_points_udp_publish_set_time_offset) is not.
static const char* const kOldUdpStubSource =
    "#include <stdint.h>\n"
    "int rgl_get_extension_info(int extension, int32_t* out_available)\n"
    "{ (void)extension; if (out_available) *out_available = 1; return 0; }\n"
    "int rgl_node_points_udp_publish(void** node, const void* model, int mode, const char* d, const char* s,\n"
    "                                int port) { (void)node; (void)model; (void)mode; (void)d; (void)s; (void)port;\n"
    "                                return 0; }\n";

// A stand-in for a library between the two: it has the time offset API, not the sequence range API
// (rgl_node_points_udp_publish_get_sequence_range).
static const char* const kNoSequenceUdpStubSource =
    "#include <stdint.h>\n"
    "int rgl_get_extension_info(int extension, int32_t* out_available)\n"
    "{ (void)extension; if (out_available) *out_available = 1; return 0; }\n"
    "int rgl_node_points_udp_publish(void** node, const void* model, int mode, const char* d, const char* s,\n"
    "                                int port) { (void)node; (void)model; (void)mode; (void)d; (void)s; (void)port;\n"
    "                                return 0; }\n"
    "int rgl_node_points_udp_publish_set_time_offset(void* node, uint64_t capture_id, int64_t offset_ns)\n"
    "{ (void)node; (void)capture_id; (void)offset_ns; return 0; }\n";

// An older-library stub as a shared object: the file named by the environment variable EnvVar when it is set,
// otherwise built from Source with the C compiler ($CC, or cc) into Dir as lib<Name>.so. Empty, with the reason in
// Why, when there is none (the caller fails the test; it never passes without the stub).
[[maybe_unused]] static std::string UdpStub(const fs::path& Dir, const char* EnvVar, const std::string& Name,
                                            const char* Source, std::string& Why)
{
    if (const char* Given = std::getenv(EnvVar); Given && *Given)
    {
        std::error_code Ec;
        if (!fs::is_regular_file(Given, Ec))
        {
            Why = std::string(EnvVar) + "=" + Given + " is not a file";
            return {};
        }
        return Given;
    }
    const fs::path Src = Dir / (Name + ".c");
    const fs::path So = Dir / ("lib" + Name + ".so");
    const fs::path Log = Dir / (Name + ".log");
    {
        std::ofstream Out(Src);
        Out << Source;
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
              "); set " + EnvVar + " to a prebuilt one: " + Out;
        return {};
    }
    return So.string();
}

// The UDP extension without the time offset API.
[[maybe_unused]] static std::string OldUdpStub(const fs::path& Dir, std::string& Why)
{
    return UdpStub(Dir, "RGL_OLD_UDP_STUB", "rgl_udp_ext_without_time_offset", kOldUdpStubSource, Why);
}

// The UDP extension with the time offset API, without the sequence range API.
[[maybe_unused]] static std::string NoSequenceUdpStub(const fs::path& Dir, std::string& Why)
{
    return UdpStub(Dir, "RGL_OLD_UDP_STUB_NO_SEQUENCE", "rgl_udp_ext_without_sequence_range",
                   kNoSequenceUdpStubSource, Why);
}

// The first model of the table, dual return (the usual configuration): 1800 packets for 1800 x 128 rays.
static RGLUdpStamp::FPacketTiming Timing128Dual() { return *RGLUdpStamp::FindTiming("HesaiPandar128E4X", true); }
constexpr int64_t kRays128 = 128 * 1800;

static RGLUdpStamp::FWallUdpRequest GoodRequest()
{
    RGLUdpStamp::FWallUdpRequest Q;
    Q.bExtensionAvailable = true;
    Q.bOffsetApiAvailable = true;
    Q.bSequenceApiAvailable = true;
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
    // The nominal configurations give the table of the packet times (min/max of d + f). Packet k is at
    // d_k = floor((FirstNum + k * SpacingNum) / Den) (UDP extension PacketTimeLayout); f is unchanged.
    // 128 dual: 1800 packets, FirstNum 0, SpacingNum 1e8, Den 1800: max d = floor(1799e8 / 1800) = 99,944,444.
    const RGLUdpStamp::FSpan A = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128);
    TestEqual(TEXT("128 dual: min d"), static_cast<int64>(A.MinD), static_cast<int64>(0));
    TestEqual(TEXT("128 dual: min d+f"), static_cast<int64>(A.MinDF), static_cast<int64>(45'724));
    TestEqual(TEXT("128 dual: max d+f"), static_cast<int64>(A.MaxDF), static_cast<int64>(100'039'326));  // 99,944,444 + 94,882
    // 128 single: 900 packets, FirstNum 1e8, SpacingNum 2e8, Den 1800: min d = floor(1e8 / 1800) = 55,555,
    // max d = floor((1e8 + 899 * 2e8) / 1800) = floor(1799e8 / 1800) = 99,944,444.
    const RGLUdpStamp::FSpan B = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiPandar128E4X", false), kRays128);
    TestEqual(TEXT("128 single: min d"), static_cast<int64>(B.MinD), static_cast<int64>(55'555));
    TestEqual(TEXT("128 single: min d+f"), static_cast<int64>(B.MinDF), static_cast<int64>(45'723));  // 55,555 - 9,832
    TestEqual(TEXT("128 single: max d+f"), static_cast<int64>(B.MaxDF), static_cast<int64>(100'039'326));
    // Second model (Den 1, unchanged): dual 899 * 111,110 + 165,075 = 100,052,965; single 449 * 222,220 + 220,630.
    const RGLUdpStamp::FSpan C = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiQT128C2X", true), 96 * 900);
    TestEqual(TEXT("second model dual: max d+f"), static_cast<int64>(C.MaxDF), static_cast<int64>(100'052'965));
    const RGLUdpStamp::FSpan D = *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiQT128C2X", false), 96 * 900);
    TestEqual(TEXT("second model single: max d+f"), static_cast<int64>(D.MaxDF), static_cast<int64>(99'997'410));
    // High resolution dual: 3600 packets, SpacingNum 1e8, Den 3600: max d = floor(3599e8 / 3600) = 99,972,222.
    const RGLUdpStamp::FSpan E =
        *RGLUdpStamp::SpanFor(*RGLUdpStamp::FindTiming("HesaiPandar128E4XHighRes", true), 96 * 3600);
    TestEqual(TEXT("high resolution dual: max d+f"), static_cast<int64>(E.MaxDF), static_cast<int64>(100'039'326));  // + 67,104
    // Half the rays (e.g. twice the azimuth step): half the packets, the span ends about 50 ms earlier.
    const RGLUdpStamp::FSpan H = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128 / 2);
    TestEqual(TEXT("900 packets: max d+f"), static_cast<int64>(H.MaxDF), static_cast<int64>(50'039'326));  // floor(899e8 / 1800) = 49,944,444, + 94,882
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
        RGLUdpStamp::FCapture C = RGLUdpStamp::Prepare(Rt, 1, Name, TBase, Span, 1800);
        if (C.bSend)
        {
            TestTrue(TEXT("packets named"),
                     RGLUdpStamp::AttachUdpSequence(C, C.Record.capture_id, C.SeqFirst, C.SeqCount).empty());
        }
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
    const RGLUdpStamp::FCapture Failed = RGLUdpStamp::Prepare(Rt, 1, Name, 100 * kMs, Span, 1800);
    RGLUdpStamp::Fail(Rt, Failed);
    const RGLUdpStamp::FCapture C4 = Sent(100 * kMs);
    TestTrue(TEXT("all sent"), C1.bSend && C2.bSend && Failed.bSend && C4.bSend);
    TestEqual(TEXT("o_c after the jump = o_c before + 200 ms"), static_cast<int64>(C2.OffsetNs),
              static_cast<int64>(C1.OffsetNs + 200 * kMs));
    TestEqual(TEXT("the failed capture took id 3"), static_cast<int64>(Failed.Record.capture_id), static_cast<int64>(3));

    // A new episode: simulation time restarts at 50 ms, so s_min = 50 ms - back_ns < 0. A capture based before
    // s_min is dropped (episode_drop) and takes no id; the next one continues the ids.
    TestTrue(TEXT("tick 4 (episode 2)"), Rt.OnTickAt(2, 4, 50 * kMs, kW0 + 275 * kMs, kM0 + 75 * kMs).has_value());
    const RGLUdpStamp::FCapture Dropped = RGLUdpStamp::Prepare(Rt, 2, Name, -60 * kMs, Span, 1800);
    TestFalse(TEXT("capture before s_min is not sent"), Dropped.bSend);
    RGLUdpStamp::Commit(Rt, Dropped);   // no-op for a dropped capture
    RGLUdpStamp::Fail(Rt, Dropped);     // no-op as well
    RGLUdpStamp::FCapture C5 = RGLUdpStamp::Prepare(Rt, 2, Name, 50 * kMs, Span, 1800);
    TestTrue(TEXT("capture at s_0 is sent"), C5.bSend);
    TestTrue(TEXT("packets of capture 5 named"), RGLUdpStamp::AttachUdpSequence(C5, 5, C5.SeqFirst, 1800).empty());
    // One UDP numbering per destination for the run: the failed capture's numbers are not given again, a dropped
    // capture takes none, and the new episode continues.
    const uint32_t Firsts[] = {C1.SeqFirst, C2.SeqFirst, Failed.SeqFirst, C4.SeqFirst, C5.SeqFirst};
    for (int i = 0; i < 5; ++i)
    {
        TestEqual(*FString::Printf(TEXT("sequence of the capture with id %d"), i + 1), static_cast<int64>(Firsts[i]),
                  static_cast<int64>(1 + 1800 * i));
    }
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
    Q.bSequenceApiAvailable = false;
    TestFalse(TEXT("no sequence range API: refused"), RGLUdpStamp::CheckWallSupport(Q).empty());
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCaptureNamesItsPacketsTest, "CarlaRGL.StampClock.CaptureNamesItsPackets",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FCaptureNamesItsPacketsTest::RunTest(const FString& Parameters)
{
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 13);
    std::string Error;
    if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
    const RGLUdpStamp::FSpan Span = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128);
    const std::string Name = "udp-127.0.0.1-2321";
    TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 1, 50 * kMs, kW0, kM0).has_value());

    // Capture 1: the range of its own execution, the one it took, is attached and written.
    RGLUdpStamp::FCapture C1 = RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 1800);
    TestEqual(TEXT("capture 1 takes 1.."), static_cast<int64>(C1.SeqFirst), static_cast<int64>(1));
    TestTrue(TEXT("capture 1: named"), RGLUdpStamp::AttachUdpSequence(C1, 1, 1, 1800).empty());
    RGLUdpStamp::Commit(Rt, C1);
    // Capture 2: the report is of another execution (capture 1 again): not named, record unchanged -> Fail.
    RGLUdpStamp::FCapture C2 = RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 1800);
    const std::string Stale = RGLUdpStamp::AttachUdpSequence(C2, 1, 1, 1800);
    TestTrue(*FString::Printf(TEXT("capture 2: a report of capture 1 is refused (%s)"), UTF8_TO_TCHAR(Stale.c_str())),
             Has(Stale, "reported capture 1, not 2"));
    TestEqual(TEXT("capture 2: count untouched"), static_cast<int64>(C2.Record.udp_seq_count), static_cast<int64>(0));
    // ... nor a report of its own id with other numbers than those it took (e.g. a node that restarted at 1).
    const std::string Other = RGLUdpStamp::AttachUdpSequence(C2, 2, 1, 1800);
    TestTrue(*FString::Printf(TEXT("capture 2: other numbers are refused (%s)"), UTF8_TO_TCHAR(Other.c_str())),
             Has(Other, "which took 1801 +1800"));
    TestTrue(TEXT("capture 2: other count is refused"), !RGLUdpStamp::AttachUdpSequence(C2, 2, 1801, 1799).empty());
    RGLUdpStamp::Fail(Rt, C2);
    // Capture 3: its execution sent nothing (or not all): not named -> Fail. It takes numbers up to just below the
    // top of the 32-bit range.
    RGLUdpStamp::FCapture C3 = RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 4294967280u - 3601);
    const std::string None = RGLUdpStamp::AttachUdpSequence(C3, 3, C3.SeqFirst, 0);
    TestTrue(*FString::Printf(TEXT("capture 3: no packets is refused (%s)"), UTF8_TO_TCHAR(None.c_str())),
             Has(None, "no packets"));
    RGLUdpStamp::Fail(Rt, C3);
    // Capture 4: a range that wraps around 2^32 is written as taken.
    RGLUdpStamp::FCapture C4 = RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 32);
    TestEqual(TEXT("capture 4 takes 4294967280.."), static_cast<int64>(C4.SeqFirst), static_cast<int64>(4294967280u));
    TestTrue(TEXT("capture 4: named"), RGLUdpStamp::AttachUdpSequence(C4, 4, 4294967280u, 32).empty());
    RGLUdpStamp::Commit(Rt, C4);
    TestEqual(TEXT("after the wrap"),
              static_cast<int64>(RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 1).SeqFirst), static_cast<int64>(16));

    TestTrue(TEXT("finish"), Rt.Finish(&Error));
    const std::vector<std::string> Captures = ReadLines(Dir.Path / "captures.log");
    if (!TestEqual(TEXT("captures.log lines"), static_cast<int32>(Captures.size()), 2)) return false;
    // The UDP sequence keys come last, after the keys in their original order.
    TestTrue(*FString::Printf(TEXT("line 1 (%s)"), UTF8_TO_TCHAR(Captures[0].c_str())),
             Has(Captures[0], " capture_id=1 ") && Captures[0].find(" k=") < Captures[0].find(" udp_seq_first=") &&
                 EndsWith(Captures[0], " udp_seq_first=1 udp_seq_count=1800"));
    TestTrue(*FString::Printf(TEXT("line 2 (%s)"), UTF8_TO_TCHAR(Captures[1].c_str())),
             Has(Captures[1], " capture_id=4 ") && EndsWith(Captures[1], " udp_seq_first=4294967280 udp_seq_count=32"));
    const std::vector<std::string> Final = ReadLines(Dir.Path / "final");
    if (TestEqual(TEXT("final"), static_cast<int32>(Final.size()), 1))
    {
        TestTrue(TEXT("two capture_failed"), Has(Final[0], " count_capture_failed=2"));
    }
    return true;
}

// Settle: a capture whose UDP node finished has its packets out, so the next episode starts after its latest point
// even when its sequence range cannot be read (no line, counted failed); a capture whose node did not finish only
// counts as failed.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSentCaptureBoundsTheNextEpisodeTest, "CarlaRGL.StampClock.SentCaptureBoundsTheNextEpisode",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FSentCaptureBoundsTheNextEpisodeTest::RunTest(const FString& Parameters)
{
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 14);
    std::string Error;
    if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
    const RGLUdpStamp::FSpan Span = *RGLUdpStamp::SpanFor(Timing128Dual(), kRays128);
    const std::string Name = "udp-127.0.0.1-2321";

    TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 1, 50 * kMs, kW0, kM0).has_value());
    const RGLUdpStamp::FCapture C1 = RGLUdpStamp::Prepare(Rt, 1, Name, 50 * kMs, Span, 1800);
    TestTrue(TEXT("capture 1: recorded"),
             RGLUdpStamp::Settle(Rt, C1, true, RGLUdpStamp::FSequenceReport{1, C1.SeqFirst, 1800}).empty());
    TestTrue(TEXT("tick 2"), Rt.OnTickAt(1, 2, 75 * kMs, kW0 + 25 * kMs, kM0 + 25 * kMs).has_value());
    // Capture 2: sent, but the range could not be read (e.g. another node of the graph failed).
    const RGLUdpStamp::FCapture C2 = RGLUdpStamp::Prepare(Rt, 1, Name, 75 * kMs, Span, 1800);
    const std::string Why2 = RGLUdpStamp::Settle(Rt, C2, true, std::nullopt);
    TestTrue(*FString::Printf(TEXT("capture 2: not recorded (%s)"), UTF8_TO_TCHAR(Why2.c_str())), !Why2.empty());
    // Capture 3: its node did not finish: only counted (its points may not be out).
    TestTrue(TEXT("tick 3"), Rt.OnTickAt(1, 3, 100 * kMs, kW0 + 50 * kMs, kM0 + 50 * kMs).has_value());
    const RGLUdpStamp::FCapture C3 = RGLUdpStamp::Prepare(Rt, 1, Name, 100 * kMs, Span, 1800);
    TestFalse(TEXT("capture 3: not recorded"), RGLUdpStamp::Settle(Rt, C3, false, std::nullopt).empty());

    // A new episode: its lower bound s_min = s_0 - back_ns is stamped after capture 2's latest point (which was sent),
    // not only after capture 1's (25 ms earlier).
    TestTrue(TEXT("tick 4 (episode 2)"), Rt.OnTickAt(2, 4, 50 * kMs, kW0 + 75 * kMs, kM0 + 75 * kMs).has_value());
    const RGLUdpStamp::FCapture C5 = RGLUdpStamp::Prepare(Rt, 2, Name, 50 * kMs, Span, 1800);
    TestTrue(TEXT("capture in the new episode is sent"), C5.bSend);
    const int64_t SMin = 50 * kMs - WallConfig(Dir.Path).back_ns;
    TestTrue(*FString::Printf(TEXT("s_min of the new episode after capture 2's latest point (%lld > %lld)"),
                              static_cast<long long>(SMin + C5.OffsetNs),
                              static_cast<long long>(75 * kMs + C2.OffsetNs + Span.MaxDF)),
             SMin + C5.OffsetNs > 75 * kMs + C2.OffsetNs + Span.MaxDF);
    TestTrue(TEXT("capture 5: recorded"),
             RGLUdpStamp::Settle(Rt, C5, true, RGLUdpStamp::FSequenceReport{C5.Record.capture_id, C5.SeqFirst, 1800})
                 .empty());

    TestTrue(TEXT("finish"), Rt.Finish(&Error));
    const std::vector<std::string> Captures = ReadLines(Dir.Path / "captures.log");
    TestEqual(TEXT("captures.log lines"), static_cast<int32>(Captures.size()), 2);
    const std::vector<std::string> Final = ReadLines(Dir.Path / "final");
    if (TestEqual(TEXT("final"), static_cast<int32>(Final.size()), 1))
    {
        TestTrue(TEXT("two capture_failed"), Has(Final[0], " count_capture_failed=2"));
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
    // The refusals below are logged as errors: no UDP extension, no time offset API, no sequence range API, port,
    // second output to one destination.
    AddExpectedErrorPlain(TEXT("refused in wall stamp mode"), EAutomationExpectedErrorFlags::Contains, 5);
    // Sim mode with the older library keeps today's warning.
    AddExpectedErrorPlain(TEXT("RGL_EXTENSION_UDP not present"), EAutomationExpectedErrorFlags::Contains, 1);
    // Destinations that cannot be used: four in sim mode, the empty IP in wall stamp mode.
    AddExpectedErrorPlain(TEXT("the destination is not usable"), EAutomationExpectedErrorFlags::Contains, 5);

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

    // A library with the time offset API but without the sequence range API: the wall start is refused for it.
    {
        std::string Why;
        const std::string Stub = NoSequenceUdpStub(Dir.Path, Why);
        if (Stub.empty())
        {
            AddError(FString::Printf(TEXT("no-sequence library stub unavailable: %s"), UTF8_TO_TCHAR(Why.c_str())));
            return false;
        }
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 25);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why2) { Fatal = Why2; });
        FRGLBackendImpl Backend;
        FUdpSymbolsFrom Old(Stub.c_str());
        if (!TestTrue(*FString::Printf(TEXT("stub opened (%s)"), UTF8_TO_TCHAR(Stub.c_str())), Old.bOk)) return false;
        TestTrue(TEXT("no-sequence stub: time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable());
        TestFalse(TEXT("no-sequence stub: no sequence range API"), RGLDynLoader::IsUdpSequenceRangeAvailable());
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(47205), World);
        TestTrue(*FString::Printf(TEXT("no sequence API: fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())),
                 Has(Fatal, "no rgl_node_points_udp_publish_get_sequence_range"));
        if (H)
        {
            TestFalse(TEXT("no sequence API: no UDP node"), static_cast<FRGLSession*>(H)->bUdpActive);
            TestFalse(TEXT("no sequence API: not in wall stamp mode"), static_cast<FRGLSession*>(H)->bUdpWallStamp);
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

    // Sim mode, the library as loaded: a destination that cannot be used is an error and gives no UDP node; the
    // session itself is created. 65536 and 92537 must not reach the UDP extension (it sends to the low 16 bits).
    {
        struct FCase { const TCHAR* Ip; int32 Port; };
        for (const FCase& C : {FCase{TEXT(""), 47206}, FCase{TEXT("127.0.0.1"), 0}, FCase{TEXT("127.0.0.1"), 65536},
                               FCase{TEXT("127.0.0.1"), 92537}})
        {
            const FString What = FString::Printf(TEXT("sim, destination '%s':%d"), C.Ip, C.Port);
            FRGLBackendImpl Backend;
            FRGLSessionConfig Config = UdpConfig(C.Port);
            Config.LidarDesc.UdpDestIp = C.Ip;
            FRGLSessionHandle H = Backend.CreateSession(Config, World);
            if (!TestNotNull(*(What + TEXT(": session created")), H)) continue;
            TestFalse(*(What + TEXT(": no UDP output")), static_cast<FRGLSession*>(H)->bUdpActive);
            TestNull(*(What + TEXT(": no UDP node")), static_cast<FRGLSession*>(H)->UdpPublishNode);
            Backend.DestroySession(H);
        }
    }

    // A visibility-only lidar has no UDP output, so its UDP attributes are not checked: no error for the empty IP.
    {
        FRGLBackendImpl Backend;
        FRGLSessionConfig Config = UdpConfig(65536);
        Config.LidarDesc.UdpDestIp = TEXT("");
        Config.bVisibilityOnly = true;
        FRGLSessionHandle H = Backend.CreateSession(Config, World);
        if (TestNotNull(TEXT("visibility only: session created"), H))
        {
            TestFalse(TEXT("visibility only: no UDP output"), static_cast<FRGLSession*>(H)->bUdpActive);
            Backend.DestroySession(H);
        }
    }

    // Wall stamp mode with an empty IP: the error, no UDP node, and the run goes on (not fatal).
    {
        carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 26);
        std::string Fatal;
        Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
        FRGLBackendImpl Backend;
        Backend.SetStampClock(&Rt, 1);
        FRGLSessionConfig Config = UdpConfig(47207);
        Config.LidarDesc.UdpDestIp = TEXT("");
        FRGLSessionHandle H = Backend.CreateSession(Config, World);
        TestTrue(*FString::Printf(TEXT("wall, empty IP: not fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())), Fatal.empty());
        if (TestNotNull(TEXT("wall, empty IP: session created"), H))
        {
            TestFalse(TEXT("wall, empty IP: no UDP output"), static_cast<FRGLSession*>(H)->bUdpActive);
            Backend.DestroySession(H);
        }
        Backend.SetStampClock(nullptr, 0);
    }

    // The library as loaded must have the UDP extension with the offset and sequence range APIs for the rest.
    if (!TestTrue(TEXT("library has the UDP time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable())) return false;
    if (!TestTrue(TEXT("library has the UDP sequence range API"), RGLDynLoader::IsUdpSequenceRangeAvailable())) return false;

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
        // One firing per packet: d_k = floor(k * 1e8 / 1800).
        const int64_t Packets = (Rays * 2 + 255) / 256;
        return RGLUdpStamp::FloorDiv((Packets - 1) * 100'000'000, 1800) + 94'882;
    }
    // Two firings per packet: d_k = floor((1e8 + k * 2e8) / 1800).
    const int64_t Packets = (Rays + 255) / 256;
    return RGLUdpStamp::FloorDiv(100'000'000 + (Packets - 1) * 200'000'000, 1800) + 94'882;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwoSensorsShareTheFrameTest, "CarlaRGL.StampClock.TwoSensorsShareTheFrame",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTwoSensorsShareTheFrameTest::RunTest(const FString& Parameters)
{
    UWorld* World = RGLSceneTestUtil::GetGameWorld();
    if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("library has the UDP time offset API"), RGLDynLoader::IsUdpTimeOffsetAvailable())) return false;
    if (!TestTrue(TEXT("library has the UDP sequence range API"), RGLDynLoader::IsUdpSequenceRangeAvailable())) return false;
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

        // Every line names the UDP sequence numbers of its packets: one per packet the graph sends, and the second
        // capture of a sensor continues the first one's range.
        const int64_t Packets = bDual ? kFirings : (static_cast<int64_t>(kFirings) * 128 + 255) / 256;
        for (const int32 Port : {P1, bDual ? 47212 : 47222})
        {
            const std::string Lidar = " lidar=udp-127.0.0.1-" + std::to_string(Port) + " ";
            int64_t First[3] = {-1, -1, -1}, Count[3] = {-1, -1, -1};
            for (const std::string& Line : Captures)
            {
                if (!Has(Line, Lidar)) continue;
                const int Id = Has(Line, " capture_id=1 ") ? 1 : Has(Line, " capture_id=2 ") ? 2 : 0;
                const size_t F = Line.find(" udp_seq_first=");
                const size_t N = Line.find(" udp_seq_count=");
                if (Id == 0 || F == std::string::npos || N == std::string::npos) continue;
                First[Id] = std::stoll(Line.substr(F + 15));
                Count[Id] = std::stoll(Line.substr(N + 15));
                TestTrue(*(V + TEXT(": udp_seq keys last (") + UTF8_TO_TCHAR(Line.c_str()) + TEXT(")")),
                         F < N && Line.find(' ', N + 1) == std::string::npos);
            }
            const FString P = V + FString::Printf(TEXT(" port %d"), Port);
            TestEqual(*(P + TEXT(": capture 1 packets")), static_cast<int64>(Count[1]), static_cast<int64>(Packets));
            TestEqual(*(P + TEXT(": capture 2 packets")), static_cast<int64>(Count[2]), static_cast<int64>(Packets));
            TestTrue(*(P + TEXT(": capture 1 has a first sequence")), First[1] >= 0);
            TestEqual(*(P + TEXT(": capture 2 continues capture 1")), static_cast<int64>(First[2]),
                      static_cast<int64>((First[1] + Count[1]) % (int64_t{1} << 32)));
        }
        TestTrue(*(V + FString::Printf(TEXT(": no fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str()))), Fatal.empty());
    }
    return true;
}

// A sensor destroyed and spawned again to the same destination within a run (a new UDP node) continues the UDP
// numbering of that destination: the four captures.log lines of the destination name consecutive ranges.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRespawnContinuesTheSequenceTest, "CarlaRGL.StampClock.RespawnContinuesTheSequence",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FRespawnContinuesTheSequenceTest::RunTest(const FString& Parameters)
{
    UWorld* World = RGLSceneTestUtil::GetGameWorld();
    if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("library has the UDP sequence range API"), RGLDynLoader::IsUdpSequenceRangeAvailable())) return false;
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 33);
    std::string Fatal;
    Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
    std::string Error;
    if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
    TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 10, 50 * kMs, kW0, kM0).has_value());
    TestTrue(TEXT("tick 2"), Rt.OnTickAt(1, 11, 75 * kMs, kW0 + 25 * kMs, kM0 + 25 * kMs).has_value());
    constexpr int32 Port = 47231;
    {
        FRGLBackendImpl Backend;   // destroyed before Rt
        Backend.SetStampClock(&Rt, 1);
        FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
        const FTransform Tf(FRotator::ZeroRotator, FVector(-100000.f, -380000.f, RGLSceneTestUtil::kZ));
        for (int Spawn = 0; Spawn < 2; ++Spawn)
        {
            FRGLSessionHandle H = Backend.CreateSession(UdpConfig(Port), World);
            if (!TestTrue(*FString::Printf(TEXT("spawn %d: wall UDP session"), Spawn), H && Fatal.empty())) return false;
            float Angle = 0.f;
            for (int Frame = 0; Frame < 2; ++Frame)
            {
                SM.AllowUpdateThisFrame_ForTest();
                Backend.SetSimulationTime(0.0625 + 0.0025 * (2 * Spawn + Frame));
                Backend.Tick(H, Tf, 0.1f, Angle, false, false);
            }
            Backend.DestroySession(H);   // settles its last capture; the destination is free again
        }
        Backend.SetStampClock(nullptr, 0);
    }
    const std::vector<std::string> Captures = ReadLines(Dir.Path / "captures.log");
    if (!TestEqual(TEXT("captures.log lines"), static_cast<int32>(Captures.size()), 4)) return false;
    int64_t Next = 1;
    for (size_t i = 0; i < Captures.size(); ++i)
    {
        const std::string& Line = Captures[i];
        const size_t F = Line.find(" udp_seq_first=");
        const size_t N = Line.find(" udp_seq_count=");
        if (!TestTrue(*FString::Printf(TEXT("line %d has the keys"), static_cast<int32>(i)),
                      F != std::string::npos && N != std::string::npos))
            return false;
        const int64_t First = std::stoll(Line.substr(F + 15));
        const int64_t Count = std::stoll(Line.substr(N + 15));
        TestTrue(*FString::Printf(TEXT("line %d: capture_id %d"), static_cast<int32>(i), static_cast<int32>(i + 1)),
                 Has(Line, " capture_id=" + std::to_string(i + 1) + " "));
        TestEqual(*FString::Printf(TEXT("line %d continues the destination's numbering"), static_cast<int32>(i)),
                  static_cast<int64>(First), static_cast<int64>(Next));
        TestEqual(*FString::Printf(TEXT("line %d packets"), static_cast<int32>(i)), static_cast<int64>(Count),
                  static_cast<int64>(kFirings));
        Next = First + Count;
    }
    TestTrue(*FString::Printf(TEXT("no fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())), Fatal.empty());
    return true;
}

// Object hit counting on a session whose UDP capture is in flight: attaching the counting branch, reading the counts
// and removing the branch each settle that capture first, as sent. (Attaching and removing drop the graph's run, so a
// capture settled afterwards could not be asked for its result any more.)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCountingSettlesTheCaptureTest, "CarlaRGL.StampClock.CountingSettlesTheCapture",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FCountingSettlesTheCaptureTest::RunTest(const FString& Parameters)
{
    UWorld* World = RGLSceneTestUtil::GetGameWorld();
    if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("library has the UDP sequence range API"), RGLDynLoader::IsUdpSequenceRangeAvailable())) return false;
    if (!TestTrue(TEXT("library has rgl_entity_set_id"), RGLDynLoader::IsEntityIdApiAvailable())) return false;
    FTempDir Dir;
    if (!TestFalse(TEXT("temp dir"), Dir.Path.empty())) return false;
    carla::ros2::StampClockRuntime Rt(WallConfig(Dir.Path), 34);
    std::string Fatal;
    Rt.SetFatalHandler([&](const std::string& Why) { Fatal = Why; });
    std::string Error;
    if (!TestTrue(TEXT("start"), Rt.Start(&Error))) return false;
    TestTrue(TEXT("tick 1"), Rt.OnTickAt(1, 10, 50 * kMs, kW0, kM0).has_value());
    TestTrue(TEXT("tick 2"), Rt.OnTickAt(1, 11, 75 * kMs, kW0 + 25 * kMs, kM0 + 25 * kMs).has_value());
    int32 Commits = 0, Fails = 0;
    {
        FRGLBackendImpl Backend;   // destroyed before Rt
        Backend.SetUdpStampTraceForTest([&](const char* Step, int64_t, int64_t) {
            const std::string S = Step;
            Commits += S == "commit";
            Fails += S == "fail";
        });
        Backend.SetStampClock(&Rt, 1);
        FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
        const FTransform Tf(FRotator::ZeroRotator, FVector(-100000.f, -380000.f, RGLSceneTestUtil::kZ));
        FRGLSessionHandle H = Backend.CreateSession(UdpConfig(47241), World);
        if (!TestTrue(TEXT("wall UDP session"), H && Fatal.empty())) return false;
        float Angle = 0.f;
        int32 Frame = 0;
        auto Tick = [&]() {
            SM.AllowUpdateThisFrame_ForTest();
            Backend.SetSimulationTime(0.0625 + 0.0025 * Frame++);
            Backend.Tick(H, Tf, 0.1f, Angle, false, false);
        };
        const int32 Me = 0;
        Tick();
        TestEqual(TEXT("in flight"), Commits, 0);
        TestTrue(TEXT("enable"), Backend.SetObjectHitCounting(H, &Me, true));
        TestEqual(TEXT("attaching settles the capture"), Commits, 1);
        Tick();
        FRGLObjectHits Hits;
        TestTrue(TEXT("counts"), Backend.GetObjectHits(H, Hits) && Hits.bValid);
        TestEqual(TEXT("reading the counts settles the capture"), Commits, 2);
        Tick();
        TestEqual(TEXT("in flight again"), Commits, 2);
        TestTrue(TEXT("disable"), Backend.SetObjectHitCounting(H, &Me, false));
        TestEqual(TEXT("removing settles the capture"), Commits, 3);
        Tick();
        Backend.DestroySession(H);
        Backend.SetStampClock(nullptr, 0);
    }
    TestEqual(TEXT("every capture committed"), Commits, 4);
    TestEqual(TEXT("none failed"), Fails, 0);
    TestEqual(TEXT("captures.log lines"), static_cast<int32>(ReadLines(Dir.Path / "captures.log").size()), 4);
    TestTrue(*FString::Printf(TEXT("no fatal (%s)"), UTF8_TO_TCHAR(Fatal.c_str())), Fatal.empty());
    return true;
}
}  // namespace RGLStampClockTests
#endif  // !RGL_STAMP_CLOCK_TEST_LOGIC_ONLY
#endif
