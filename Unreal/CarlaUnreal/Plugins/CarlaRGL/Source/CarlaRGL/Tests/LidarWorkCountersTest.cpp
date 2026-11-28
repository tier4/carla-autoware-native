// Copyright (c) 2026 RGL Integration for CARLA.
// Lidar work counters (-lidar-work-counters=1): the lidar_work line (pure), the frame alignment of the periodic lines,
// and the RGL session counters (FRGLBackendImpl on the game world of EmptyMap: needs the GPU, like the hit dump test).
// The ray_cast counts are tested in the Carla module (Carla/Tests/LidarWorkRayCastTest.cpp, Carla.LidarWork.*): this file
// includes no Carla header that reaches CarlaEngine.h / CarlaEpisode.h (their inline code depends on WITH_ROS2, which
// only the Carla module defines). LidarWorkCounters.h includes CoreMinimal.h and IRGLBackend.h only.

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "HAL/IConsoleManager.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_RGL)
#include "Carla/Sensor/LidarWorkCounters.h"
#include "Carla/Sensor/LidarDescription.h"
#include "../RGLBackendImpl.h"
#include "../RGLSceneManager.h"
#include "RGLSceneTestUtil.h"

namespace LidarWorkCountersTests
{
using namespace RGLSceneTestUtil;

/// The value of Key in a key=value line (false = no such key).
static bool LwValue(const FString& Line, const TCHAR* Key, FString& Out)
{
    const FString Needle = FString(Key) + TEXT("=");
    TArray<FString> Tokens;
    Line.ParseIntoArrayWS(Tokens);
    for (const FString& Token : Tokens)
    {
        if (Token.StartsWith(Needle, ESearchCase::CaseSensitive))
        {
            Out = Token.Mid(Needle.Len());
            return true;
        }
    }
    return false;
}

static FString LwStr(const FString& Line, const TCHAR* Key)
{
    FString V;
    return LwValue(Line, Key, V) ? V : FString(TEXT("<missing>"));
}

static int64 LwNum(FAutomationTestBase& Test, const FString& Line, const TCHAR* Key)
{
    FString V;
    if (!LwValue(Line, Key, V) || !V.IsNumeric())
    {
        Test.AddError(FString::Printf(TEXT("key %s is not a number (%s) in: %s"), Key, *V, *Line.Left(200)));
        return -1;
    }
    return FCString::Atoi64(*V);
}

/// The lines of one inst (and of one kind, when Kind is set) printed since From.
static TArray<FString> LwLinesOf(uint64 Inst, const TCHAR* Kind, int32 From)
{
    const TArray<FString>& All = FLidarWorkCounters::LastLines_ForTest();
    const FString InstKey = FString::Printf(TEXT(" inst=%llu "), static_cast<unsigned long long>(Inst));
    const FString KindKey = Kind ? FString::Printf(TEXT("lidar_work kind=%s "), Kind) : FString(TEXT("lidar_work "));
    TArray<FString> Out;
    for (int32 i = FMath::Max(0, From); i < All.Num(); ++i)
    {
        if (All[i].StartsWith(KindKey, ESearchCase::CaseSensitive) && All[i].Contains(InstKey, ESearchCase::CaseSensitive))
        {
            Out.Add(All[i]);
        }
    }
    return Out;
}

/// The analysis' boundary rule: a line at exactly frame B, or missing_boundary (no interpolation, no final line).
static FString LwBoundaryVerdict(FAutomationTestBase& Test, const TArray<FString>& Lines, int64 B)
{
    for (const FString& L : Lines)
    {
        if (LwNum(Test, L, TEXT("frame")) == B)
        {
            return TEXT("ok");
        }
    }
    return TEXT("missing_boundary");
}

static const TCHAR* const kLwRequiredKeys[] = {
    TEXT("kind"), TEXT("backend"), TEXT("inst"), TEXT("actor_id"), TEXT("sensor"), TEXT("frame"), TEXT("sim_t"), TEXT("every"),
    TEXT("frame_first"), TEXT("frame_last"), TEXT("sim_t_first"), TEXT("sim_t_last"),
    TEXT("scans_ok"), TEXT("scans_failed"), TEXT("scans_skipped"), TEXT("skip_last_reason"),
    TEXT("rays_known"), TEXT("rays_attempted"), TEXT("rays_per_scan_last"), TEXT("rays_masked"), TEXT("rays_dropped"),
    TEXT("ray_setup"), TEXT("mask_setup"), TEXT("scans_ok_rays_unknown"), TEXT("readback_ok"), TEXT("readback_failed") };

/// The session config of the RGL tests: 32 channels, 360 points per channel per 0.1 s (1 degree), 50 m.
static FRGLSessionConfig LwRglConfig()
{
    FRGLSessionConfig Config;
    Config.LidarDesc.Channels = 32;
    Config.LidarDesc.Range = 5000.f;
    Config.LidarDesc.PointsPerSecond = 115200;
    Config.LidarDesc.RotationFrequency = 10.f;
    Config.LidarDesc.UpperFovLimit = 10.f;
    Config.LidarDesc.LowerFovLimit = -10.f;
    Config.LidarDesc.HorizontalFov = 360.f;
    return Config;
}
static constexpr uint64 kLwRaysPerScan = 32ull * 360ull;

/// A 4 m box 15 m in front of SensorCm, in the scene of the sensors given (the hit dump test's set-up).
static AStaticMeshActor* LwSpawnBox(UWorld* World, const FVector& SensorCm)
{
    UStaticMesh* Cube = LoadMeshReady(kCube);
    return Cube ? SpawnMeshActor(World, Cube, SensorCm + FVector(1500.f, 0.f, 0.f), EComponentMobility::Static, NAME_None, FVector(4.f))
                : nullptr;
}

// ============================================================================
// The line (pure)
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkLineSchemaTest, "CarlaRGL.LidarWork.LineSchemaAndUnavailable",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkLineSchemaTest::RunTest(const FString& Parameters)
{
    // RGL, before any scan, no episode, no read-back, no mask.
    FLidarWorkCounters R;
    R.Backend = ELidarWorkBackend::Rgl;
    R.Inst = 7;
    R.SensorKey = 0xABCDu;
    R.Every = 40;
    R.MaskSetup = ERGLSetupState::None;
    const FString L = FLidarWorkCounters::FormatLine(TEXT("registered"), R);
    AddInfo(L);
    TestTrue(TEXT("starts with lidar_work kind=registered"), L.StartsWith(TEXT("lidar_work kind=registered ")));
    for (const TCHAR* Key : kLwRequiredKeys)
    {
        FString V;
        TestTrue(FString::Printf(TEXT("key %s present"), Key), LwValue(L, Key, V));
    }
    TestEqual(TEXT("backend=rgl"), LwStr(L, TEXT("backend")), FString(TEXT("rgl")));
    TestEqual(TEXT("sensor=0xabcd"), LwStr(L, TEXT("sensor")), FString(TEXT("0xabcd")));
    TestEqual(TEXT("frame_first=unavailable"), LwStr(L, TEXT("frame_first")), FString(TEXT("unavailable")));
    TestEqual(TEXT("frame_first_reason=no_scan_yet"), LwStr(L, TEXT("frame_first_reason")), FString(TEXT("no_scan_yet")));
    TestEqual(TEXT("actor_id=unavailable"), LwStr(L, TEXT("actor_id")), FString(TEXT("unavailable")));
    TestEqual(TEXT("actor_id_reason=not_registered_yet"), LwStr(L, TEXT("actor_id_reason")), FString(TEXT("not_registered_yet")));
    TestEqual(TEXT("sim_t=unavailable"), LwStr(L, TEXT("sim_t")), FString(TEXT("unavailable")));
    TestEqual(TEXT("sim_t_reason=no_episode"), LwStr(L, TEXT("sim_t_reason")), FString(TEXT("no_episode")));
    TestEqual(TEXT("rays_dropped=unavailable (rgl)"), LwStr(L, TEXT("rays_dropped")), FString(TEXT("unavailable")));
    TestEqual(TEXT("rays_dropped_reason=not_applicable_rgl"), LwStr(L, TEXT("rays_dropped_reason")), FString(TEXT("not_applicable_rgl")));
    TestEqual(TEXT("readback_ok=unavailable"), LwStr(L, TEXT("readback_ok")), FString(TEXT("unavailable")));
    TestEqual(TEXT("readback_reason=not_requested"), LwStr(L, TEXT("readback_reason")), FString(TEXT("not_requested")));
    // The ray setup has not run (no session was ever created, or no scan yet): the rays columns are unavailable with
    // rays_reason=ray_setup_not_run, never 0 (§A.2 / §A.5). The old line printed rays_known=1 and 0s here.
    TestEqual(TEXT("not run: ray_setup=not_run"), LwStr(L, TEXT("ray_setup")), FString(TEXT("not_run")));
    TestEqual(TEXT("not run: rays_known=0"), LwStr(L, TEXT("rays_known")), FString(TEXT("0")));
    for (const TCHAR* Key : { TEXT("rays_attempted"), TEXT("rays_per_scan_last"), TEXT("rays_masked") })
    {
        TestEqual(FString::Printf(TEXT("not run: %s=unavailable"), Key), LwStr(L, Key), FString(TEXT("unavailable")));
    }
    TestEqual(TEXT("not run: rays_reason=ray_setup_not_run"), LwStr(L, TEXT("rays_reason")), FString(TEXT("ray_setup_not_run")));

    // A session that never existed: no_session skips, then the final line, the rays still unavailable (not 0).
    {
        FLidarWorkCounters N = R;
        N.FoldRglNoSession();
        N.FoldRglNoSession();
        const FString LN = FLidarWorkCounters::FormatLine(TEXT("final"), N);
        AddInfo(LN);
        TestEqual(TEXT("no session: scans_skipped=2"), LwNum(*this, LN, TEXT("scans_skipped")), 2ll);
        TestEqual(TEXT("no session: skip_last_reason=no_session"), LwStr(LN, TEXT("skip_last_reason")), FString(TEXT("no_session")));
        TestEqual(TEXT("no session: rays_known=0"), LwStr(LN, TEXT("rays_known")), FString(TEXT("0")));
        TestEqual(TEXT("no session: rays_attempted=unavailable"), LwStr(LN, TEXT("rays_attempted")), FString(TEXT("unavailable")));
        TestEqual(TEXT("no session: rays_reason=ray_setup_not_run"), LwStr(LN, TEXT("rays_reason")), FString(TEXT("ray_setup_not_run")));
    }

    // The ray setup succeeded, no mask: rays known, rays_masked unavailable with no_mask.
    {
        FLidarWorkCounters K = R;
        FRGLWorkCounters S;
        S.RaySetup = ERGLSetupState::Ok;
        S.MaskSetup = ERGLSetupState::None;
        K.FoldRgl(S);
        const FString LK = FLidarWorkCounters::FormatLine(TEXT("periodic"), K);
        TestEqual(TEXT("setup ok: rays_known=1"), LwStr(LK, TEXT("rays_known")), FString(TEXT("1")));
        TestEqual(TEXT("setup ok: rays_attempted=0"), LwStr(LK, TEXT("rays_attempted")), FString(TEXT("0")));
        TestEqual(TEXT("rays_masked=unavailable (no mask)"), LwStr(LK, TEXT("rays_masked")), FString(TEXT("unavailable")));
        TestEqual(TEXT("rays_masked_reason=no_mask"), LwStr(LK, TEXT("rays_masked_reason")), FString(TEXT("no_mask")));
        TestEqual(TEXT("setup ok: no rays_reason"), LwStr(LK, TEXT("rays_reason")), FString(TEXT("<missing>")));
    }

    // ray_cast: what the backend has no concept of.
    FLidarWorkCounters C;
    C.Backend = ELidarWorkBackend::RayCast;
    C.ActorIdState = ELidarWorkActorId::NotRegistered;
    const FString LC = FLidarWorkCounters::FormatLine(TEXT("periodic"), C);
    AddInfo(LC);
    TestEqual(TEXT("ray_cast: scans_failed=unavailable"), LwStr(LC, TEXT("scans_failed")), FString(TEXT("unavailable")));
    TestEqual(TEXT("ray_cast: scans_failed_reason"), LwStr(LC, TEXT("scans_failed_reason")), FString(TEXT("not_applicable_ray_cast")));
    TestEqual(TEXT("ray_cast: rays_masked_reason"), LwStr(LC, TEXT("rays_masked_reason")), FString(TEXT("not_applicable_ray_cast")));
    TestEqual(TEXT("ray_cast: readback_reason"), LwStr(LC, TEXT("readback_reason")), FString(TEXT("not_applicable_ray_cast")));
    TestEqual(TEXT("ray_cast: ray_setup=not_applicable"), LwStr(LC, TEXT("ray_setup")), FString(TEXT("not_applicable")));
    TestEqual(TEXT("ray_cast: actor_id_reason=not_registered"), LwStr(LC, TEXT("actor_id_reason")), FString(TEXT("not_registered")));
    C.ActorIdState = ELidarWorkActorId::NoEpisode;
    TestEqual(TEXT("actor_id_reason=no_episode"), LwStr(FLidarWorkCounters::FormatLine(TEXT("periodic"), C), TEXT("actor_id_reason")),
              FString(TEXT("no_episode")));

    // RGL with a failed ray setup: the rays columns are unavailable with the reason, the scans are still counted.
    FLidarWorkCounters F = R;
    FRGLWorkCounters S;
    S.ScansOk = 3;
    S.RaySetup = ERGLSetupState::Failed;
    S.RaySetupFailures = 1;
    S.ScansOkRaysUnknown = 3;
    S.MaskSetup = ERGLSetupState::None;
    F.FoldRgl(S);
    const FString LF = FLidarWorkCounters::FormatLine(TEXT("periodic"), F);
    AddInfo(LF);
    TestEqual(TEXT("ray setup failed: rays_known=0"), LwStr(LF, TEXT("rays_known")), FString(TEXT("0")));
    TestEqual(TEXT("ray setup failed: rays_attempted=unavailable"), LwStr(LF, TEXT("rays_attempted")), FString(TEXT("unavailable")));
    TestEqual(TEXT("rays_reason=ray_setup_failed"), LwStr(LF, TEXT("rays_reason")), FString(TEXT("ray_setup_failed")));
    TestEqual(TEXT("ray_setup=failed"), LwStr(LF, TEXT("ray_setup")), FString(TEXT("failed")));
    TestEqual(TEXT("scans_ok still counted"), LwNum(*this, LF, TEXT("scans_ok")), 3ll);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkEveryNFramesAlignmentTest, "CarlaRGL.LidarWork.EveryNFramesAlignment",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkEveryNFramesAlignmentTest::RunTest(const FString& Parameters)
{
    const int32 From = FLidarWorkCounters::LastLines_ForTest().Num();

    // A sensor scanning every frame (sensor_tick = dt), N = 40, frames 1..200.
    FLidarWorkCounters C;
    C.Begin(ELidarWorkBackend::RayCast, 0x1001u, 40, /*Frame=*/0, /*bSimT=*/true, 0.0);
    const TArray<FString> Registered = LwLinesOf(C.Inst, TEXT("registered"), From);
    if (!TestEqual(TEXT("one registered line"), Registered.Num(), 1)) return false;
    TestEqual(TEXT("registered: scans_ok=0"), LwNum(*this, Registered[0], TEXT("scans_ok")), 0ll);
    TestEqual(TEXT("registered: scans_skipped=0"), LwNum(*this, Registered[0], TEXT("scans_skipped")), 0ll);
    TestEqual(TEXT("registered: rays_attempted=0"), LwNum(*this, Registered[0], TEXT("rays_attempted")), 0ll);
    TestEqual(TEXT("registered: rays_dropped=0"), LwNum(*this, Registered[0], TEXT("rays_dropped")), 0ll);
    TestEqual(TEXT("registered: actor_id=unavailable"), LwStr(Registered[0], TEXT("actor_id")), FString(TEXT("unavailable")));
    TestTrue(TEXT("registered: inst > 0"), C.Inst > 0);

    for (uint64 Frame = 1; Frame <= 200; ++Frame)
    {
        C.Stamp(Frame, true, 0.05 * static_cast<double>(Frame));
        if (Frame == 100)
        {
            C.SetActorId(ELidarWorkActorId::Known, 42);
        }
        if (Frame == 150)
        {
            C.SetActorId(ELidarWorkActorId::Known, 43);   // the first id binds the inst
        }
        C.FoldRayCast(false, 10, 2);
        C.MaybeEmit();
    }
    const TArray<FString> Periodic = LwLinesOf(C.Inst, TEXT("periodic"), From);
    if (!TestEqual(TEXT("5 periodic lines"), Periodic.Num(), 5)) return false;
    const int64 Expected[] = { 40, 80, 120, 160, 200 };
    int64 Prev = 0, SumOfDiffs = 0, PrevScans = 0;
    for (int32 i = 0; i < Periodic.Num(); ++i)
    {
        TestEqual(FString::Printf(TEXT("periodic %d at frame %lld"), i, Expected[i]), LwNum(*this, Periodic[i], TEXT("frame")), Expected[i]);
        const int64 Rays = LwNum(*this, Periodic[i], TEXT("rays_attempted"));
        const int64 Scans = LwNum(*this, Periodic[i], TEXT("scans_ok"));
        TestTrue(TEXT("cumulative: monotonic"), Rays >= Prev && Scans >= PrevScans);
        SumOfDiffs += Rays - Prev;
        Prev = Rays;
        PrevScans = Scans;
        TestEqual(TEXT("inst on every line"), LwNum(*this, Periodic[i], TEXT("inst")), static_cast<int64>(C.Inst));
    }
    TestEqual(TEXT("the differences add up to the total"), SumOfDiffs, 200ll * 10ll);
    TestEqual(TEXT("rays_dropped total"), LwNum(*this, Periodic.Last(), TEXT("rays_dropped")), 200ll * 2ll);
    TestEqual(TEXT("before the id: actor_id=unavailable"), LwStr(Periodic[1], TEXT("actor_id")), FString(TEXT("unavailable")));
    TestEqual(TEXT("bound by inst: actor_id=42"), LwStr(Periodic[2], TEXT("actor_id")), FString(TEXT("42")));
    TestEqual(TEXT("the first id stays bound"), LwStr(Periodic[4], TEXT("actor_id")), FString(TEXT("42")));
    TestEqual(TEXT("dt sensor: boundary 40 ok"), LwBoundaryVerdict(*this, Periodic, 40), FString(TEXT("ok")));

    // A coarse sensor_tick (one scan every 7 frames): the line comes at the first scan on or after each multiple of 40,
    // the boundary line itself is missing and the analysis cuts the phase.
    FLidarWorkCounters K;
    K.Begin(ELidarWorkBackend::RayCast, 0x1002u, 40, 0, true, 0.0);
    for (uint64 Frame = 7; Frame <= 203; Frame += 7)
    {
        K.Stamp(Frame, true, 0.05 * static_cast<double>(Frame));
        K.FoldRayCast(false, 10, 0);
        K.MaybeEmit();
    }
    const TArray<FString> Coarse = LwLinesOf(K.Inst, TEXT("periodic"), From);
    TestTrue(TEXT("coarse: periodic lines"), Coarse.Num() >= 4);
    if (Coarse.Num() > 0)
    {
        TestEqual(TEXT("coarse: first line at frame 42"), LwNum(*this, Coarse[0], TEXT("frame")), 42ll);
    }
    TestEqual(TEXT("coarse: boundary 40 missing_boundary"), LwBoundaryVerdict(*this, Coarse, 40), FString(TEXT("missing_boundary")));
    TestEqual(TEXT("coarse: boundary 80 missing_boundary"), LwBoundaryVerdict(*this, Coarse, 80), FString(TEXT("missing_boundary")));
    return true;
}

// ============================================================================
// RGL session counters
// ============================================================================

// EnableWorkCounters then 5 ticks: 5 accepted runs and 5 x the pattern's rays. A session never enabled reports nothing
// (GetWorkCounters false) and its counters stay 0.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkRglCountsGraphRunsTest, "CarlaRGL.LidarWork.RglCountsGraphRuns",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkRglCountsGraphRunsTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    const FVector SensorCm = BaseFor(95);
    AStaticMeshActor* Box = LwSpawnBox(World, SensorCm);
    if (!TestNotNull(TEXT("box"), Box)) return false;
    const double T = 21000.0;
    FRGLBackendImpl Backend;
    Backend.SetSimulationTime(T);
    const FRGLSessionConfig Config = LwRglConfig();
    FRGLSessionHandle On = Backend.CreateSession(Config, World);
    FRGLSessionHandle Off = Backend.CreateSession(Config, World);
    if (!TestNotNull(TEXT("session on"), On) || !TestNotNull(TEXT("session off"), Off))
    {
        if (On) Backend.DestroySession(On);
        if (Off) Backend.DestroySession(Off);
        Box->Destroy();
        return false;
    }
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    SM.RegisterSensor(On, SensorCm, 7000.f, T);
    SM.RegisterSensor(Off, SensorCm, 7000.f, T);
    SM.SyncStaticNow_ForTest(World, T);

    Backend.EnableWorkCounters(On);
    const FTransform SensorTf(FRotator::ZeroRotator, SensorCm);
    float AngleOn = 0.f, AngleOff = 0.f;
    for (int32 i = 0; i < 5; ++i)
    {
        Backend.Tick(On, SensorTf, 0.1f, AngleOn, /*bNeedResults=*/false, /*bNeedWorldPoints=*/false);
        Backend.Tick(Off, SensorTf, 0.1f, AngleOff, false, false);
    }
    FRGLWorkCounters W;
    TestTrue(TEXT("enabled: GetWorkCounters true"), Backend.GetWorkCounters(On, W));
    TestEqual(TEXT("ScansOk=5"), static_cast<int64>(W.ScansOk), 5ll);
    TestEqual(TEXT("ScansFailed=0"), static_cast<int64>(W.ScansFailed), 0ll);
    TestEqual(TEXT("RaysAttempted = 5 x 32 x 360"), static_cast<int64>(W.RaysAttempted), static_cast<int64>(5ull * kLwRaysPerScan));
    TestEqual(TEXT("RaysPerScan = 32 x 360"), static_cast<int64>(W.RaysPerScan), static_cast<int64>(kLwRaysPerScan));
    TestTrue(TEXT("RaySetup=Ok"), W.RaySetup == ERGLSetupState::Ok);
    TestTrue(TEXT("MaskSetup=None (no mask)"), W.MaskSetup == ERGLSetupState::None);
    TestEqual(TEXT("no read-back requested"), static_cast<int64>(W.ReadbackOk + W.ReadbackFailed), 0ll);

    // The same counters through the line: rays known, masked unavailable (no mask).
    FLidarWorkCounters C;
    C.Backend = ELidarWorkBackend::Rgl;
    C.FoldRgl(W);
    const FString L = FLidarWorkCounters::FormatLine(TEXT("periodic"), C);
    TestEqual(TEXT("line: rays_known=1"), LwStr(L, TEXT("rays_known")), FString(TEXT("1")));
    TestEqual(TEXT("line: rays_attempted"), LwNum(*this, L, TEXT("rays_attempted")), static_cast<int64>(5ull * kLwRaysPerScan));

    FRGLWorkCounters Unused;
    TestFalse(TEXT("never enabled: GetWorkCounters false"), Backend.GetWorkCounters(Off, Unused));
    const FRGLSession* OffSession = static_cast<const FRGLSession*>(Off);
    TestFalse(TEXT("never enabled: bWorkCounters false"), OffSession->bWorkCounters);
    TestEqual(TEXT("never enabled: Work.ScansOk=0"), static_cast<int64>(OffSession->Work.ScansOk), 0ll);
    TestEqual(TEXT("never enabled: Work.RaysAttempted=0"), static_cast<int64>(OffSession->Work.RaysAttempted), 0ll);

    SM.UnregisterSensor(On);
    SM.UnregisterSensor(Off);
    Backend.DestroySession(On);
    Backend.DestroySession(Off);
    Box->Destroy();
    SM.SyncStaticNow_ForTest(World, T + 0.05);
    return true;
}

// ray_mask_rings = "5": the masked rays (one ring = 360 a scan) are counted apart, the attempted rays stay the pattern's.
// A failed mask (or a scan with unknown rays) makes the line's rays columns unavailable, for good.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkRglMaskedRaysSeparateTest, "CarlaRGL.LidarWork.RglMaskedRaysSeparate",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkRglMaskedRaysSeparateTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    const FVector SensorCm = BaseFor(96);
    AStaticMeshActor* Box = LwSpawnBox(World, SensorCm);
    if (!TestNotNull(TEXT("box"), Box)) return false;
    const double T = 21100.0;
    FRGLBackendImpl Backend;
    Backend.SetSimulationTime(T);
    FRGLSessionConfig Config = LwRglConfig();
    Config.LidarDesc.RayMaskRings = TEXT("5");
    FRGLSessionHandle Handle = Backend.CreateSession(Config, World);
    if (!TestNotNull(TEXT("session"), Handle)) { Box->Destroy(); return false; }
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    SM.RegisterSensor(Handle, SensorCm, 7000.f, T);
    SM.SyncStaticNow_ForTest(World, T);

    Backend.EnableWorkCounters(Handle);
    const FTransform SensorTf(FRotator::ZeroRotator, SensorCm);
    float Angle = 0.f;
    for (int32 i = 0; i < 3; ++i)
    {
        Backend.Tick(Handle, SensorTf, 0.1f, Angle, false, false);
    }
    FRGLWorkCounters W;
    TestTrue(TEXT("GetWorkCounters"), Backend.GetWorkCounters(Handle, W));
    TestTrue(TEXT("MaskSetup=Ok"), W.MaskSetup == ERGLSetupState::Ok);
    TestEqual(TEXT("RaysMasked = 3 x 360 (ring 5)"), static_cast<int64>(W.RaysMasked), 3ll * 360ll);
    TestEqual(TEXT("RaysAttempted unchanged by the mask"), static_cast<int64>(W.RaysAttempted), static_cast<int64>(3ull * kLwRaysPerScan));
    FLidarWorkCounters C;
    C.Backend = ELidarWorkBackend::Rgl;
    C.FoldRgl(W);
    const FString L = FLidarWorkCounters::FormatLine(TEXT("periodic"), C);
    TestEqual(TEXT("line: rays_masked"), LwNum(*this, L, TEXT("rays_masked")), 3ll * 360ll);
    TestEqual(TEXT("line: mask_setup=ok"), LwStr(L, TEXT("mask_setup")), FString(TEXT("ok")));

    SM.UnregisterSensor(Handle);
    Backend.DestroySession(Handle);
    Box->Destroy();
    SM.SyncStaticNow_ForTest(World, T + 0.05);

    // Pure: a failed mask setup.
    {
        FRGLWorkCounters S;
        S.ScansOk = 2;
        S.RaySetup = ERGLSetupState::Ok;
        S.MaskSetup = ERGLSetupState::Failed;
        S.MaskSetupFailures = 1;
        S.RaysAttempted = 2 * kLwRaysPerScan;
        FLidarWorkCounters M;
        M.Backend = ELidarWorkBackend::Rgl;
        M.FoldRgl(S);
        const FString LM = FLidarWorkCounters::FormatLine(TEXT("periodic"), M);
        AddInfo(LM);
        TestEqual(TEXT("mask failed: rays_known=0"), LwStr(LM, TEXT("rays_known")), FString(TEXT("0")));
        TestEqual(TEXT("mask failed: rays_attempted=unavailable"), LwStr(LM, TEXT("rays_attempted")), FString(TEXT("unavailable")));
        TestEqual(TEXT("mask failed: rays_masked=unavailable"), LwStr(LM, TEXT("rays_masked")), FString(TEXT("unavailable")));
        TestEqual(TEXT("mask failed: rays_reason=mask_setup_failed"), LwStr(LM, TEXT("rays_reason")), FString(TEXT("mask_setup_failed")));
        // Sticky: a later fold of a session that looks healthy does not bring the values back.
        S.MaskSetup = ERGLSetupState::Ok;
        S.MaskSetupFailures = 0;
        M.FoldRgl(S);
        TestEqual(TEXT("sticky: rays_known stays 0"), LwStr(FLidarWorkCounters::FormatLine(TEXT("periodic"), M), TEXT("rays_known")),
                  FString(TEXT("0")));
    }
    // Pure: accepted scans whose rays are unknown (the pattern was cached before the counters came on).
    {
        FRGLWorkCounters S;
        S.ScansOk = 2;
        S.ScansOkRaysUnknown = 2;
        FLidarWorkCounters U;
        U.Backend = ELidarWorkBackend::Rgl;
        U.FoldRgl(S);
        const FString LU = FLidarWorkCounters::FormatLine(TEXT("periodic"), U);
        TestEqual(TEXT("unknown rays: rays_known=0"), LwStr(LU, TEXT("rays_known")), FString(TEXT("0")));
        TestEqual(TEXT("unknown rays: rays_attempted=unavailable"), LwStr(LU, TEXT("rays_attempted")), FString(TEXT("unavailable")));
        TestEqual(TEXT("unknown rays: rays_reason=ray_setup_failed"), LwStr(LU, TEXT("rays_reason")), FString(TEXT("ray_setup_failed")));
        TestEqual(TEXT("unknown rays: scans_ok_rays_unknown=2"), LwNum(*this, LU, TEXT("scans_ok_rays_unknown")), 2ll);
    }
    return true;
}

// Off: no line, and the scan is the same; on (the control) prints the registered line.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkDisabledNoOutputTest, "CarlaRGL.LidarWork.DisabledNoOutput",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkDisabledNoOutputTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FCVarGuard Switch(TEXT("carla.Lidar.WorkCounters"));
    SetCVar(TEXT("carla.Lidar.WorkCounters"), 0);
    TestFalse(TEXT("the switch is off"), FLidarWorkCounters::IsEnabled());

    const FVector SensorCm = BaseFor(98);
    AStaticMeshActor* Box = LwSpawnBox(World, SensorCm);
    if (!TestNotNull(TEXT("box"), Box)) return false;
    const double T = 21200.0;
    FRGLBackendImpl Backend;
    Backend.SetSimulationTime(T);
    const FRGLSessionConfig Config = LwRglConfig();
    FRGLSessionHandle Off = Backend.CreateSession(Config, World);
    FRGLSessionHandle On = Backend.CreateSession(Config, World);
    if (!TestNotNull(TEXT("session off"), Off) || !TestNotNull(TEXT("session on"), On))
    {
        if (On) Backend.DestroySession(On);
        if (Off) Backend.DestroySession(Off);
        Box->Destroy();
        return false;
    }
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    SM.RegisterSensor(Off, SensorCm, 7000.f, T);
    SM.RegisterSensor(On, SensorCm, 7000.f, T);
    SM.SyncStaticNow_ForTest(World, T);

    const FTransform SensorTf(FRotator::ZeroRotator, SensorCm);
    const int32 From = FLidarWorkCounters::LastLines_ForTest().Num();
    float AngleOff = 0.f;
    const FRGLTickResult ROff = Backend.Tick(Off, SensorTf, 0.1f, AngleOff, /*bNeedResults=*/true, false);
    TestEqual(TEXT("off: no lidar_work line"), FLidarWorkCounters::LastLines_ForTest().Num() - From, 0);

    Backend.EnableWorkCounters(On);
    FLidarWorkCounters Control;
    Control.Begin(ELidarWorkBackend::Rgl, static_cast<uint64>(reinterpret_cast<UPTRINT>(On)), 40, LidarWorkCounters::CarlaFrame(), false, 0.0);
    TestEqual(TEXT("on (control): the registered line"), LwLinesOf(Control.Inst, TEXT("registered"), From).Num(), 1);
    float AngleOn = 0.f;
    const FRGLTickResult ROn = Backend.Tick(On, SensorTf, 0.1f, AngleOn, true, false);

    TestTrue(TEXT("the box is hit"), ROff.TotalHits > 0);
    TestEqual(TEXT("same hits on / off"), ROn.TotalHits, ROff.TotalHits);
    if (TestEqual(TEXT("same point count on / off"), ROn.HitPoints.Num(), ROff.HitPoints.Num()))
    {
        int32 Diffs = 0;
        for (int32 i = 0; i < ROn.HitPoints.Num(); ++i)
        {
            Diffs += ROn.HitPoints[i].Equals(ROff.HitPoints[i], 0.0) ? 0 : 1;
        }
        TestEqual(TEXT("same points on / off"), Diffs, 0);
    }
    FRGLWorkCounters W;
    TestTrue(TEXT("on: counters"), Backend.GetWorkCounters(On, W));
    TestEqual(TEXT("on: one read-back ok"), static_cast<int64>(W.ReadbackOk), 1ll);

    SM.UnregisterSensor(On);
    SM.UnregisterSensor(Off);
    Backend.DestroySession(On);
    Backend.DestroySession(Off);
    Box->Destroy();
    SM.SyncStaticNow_ForTest(World, T + 0.05);
    return true;
}
}   // namespace LidarWorkCountersTests
#endif
