// Copyright (c) 2026 RGL Integration for CARLA.
// Texture pressure telemetry (-texture-pressure-telemetry=1): the texture_pressure line (pure), what a sample prints
// under the tests' -nullrhi (every RHI, pool and residency value unavailable with its reason, never 0), the pool CVar
// read-back, the config line's rule, and the switch. Independent of RGL (no GPU).

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS
#include "../TexturePressureTelemetry.h"

namespace TexturePressureTests
{
static UWorld* TpGameWorld()
{
    for (const FWorldContext& Ctx : GEngine->GetWorldContexts())
        if (Ctx.WorldType == EWorldType::Game || Ctx.WorldType == EWorldType::PIE) return Ctx.World();
    return nullptr;
}

static bool TpValue(const FString& Line, const TCHAR* Key, FString& Out)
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

static FString TpStr(const FString& Line, const TCHAR* Key)
{
    FString V;
    return TpValue(Line, Key, V) ? V : FString(TEXT("<missing>"));
}

static int32 TpCount(const TArray<FString>& Lines, const TCHAR* Kind, int32 From = 0)
{
    const FString Prefix = FString::Printf(TEXT("texture_pressure kind=%s "), Kind);
    int32 N = 0;
    for (int32 i = FMath::Max(0, From); i < Lines.Num(); ++i)
    {
        N += Lines[i].StartsWith(Prefix, ESearchCase::CaseSensitive) ? 1 : 0;
    }
    return N;
}

static FString TpLast(const TArray<FString>& Lines, const TCHAR* Kind)
{
    const FString Prefix = FString::Printf(TEXT("texture_pressure kind=%s "), Kind);
    for (int32 i = Lines.Num() - 1; i >= 0; --i)
    {
        if (Lines[i].StartsWith(Prefix, ESearchCase::CaseSensitive))
        {
            return Lines[i];
        }
    }
    return FString();
}

/// A sample whose every guard holds (a Vulkan RHI with streaming): 4096 MiB pool, 24 GiB of VRAM, a residency scan.
static FTexturePressureTelemetry::FSample TpHealthySample()
{
    FTexturePressureTelemetry::FSample S;
    S.Frame = 400;
    S.bSimT = true;
    S.SimT = 20.0;
    S.GFrame = 1000;
    S.WorldSerial = 1;
    S.PoolCVarMiB = 4000;
    S.PoolCVarSetBy = TEXT("Scalability");
    S.FixedPoolCVar = 0;
    S.FixedPoolSetBy = TEXT("Constructor");
    S.LimitToVramCVar = 0;
    S.LimitToVramSetBy = TEXT("Constructor");
    S.VramPercentage = 70;
    S.bRhiPresent = true;
    S.bRhiInitialized = true;
    S.bRhiVulkan = true;
    S.bStreamingEnabled = true;
    S.PoolBytes = 4096ll * 1024 * 1024;
    S.TotalGraphicsMemory = 24ll * 1024 * 1024 * 1024;
    S.StreamingMemorySize = 3000ull * 1024 * 1024;
    S.NonStreamingMemorySize = 500ull * 1024 * 1024;
    S.PoolHeadroom = S.PoolBytes - static_cast<int64>(S.StreamingMemorySize);
    S.bResidencyScanned = true;
    S.TexturesScanned = 10;
    S.TexturesStreamable = 8;
    S.ResidentBytes = 1000;
    S.RequestedBytes = 1200;
    S.FullBytes = 2000;
    S.Drop = FTexturePressureTelemetry::EDropState::FirstSample;
    S.ScanMs = 0.25;
    return S;
}

/// The pool CVar for one test (restored by value, set by code).
struct FTpPoolCVarGuard
{
    int32 Old;
    FTpPoolCVarGuard() : Old(IConsoleManager::Get().FindConsoleVariable(TEXT("r.Streaming.PoolSize"))->GetInt()) {}
    ~FTpPoolCVarGuard() { IConsoleManager::Get().FindConsoleVariable(TEXT("r.Streaming.PoolSize"))->Set(Old, ECVF_SetByCode); }
    static void Set(int32 V) { IConsoleManager::Get().FindConsoleVariable(TEXT("r.Streaming.PoolSize"))->Set(V, ECVF_SetByCode); }
};

// ============================================================================
// The line (pure)
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressureLineSchemaTest, "CarlaRGL.TexturePressure.LineSchemaAndUnavailable",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressureLineSchemaTest::RunTest(const FString& Parameters)
{
    FTexturePressureTelemetry::FSample S = TpHealthySample();
    const FString L = FTexturePressureTelemetry::FormatLine(TEXT("sample"), S);
    AddInfo(L);
    TestTrue(TEXT("starts with texture_pressure kind=sample"), L.StartsWith(TEXT("texture_pressure kind=sample ")));
    // What Shipping never updates and what no checked source counts: always unavailable with the reason.
    for (const TCHAR* Key : { TEXT("required_bytes"), TEXT("wanted_bytes"), TEXT("budget_bytes"), TEXT("over_budget_bytes"),
                              TEXT("evicted_bytes") })
    {
        TestEqual(FString::Printf(TEXT("%s=unavailable"), Key), TpStr(L, Key), FString(TEXT("unavailable")));
    }
    TestEqual(TEXT("stats_reason"), TpStr(L, TEXT("stats_reason")), FString(TEXT("streamer_stats_not_updated_in_shipping")));
    TestEqual(TEXT("evicted_reason"), TpStr(L, TEXT("evicted_reason")), FString(TEXT("no_counter_found_in_checked_sources")));
    TestEqual(TEXT("drop_substitute"), TpStr(L, TEXT("drop_substitute")), FString(TEXT("net_resident_decrease_between_samples")));
    // Healthy values are printed.
    TestEqual(TEXT("pool_bytes"), TpStr(L, TEXT("pool_bytes")), FString::Printf(TEXT("%lld"), static_cast<long long>(S.PoolBytes)));
    TestEqual(TEXT("pool_limited=1"), TpStr(L, TEXT("pool_limited")), FString(TEXT("1")));
    TestEqual(TEXT("rhi_over_pool=0"), TpStr(L, TEXT("rhi_over_pool")), FString(TEXT("0")));
    TestEqual(TEXT("resident_bytes"), TpStr(L, TEXT("resident_bytes")), FString(TEXT("1000")));
    TestEqual(TEXT("pool_cvar_setby by name"), TpStr(L, TEXT("pool_cvar_setby")), FString(TEXT("Scalability")));
    // The first sample has no drop baseline; a new world drops it.
    TestEqual(TEXT("first sample: resident_drop_bytes=unavailable"), TpStr(L, TEXT("resident_drop_bytes")), FString(TEXT("unavailable")));
    TestEqual(TEXT("resident_drop_reason=first_sample"), TpStr(L, TEXT("resident_drop_reason")), FString(TEXT("first_sample")));
    S.Drop = FTexturePressureTelemetry::EDropState::WorldChanged;
    TestEqual(TEXT("resident_drop_reason=world_changed"),
              TpStr(FTexturePressureTelemetry::FormatLine(TEXT("sample"), S), TEXT("resident_drop_reason")), FString(TEXT("world_changed")));
    S.Drop = FTexturePressureTelemetry::EDropState::FrameRollback;
    TestEqual(TEXT("resident_drop_reason=frame_rollback"),
              TpStr(FTexturePressureTelemetry::FormatLine(TEXT("sample"), S), TEXT("resident_drop_reason")), FString(TEXT("frame_rollback")));
    S.Drop = FTexturePressureTelemetry::EDropState::Valid;
    S.DropBytes = 64;
    S.DropTextures = 2;
    const FString LV = FTexturePressureTelemetry::FormatLine(TEXT("sample"), S);
    TestEqual(TEXT("valid drop: resident_drop_bytes=64"), TpStr(LV, TEXT("resident_drop_bytes")), FString(TEXT("64")));
    TestEqual(TEXT("valid drop: resident_drop_textures=2"), TpStr(LV, TEXT("resident_drop_textures")), FString(TEXT("2")));

    // The RHI guard, in its order: null, not initialized, not Vulkan.
    struct FGuardCase { bool bPresent; bool bInit; bool bVulkan; const TCHAR* Reason; };
    const FGuardCase Cases[] = {
        { false, false, false, TEXT("rhi_null") },
        { true, false, false, TEXT("rhi_not_initialized") },
        { true, true, false, TEXT("rhi_not_vulkan") } };
    for (const FGuardCase& Case : Cases)
    {
        FTexturePressureTelemetry::FSample G = TpHealthySample();
        G.bRhiPresent = Case.bPresent;
        G.bRhiInitialized = Case.bInit;
        G.bRhiVulkan = Case.bVulkan;
        const FString LG = FTexturePressureTelemetry::FormatLine(TEXT("sample"), G);
        TestEqual(FString::Printf(TEXT("%s: rhi_pool_tracked_bytes=unavailable"), Case.Reason), TpStr(LG, TEXT("rhi_pool_tracked_bytes")),
                  FString(TEXT("unavailable")));
        TestEqual(FString::Printf(TEXT("%s: rhi_reason"), Case.Reason), TpStr(LG, TEXT("rhi_reason")), FString(Case.Reason));
        TestEqual(FString::Printf(TEXT("%s: pool_bytes=unavailable"), Case.Reason), TpStr(LG, TEXT("pool_bytes")), FString(TEXT("unavailable")));
        TestEqual(FString::Printf(TEXT("%s: pool_reason"), Case.Reason), TpStr(LG, TEXT("pool_reason")), FString(Case.Reason));
    }

    // An unlimited pool: no headroom, no over-pool.
    FTexturePressureTelemetry::FSample U = TpHealthySample();
    U.PoolBytes = 0;
    const FString LU = FTexturePressureTelemetry::FormatLine(TEXT("sample"), U);
    TestEqual(TEXT("unlimited: pool_limited=0"), TpStr(LU, TEXT("pool_limited")), FString(TEXT("0")));
    TestEqual(TEXT("unlimited: rhi_pool_headroom_bytes=unavailable"), TpStr(LU, TEXT("rhi_pool_headroom_bytes")), FString(TEXT("unavailable")));
    TestEqual(TEXT("unlimited: headroom_reason=pool_unlimited"), TpStr(LU, TEXT("headroom_reason")), FString(TEXT("pool_unlimited")));
    return true;
}

// ============================================================================
// A sample under -nullrhi
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressureNullRhiTest, "CarlaRGL.TexturePressure.NullRhiNotZeroFilled",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressureNullRhiTest::RunTest(const FString& Parameters)
{
    UWorld* World = TpGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FTexturePressureTelemetry Tel;
    Tel.SampleNow(World);
    const FString L = TpLast(Tel.Lines_ForTest, TEXT("sample"));
    AddInfo(L);
    if (!TestFalse(TEXT("a sample line"), L.IsEmpty())) return false;
    TestEqual(TEXT("rhi_pool_tracked_bytes=unavailable (not 0)"), TpStr(L, TEXT("rhi_pool_tracked_bytes")), FString(TEXT("unavailable")));
    TestEqual(TEXT("rhi_reason=rhi_not_vulkan"), TpStr(L, TEXT("rhi_reason")), FString(TEXT("rhi_not_vulkan")));
    for (const TCHAR* Key : { TEXT("pool_bytes"), TEXT("pool_limited"), TEXT("total_graphics_bytes"), TEXT("resident_bytes"),
                              TEXT("rhi_nonpool_bytes"), TEXT("rhi_pool_headroom_bytes"), TEXT("textures_scanned") })
    {
        TestEqual(FString::Printf(TEXT("%s=unavailable"), Key), TpStr(L, Key), FString(TEXT("unavailable")));
    }
    TestEqual(TEXT("pool_reason = rhi_reason"), TpStr(L, TEXT("pool_reason")), TpStr(L, TEXT("rhi_reason")));
    TestEqual(TEXT("residency_reason = rhi_reason"), TpStr(L, TEXT("residency_reason")), TpStr(L, TEXT("rhi_reason")));
    TestEqual(TEXT("scan_ms=unavailable (no scan)"), TpStr(L, TEXT("scan_ms")), FString(TEXT("unavailable")));

    // Pure: a Vulkan RHI that does not know its VRAM size (TotalGraphicsMemory = -1).
    FTexturePressureTelemetry::FSample S = TpHealthySample();
    S.TotalGraphicsMemory = -1;
    const FString LT = FTexturePressureTelemetry::FormatLine(TEXT("sample"), S);
    TestEqual(TEXT("total -1: total_graphics_bytes=unavailable"), TpStr(LT, TEXT("total_graphics_bytes")), FString(TEXT("unavailable")));
    TestEqual(TEXT("total -1: total_graphics_reason=rhi_total_unknown"), TpStr(LT, TEXT("total_graphics_reason")),
              FString(TEXT("rhi_total_unknown")));
    return true;
}

// r.Streaming.PoolSize set by code: the line reads the value and names who set it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressurePoolReadbackTest, "CarlaRGL.TexturePressure.PoolReadbackMatchesCVar",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressurePoolReadbackTest::RunTest(const FString& Parameters)
{
    UWorld* World = TpGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestNotNull(TEXT("r.Streaming.PoolSize exists"), IConsoleManager::Get().FindConsoleVariable(TEXT("r.Streaming.PoolSize"))))
    {
        return false;
    }
    FTpPoolCVarGuard Guard;
    FTpPoolCVarGuard::Set(1234);
    FTexturePressureTelemetry Tel;
    Tel.SampleNow(World);
    const FString L = TpLast(Tel.Lines_ForTest, TEXT("sample"));
    AddInfo(L);
    TestEqual(TEXT("pool_cvar_mib=1234"), TpStr(L, TEXT("pool_cvar_mib")), FString(TEXT("1234")));
    TestEqual(TEXT("pool_cvar_setby = the name of ECVF_SetByCode"), TpStr(L, TEXT("pool_cvar_setby")),
              FString(GetConsoleVariableSetByName(ECVF_SetByCode)));
    TestEqual(TEXT("the config line too"), TpStr(TpLast(Tel.Lines_ForTest, TEXT("config")), TEXT("pool_cvar_mib")), FString(TEXT("1234")));
    return true;
}

// The residency columns: under -nullrhi they are unavailable (rule 1: no scan); with a Vulkan RHI every scanned texture
// keeps resident <= full and requested <= full, and the exclusions are counted by reason. The drop of one texture is
// max(0, previous - current).
// Coverage note: the required runner starts the editor with -nullrhi, where this test takes the unavailable branch, so
// it cannot see a Vulkan scan that wrongly returns no texture. The Vulkan scan is covered by the package capability
// trial (the on run of the pc4090 gate: textures_scanned > 0 and resident <= full on the Vulkan package), not here.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressureResidencyTest, "CarlaRGL.TexturePressure.ResidencyScanBounded",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressureResidencyTest::RunTest(const FString& Parameters)
{
    TestEqual(TEXT("drop: 100 -> 60 = 40"), static_cast<int64>(FTexturePressureTelemetry::ResidentDrop(100, 60)), 40ll);
    TestEqual(TEXT("drop: 60 -> 100 = 0 (an increase is no drop)"), static_cast<int64>(FTexturePressureTelemetry::ResidentDrop(60, 100)), 0ll);
    TestEqual(TEXT("drop: 5 -> 5 = 0"), static_cast<int64>(FTexturePressureTelemetry::ResidentDrop(5, 5)), 0ll);

    UWorld* World = TpGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FTexturePressureTelemetry Tel;
    Tel.SampleNow(World);
    Tel.SampleNow(World);
    const FString L = TpLast(Tel.Lines_ForTest, TEXT("sample"));
    AddInfo(L);
    FString Scanned;
    if (TpValue(L, TEXT("textures_scanned"), Scanned) && Scanned.IsNumeric())
    {
        const int64 Resident = FCString::Atoi64(*TpStr(L, TEXT("resident_bytes")));
        const int64 Requested = FCString::Atoi64(*TpStr(L, TEXT("requested_bytes")));
        const int64 Full = FCString::Atoi64(*TpStr(L, TEXT("full_bytes")));
        TestTrue(TEXT("resident <= full"), Resident <= Full);
        TestTrue(TEXT("requested <= full"), Requested <= Full);
        for (const TCHAR* Key : { TEXT("textures_excluded_no_resource"), TEXT("textures_excluded_virtual"),
                                  TEXT("textures_excluded_state_invalid") })
        {
            TestTrue(FString::Printf(TEXT("%s is a count"), Key), TpStr(L, Key).IsNumeric());
        }
        TestTrue(TEXT("second sample: the drop has a baseline"), TpStr(L, TEXT("resident_drop_bytes")).IsNumeric());
    }
    else
    {
        AddInfo(TEXT("no residency scan under this RHI (rule 1): the Vulkan scan is covered by the package capability trial, not by this test"));
        for (const TCHAR* Key : { TEXT("textures_scanned"), TEXT("resident_bytes"), TEXT("requested_bytes"), TEXT("full_bytes"),
                                  TEXT("textures_excluded_no_resource"), TEXT("textures_excluded_virtual"),
                                  TEXT("textures_excluded_state_invalid"), TEXT("resident_drop_bytes") })
        {
            TestEqual(FString::Printf(TEXT("%s=unavailable"), Key), TpStr(L, Key), FString(TEXT("unavailable")));
        }
        TestTrue(TEXT("residency_reason given"), TpStr(L, TEXT("residency_reason")) != TEXT("<missing>"));
    }
    return true;
}

// kind=config on the first sample and on the first sample after a pool CVar changed, never otherwise.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressureConfigLineTest, "CarlaRGL.TexturePressure.ConfigLineOnChangeOnly",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressureConfigLineTest::RunTest(const FString& Parameters)
{
    UWorld* World = TpGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FTpPoolCVarGuard Guard;
    FTpPoolCVarGuard::Set(2000);
    FTexturePressureTelemetry Tel;
    Tel.SampleNow(World);
    Tel.SampleNow(World);
    Tel.SampleNow(World);
    TestEqual(TEXT("3 samples"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 3);
    TestEqual(TEXT("one config line (the first sample)"), TpCount(Tel.Lines_ForTest, TEXT("config")), 1);
    TestTrue(TEXT("the config line comes first"), Tel.Lines_ForTest.Num() > 0 && Tel.Lines_ForTest[0].StartsWith(TEXT("texture_pressure kind=config ")));

    const int32 From = Tel.Lines_ForTest.Num();
    FTpPoolCVarGuard::Set(2001);
    Tel.SampleNow(World);
    Tel.SampleNow(World);
    TestEqual(TEXT("after the change: one more config line"), TpCount(Tel.Lines_ForTest, TEXT("config"), From), 1);
    TestEqual(TEXT("after the change: 2 samples"), TpCount(Tel.Lines_ForTest, TEXT("sample"), From), 2);
    TestEqual(TEXT("the new value"), TpStr(TpLast(Tel.Lines_ForTest, TEXT("config")), TEXT("pool_cvar_mib")), FString(TEXT("2001")));
    return true;
}

// Off registers nothing (no delegate, no line); on (the control) registers the post-actor-tick delegate, samples on the
// first tick and then only when the frame reaches the next multiple of N.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressureDisabledNoOutputTest, "CarlaRGL.TexturePressure.DisabledNoOutput",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressureDisabledNoOutputTest::RunTest(const FString& Parameters)
{
    UWorld* World = TpGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    int32 Every = 0;
    TestFalse(TEXT("no switch: off"), FTexturePressureTelemetry::ReadSwitch(TEXT("-game -nullrhi"), Every));
    TestEqual(TEXT("no switch: every 40"), Every, 40);
    TestFalse(TEXT("=0: off"), FTexturePressureTelemetry::ReadSwitch(TEXT("-texture-pressure-telemetry=0"), Every));
    TestTrue(TEXT("=1: on"), FTexturePressureTelemetry::ReadSwitch(TEXT("-texture-pressure-telemetry=1 -texture-pressure-telemetry-every=7"), Every));
    TestEqual(TEXT("every=7"), Every, 7);
    FTexturePressureTelemetry::ReadSwitch(TEXT("-texture-pressure-telemetry=1 -texture-pressure-telemetry-every=0"), Every);
    TestEqual(TEXT("every=0 is 1"), Every, 1);

    FTexturePressureTelemetry Off;
    Off.Start(false, 40);
    TestFalse(TEXT("off: no delegate"), Off.IsRegistered());
    TestEqual(TEXT("off: no line"), Off.Lines_ForTest.Num(), 0);
    Off.Stop();

    FTexturePressureTelemetry On;
    On.Start(true, 40);
    TestTrue(TEXT("on (control): the delegate is registered"), On.IsRegistered());
    On.OnWorldPostActorTick(World, LEVELTICK_All, 0.05f);
    const int32 AfterFirst = On.Lines_ForTest.Num();
    TestTrue(TEXT("on: the first tick samples"), TpCount(On.Lines_ForTest, TEXT("sample")) == 1);
    On.OnWorldPostActorTick(World, LEVELTICK_All, 0.05f);   // the same CARLA frame: not due
    TestEqual(TEXT("on: no sample before the next multiple of N"), On.Lines_ForTest.Num(), AfterFirst);
    On.Stop();
    TestFalse(TEXT("stopped: no delegate"), On.IsRegistered());
    return true;
}
// Each World has its own schedule: two game worlds ticking at the same CARLA frame both sample (one does not use up
// the other's due frame), each with its own world_serial; a frame below a World's last frame (a rollback) samples that
// World again at once with a new serial.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTexturePressurePerWorldTest, "CarlaRGL.TexturePressure.PerWorldScheduleAndRollback",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FTexturePressurePerWorldTest::RunTest(const FString& Parameters)
{
    UWorld* WorldA = TpGameWorld(); if (!TestNotNull(TEXT("game world"), WorldA)) return false;
    UWorld* WorldB = UWorld::CreateWorld(EWorldType::Game, /*bInformEngineOfWorld=*/false, FName(TEXT("TpSecondWorld")));
    if (!TestNotNull(TEXT("a second game world"), WorldB)) return false;

    FTexturePressureTelemetry Tel;
    Tel.Start(true, 40);
    Tel.TickAt(WorldA, 1000);
    Tel.TickAt(WorldB, 1000);   // the same CARLA frame: B is due too
    TestEqual(TEXT("both worlds sample at frame 1000"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 2);
    TArray<FString> Serials;
    for (const FString& L : Tel.Lines_ForTest)
    {
        if (L.StartsWith(TEXT("texture_pressure kind=sample "))) Serials.Add(TpStr(L, TEXT("world_serial")));
    }
    TestTrue(TEXT("each world its own serial"), Serials.Num() == 2 && Serials[0] != Serials[1]);

    Tel.TickAt(WorldA, 1010);
    Tel.TickAt(WorldB, 1010);
    TestEqual(TEXT("frame 1010: neither is due"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 2);
    Tel.TickAt(WorldA, 1040);
    Tel.TickAt(WorldB, 1040);
    TestEqual(TEXT("frame 1040 (a multiple of 40): both sample"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 4);

    const FString SerialBefore = TpStr(TpLast(Tel.Lines_ForTest, TEXT("sample")), TEXT("world_serial"));
    Tel.TickAt(WorldB, 5);   // a rollback of B: sampled at once (the old due frame 1080 is forgotten)
    TestEqual(TEXT("rollback: B samples at once"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 5);
    const FString Last = TpLast(Tel.Lines_ForTest, TEXT("sample"));
    TestEqual(TEXT("rollback: frame=5"), TpStr(Last, TEXT("frame")), FString(TEXT("5")));
    TestTrue(TEXT("rollback: a new world_serial"), TpStr(Last, TEXT("world_serial")) != SerialBefore);
    Tel.TickAt(WorldA, 1050);
    TestEqual(TEXT("A keeps its own due frame (1080)"), TpCount(Tel.Lines_ForTest, TEXT("sample")), 5);

    Tel.Stop();
    WorldB->DestroyWorld(/*bInformEngineOfWorld=*/false);
    return true;
}
}   // namespace TexturePressureTests
#endif
