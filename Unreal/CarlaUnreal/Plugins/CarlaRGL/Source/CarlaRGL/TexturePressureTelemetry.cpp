// Copyright (c) 2026 RGL Integration for CARLA.
// Texture pressure telemetry: see TexturePressureTelemetry.h.

#include "TexturePressureTelemetry.h"
#include "Carla/Sensor/LidarWorkCounters.h"   // CarlaFrame / EpisodeSimTime: the same frame and time as lidar_work

#include <util/ue-header-guard-begin.h>
#include "Engine/World.h"
#include "Engine/Texture.h"
#include "Engine/Texture2D.h"
#include "Engine/StreamableRenderAsset.h"
#include "ContentStreaming.h"
#include "DynamicRHI.h"
#include "RHIGlobals.h"
#include "RHIStats.h"
#include "RHIDefinitions.h"
#include "HAL/IConsoleManager.h"
#include "Misc/Parse.h"
#include "UObject/UObjectIterator.h"
#include <util/ue-header-guard-end.h>

#include <cstdio>

namespace TexturePressureTelemetryImpl
{
    /// The value and the SetBy name of an int console variable; -1 / "missing" when it does not exist.
    static void ReadIntCVar(const TCHAR* Name, int32& OutValue, FString* OutSetBy)
    {
        IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(Name);
        if (Var == nullptr)
        {
            OutValue = -1;
            if (OutSetBy) *OutSetBy = TEXT("missing");
            return;
        }
        OutValue = Var->GetInt();
        if (OutSetBy)
        {
            // By name, never by number (the SetBy values changed between engine versions).
            *OutSetBy = GetConsoleVariableSetByName(static_cast<EConsoleVariableFlags>(Var->GetFlags() & ECVF_SetByMask));
        }
    }

    static FString U64(uint64 V) { return FString::Printf(TEXT("%llu"), static_cast<unsigned long long>(V)); }
    static FString I64(int64 V) { return FString::Printf(TEXT("%lld"), static_cast<long long>(V)); }
}

using namespace TexturePressureTelemetryImpl;

// ============================================================================
// Switch and registration
// ============================================================================

bool FTexturePressureTelemetry::ReadSwitch(const TCHAR* CommandLine, int32& OutEvery)
{
    OutEvery = 40;
    if (CommandLine == nullptr)
    {
        return false;
    }
    int32 On = 0;
    FParse::Value(CommandLine, TEXT("-texture-pressure-telemetry="), On);
    int32 EveryArg = 0;
    if (FParse::Value(CommandLine, TEXT("-texture-pressure-telemetry-every="), EveryArg))
    {
        OutEvery = FMath::Max(1, EveryArg);
    }
    return On != 0;
}

void FTexturePressureTelemetry::Start(bool bEnable, int32 InEvery)
{
    Stop();
    if (!bEnable)
    {
        return;   // off: no delegate, nothing runs
    }
    Every = FMath::Max(1, InEvery);
    TickHandle = FWorldDelegates::OnWorldPostActorTick.AddRaw(this, &FTexturePressureTelemetry::OnWorldPostActorTick);
}

void FTexturePressureTelemetry::Stop()
{
    if (TickHandle.IsValid())
    {
        FWorldDelegates::OnWorldPostActorTick.Remove(TickHandle);
        TickHandle.Reset();
    }
    bConfigPrinted = false;
    LastConfigKey.Reset();
    Worlds.Empty();
}

// ============================================================================
// Sampling
// ============================================================================

void FTexturePressureTelemetry::OnWorldPostActorTick(UWorld* World, ELevelTick /*TickType*/, float /*DeltaSeconds*/)
{
    if (World == nullptr || !World->IsGameWorld())
    {
        return;
    }
    TickAt(World, LidarWorkCounters::CarlaFrame());
}

FTexturePressureTelemetry::FWorldState& FTexturePressureTelemetry::StateFor(UWorld* World)
{
    const FObjectKey Key(World);
    if (FWorldState* Found = Worlds.Find(Key))
    {
        return *Found;
    }
    // A new world: drop the states of worlds that are gone (their textures and frames mean nothing any more).
    const bool bOtherWorldSeen = LastWorldSerial > 0;
    for (auto It = Worlds.CreateIterator(); It; ++It)
    {
        if (It.Key().ResolveObjectPtr() == nullptr)
        {
            It.RemoveCurrent();
        }
    }
    FWorldState& W = Worlds.Add(Key);
    W.WorldSerial = ++LastWorldSerial;
    W.NoBaselineReason = bOtherWorldSeen ? EDropState::WorldChanged : EDropState::FirstSample;
    return W;
}

void FTexturePressureTelemetry::TickAt(UWorld* World, uint64 Frame)
{
    if (World == nullptr)
    {
        return;
    }
    FWorldState& W = StateFor(World);
    if (W.bHaveLastFrame && Frame < W.LastFrame)
    {
        // A rollback (a new episode restarted the frame count): this World starts over.
        W.bDueValid = false;
        W.WorldSerial = ++LastWorldSerial;
        W.bHaveBaseline = false;
        W.PrevResident.Reset();
        W.NoBaselineReason = EDropState::FrameRollback;
    }
    W.bHaveLastFrame = true;
    W.LastFrame = Frame;
    if (!W.bDueValid)
    {
        W.bDueValid = true;
        W.NextDue = Frame;   // the first tick samples
    }
    if (Frame < W.NextDue)
    {
        return;   // the off-sample cost: one map lookup and one comparison
    }
    SampleAt(World, Frame);
    W.NextDue = (Frame / static_cast<uint64>(Every) + 1) * static_cast<uint64>(Every);
}

void FTexturePressureTelemetry::ReadPoolValues(FSample& S)
{
    ReadIntCVar(TEXT("r.Streaming.PoolSize"), S.PoolCVarMiB, &S.PoolCVarSetBy);
    ReadIntCVar(TEXT("r.Streaming.UseFixedPoolSize"), S.FixedPoolCVar, &S.FixedPoolSetBy);
    ReadIntCVar(TEXT("r.Streaming.LimitPoolSizeToVRAM"), S.LimitToVramCVar, &S.LimitToVramSetBy);
    ReadIntCVar(TEXT("r.Streaming.FullyLoadUsedTextures"), S.FullyLoadUsedTexturesCVar, nullptr);
    S.VramPercentage = GPoolSizeVRAMPercentage;

    // The RHI guard: RHIGetTextureMemoryStats dereferences GDynamicRHI unguarded, and NullRHI returns the initial values
    // (TotalGraphicsMemory = -1, sizes 0), which must not be printed as "nothing used".
    S.bRhiPresent = (GDynamicRHI != nullptr);
    S.bRhiInitialized = S.bRhiPresent && GIsRHIInitialized;
    S.bRhiVulkan = S.bRhiInitialized && RHIGetInterfaceType() == ERHIInterfaceType::Vulkan;
    if (S.bRhiVulkan)
    {
        FTextureMemoryStats Stats;
        RHIGetTextureMemoryStats(Stats);
        S.TotalGraphicsMemory = Stats.TotalGraphicsMemory;
        S.StreamingMemorySize = Stats.StreamingMemorySize;        // two atomics read one after the other: an approximation
        S.NonStreamingMemorySize = Stats.NonStreamingMemorySize;
        S.PoolHeadroom = Stats.ComputeAvailableMemorySize();
    }

    // The streamer exists only while texture streaming is enabled: GetRenderAssetStreamingManager() checks it is there,
    // so the pool is read only behind IsTextureStreamingEnabled(). Get_Concurrent: never create the collection here.
    FStreamingManagerCollection* Streaming = IStreamingManager::Get_Concurrent();
    S.bStreamingEnabled = (Streaming != nullptr) && Streaming->IsTextureStreamingEnabled();
    if (S.bStreamingEnabled)
    {
        S.PoolBytes = Streaming->GetRenderAssetStreamingManager().GetPoolSize();
    }
}

void FTexturePressureTelemetry::ScanResidency(UWorld* /*World*/, FWorldState& W, FSample& S)
{
    // The world's own serial and baseline (a new world or a rollback starts without one: see StateFor / TickAt).
    S.WorldSerial = W.WorldSerial;

    // Rule 1 / 2: no residency under a false RHI guard or without streaming (the resource states mean nothing then).
    if (!S.bRhiVulkan || !S.bStreamingEnabled)
    {
        W.bHaveBaseline = false;
        W.PrevResident.Reset();
        return;
    }

    const double StartSeconds = FPlatformTime::Seconds();
    TMap<FObjectKey, uint64> NextResident;
    NextResident.Reserve(W.PrevResident.Num());
    for (TObjectIterator<UTexture> It; It; ++It)
    {
        const UTexture* Texture = *It;
        if (Texture == nullptr || !Texture->GetClass()->IsChildOf(UTexture2D::StaticClass()))
        {
            continue;
        }
        ++S.TexturesScanned;
        if (Texture->GetResource() == nullptr)
        {
            ++S.ExcludedNoResource;
            continue;
        }
        const FStreamableRenderResourceState State = Texture->GetStreamableResourceState();
        if (!State.IsValid())
        {
            ++S.ExcludedStateInvalid;
            continue;
        }
        if (State.bSupportsVirtualStreaming || Texture->IsCurrentlyVirtualTextured())
        {
            ++S.ExcludedVirtual;
            continue;
        }
        // Through the base class: UTexture2D's CalcCumulativeLODSize is a final inline calling a non-exported function,
        // which a UTexture2D-typed call could inline into this module (an unresolved symbol in a modular link).
        const UStreamableRenderAsset& Asset = *Texture;
        auto LodBytes = [&Asset](int32 NumLODs) -> uint64
        {
            return NumLODs > 0 ? static_cast<uint64>(FMath::Max(0, Asset.CalcCumulativeLODSize(NumLODs))) : 0;
        };
        const uint64 Resident = LodBytes(State.NumResidentLODs);
        const uint64 Requested = LodBytes(State.NumRequestedLODs);
        const uint64 Full = LodBytes(State.MaxNumLODs);
        S.ResidentBytes += Resident;
        S.RequestedBytes += Requested;
        S.FullBytes += Full;
        S.TexturesStreamable += State.bSupportsStreaming ? 1 : 0;
        S.BelowRequested += (State.NumResidentLODs < State.NumRequestedLODs) ? 1 : 0;
        S.BelowFull += (State.NumResidentLODs < State.MaxNumLODs) ? 1 : 0;
        S.StreamPending += (State.NumResidentLODs != State.NumRequestedLODs) ? 1 : 0;

        // The drop (an approximation, not an eviction counter): max(0, previous - current) per texture.
        const FObjectKey Key(Texture);
        if (W.bHaveBaseline)
        {
            if (const uint64* Previous = W.PrevResident.Find(Key))
            {
                const uint64 Drop = ResidentDrop(*Previous, Resident);
                if (Drop > 0)
                {
                    S.DropBytes += Drop;
                    ++S.DropTextures;
                }
            }
        }
        NextResident.Add(Key, Resident);
    }
    S.Drop = W.bHaveBaseline ? EDropState::Valid : W.NoBaselineReason;
    W.PrevResident = MoveTemp(NextResident);
    W.bHaveBaseline = true;
    S.bResidencyScanned = true;
    S.ScanMs = (FPlatformTime::Seconds() - StartSeconds) * 1000.0;
}

void FTexturePressureTelemetry::SampleNow(UWorld* World)
{
    SampleAt(World, LidarWorkCounters::CarlaFrame());
}

void FTexturePressureTelemetry::SampleAt(UWorld* World, uint64 Frame)
{
    if (World == nullptr)
    {
        return;
    }
    FWorldState& W = StateFor(World);
    FSample S;
    S.Frame = Frame;
    S.bSimT = LidarWorkCounters::EpisodeSimTime(World, S.SimT);
    S.GFrame = static_cast<uint64>(GFrameCounter);
    ReadPoolValues(S);
    ScanResidency(World, W, S);

    // The config line: the first sample, and a sample whose pool values (the three CVars, their SetBy, the pool and the
    // VRAM percentage) differ from the last config line's.
    // pool_bytes as printed (-1 stands for unavailable, which rules 1 and 2 decide).
    const bool bPoolPrinted = S.bRhiVulkan && S.bStreamingEnabled;
    const FString ConfigKey = FString::Printf(TEXT("%d|%s|%d|%s|%d|%s|%lld|%d"),
        S.PoolCVarMiB, *S.PoolCVarSetBy, S.FixedPoolCVar, *S.FixedPoolSetBy, S.LimitToVramCVar, *S.LimitToVramSetBy,
        static_cast<long long>(bPoolPrinted ? S.PoolBytes : -1), S.VramPercentage);
    if (!bConfigPrinted || ConfigKey != LastConfigKey)
    {
        bConfigPrinted = true;
        LastConfigKey = ConfigKey;
        Emit(FormatLine(TEXT("config"), S));
    }
    Emit(FormatLine(TEXT("sample"), S));
}

// ============================================================================
// The line
// ============================================================================

FString FTexturePressureTelemetry::FormatLine(const TCHAR* Kind, const FSample& S)
{
    const bool bConfig = (FCString::Strcmp(Kind, TEXT("config")) == 0);
    const FString Unavailable(TEXT("unavailable"));
    FString Reasons;

    // Rule 1: the RHI guard. Rule 2: streaming. They decide the pool and the residency columns (in this order).
    const TCHAR* RhiReason = !S.bRhiPresent ? TEXT("rhi_null")
        : (!S.bRhiInitialized ? TEXT("rhi_not_initialized") : (!S.bRhiVulkan ? TEXT("rhi_not_vulkan") : nullptr));
    const TCHAR* PoolReason = RhiReason ? RhiReason : (!S.bStreamingEnabled ? TEXT("streaming_disabled") : nullptr);

    FString PoolBytes = Unavailable, PoolLimited = Unavailable;
    const bool bPoolLimited = (PoolReason == nullptr) && S.PoolBytes > 0;
    if (PoolReason == nullptr)
    {
        PoolBytes = I64(S.PoolBytes);
        PoolLimited = bPoolLimited ? TEXT("1") : TEXT("0");
    }
    // Rule 3: no total (Vulkan returns -1 when it does not know the VRAM size).
    FString TotalGraphics = Unavailable;
    const TCHAR* TotalReason = nullptr;
    if (RhiReason)
    {
        TotalReason = RhiReason;
    }
    else if (S.TotalGraphicsMemory <= 0)
    {
        TotalReason = TEXT("rhi_total_unknown");
    }
    else
    {
        TotalGraphics = I64(S.TotalGraphicsMemory);
    }
    if (!S.bStreamingEnabled)
    {
        Reasons += TEXT(" streaming=disabled streaming_reason=texture_streaming_not_enabled");
    }
    if (RhiReason)
    {
        Reasons += FString::Printf(TEXT(" rhi_reason=%s"), RhiReason);
    }
    if (PoolReason)
    {
        Reasons += FString::Printf(TEXT(" pool_reason=%s"), PoolReason);
    }
    if (TotalReason)
    {
        Reasons += FString::Printf(TEXT(" total_graphics_reason=%s"), TotalReason);
    }

    FString Line = FString::Printf(
        TEXT("texture_pressure kind=%s frame=%llu sim_t=%s gframe=%llu world_serial=%llu "
             "pool_cvar_mib=%d pool_cvar_setby=%s fixed_pool_cvar=%d fixed_pool_setby=%s limit_to_vram_cvar=%d "
             "limit_to_vram_setby=%s fully_load_used_textures_cvar=%d vram_percentage=%d "
             "pool_bytes=%s pool_limited=%s total_graphics_bytes=%s"),
        Kind, static_cast<unsigned long long>(S.Frame),
        S.bSimT ? *FString::Printf(TEXT("%.4f"), S.SimT) : TEXT("unavailable"),
        static_cast<unsigned long long>(S.GFrame), static_cast<unsigned long long>(S.WorldSerial),
        S.PoolCVarMiB, *S.PoolCVarSetBy, S.FixedPoolCVar, *S.FixedPoolSetBy, S.LimitToVramCVar, *S.LimitToVramSetBy,
        S.FullyLoadUsedTexturesCVar, S.VramPercentage, *PoolBytes, *PoolLimited, *TotalGraphics);
    if (!S.bSimT)
    {
        Reasons += TEXT(" sim_t_reason=no_episode");
    }
    if (bConfig)
    {
        return Line + Reasons;
    }

    // RHI bytes (rule 1), the headroom and over-pool (rules 1, 2, 4).
    FString Tracked = Unavailable, NonPool = Unavailable, Headroom = Unavailable, OverPool = Unavailable;
    if (RhiReason == nullptr)
    {
        Tracked = U64(S.StreamingMemorySize);
        NonPool = U64(S.NonStreamingMemorySize);
        if (PoolReason == nullptr)
        {
            if (bPoolLimited)
            {
                Headroom = I64(S.PoolHeadroom);
                OverPool = (S.StreamingMemorySize > static_cast<uint64>(S.PoolBytes)) ? TEXT("1") : TEXT("0");
            }
            else
            {
                Reasons += TEXT(" headroom_reason=pool_unlimited");
            }
        }
    }
    Line += FString::Printf(TEXT(" rhi_pool_tracked_bytes=%s rhi_nonpool_bytes=%s rhi_pool_headroom_bytes=%s rhi_over_pool=%s"),
        *Tracked, *NonPool, *Headroom, *OverPool);

    // Residency (rules 1 and 2), then the drop.
    if (PoolReason == nullptr && S.bResidencyScanned)
    {
        Line += FString::Printf(
            TEXT(" textures_scanned=%d textures_streamable=%d resident_bytes=%llu requested_bytes=%llu full_bytes=%llu "
                 "textures_below_requested=%d textures_below_full=%d textures_stream_pending=%d "
                 "textures_excluded_no_resource=%d textures_excluded_virtual=%d textures_excluded_state_invalid=%d"),
            S.TexturesScanned, S.TexturesStreamable, static_cast<unsigned long long>(S.ResidentBytes),
            static_cast<unsigned long long>(S.RequestedBytes), static_cast<unsigned long long>(S.FullBytes),
            S.BelowRequested, S.BelowFull, S.StreamPending, S.ExcludedNoResource, S.ExcludedVirtual, S.ExcludedStateInvalid);
        if (S.Drop == EDropState::Valid)
        {
            Line += FString::Printf(TEXT(" resident_drop_bytes=%llu resident_drop_textures=%d"),
                static_cast<unsigned long long>(S.DropBytes), S.DropTextures);
        }
        else
        {
            Line += TEXT(" resident_drop_bytes=unavailable resident_drop_textures=unavailable");
            Reasons += (S.Drop == EDropState::WorldChanged)    ? TEXT(" resident_drop_reason=world_changed")
                     : (S.Drop == EDropState::FrameRollback) ? TEXT(" resident_drop_reason=frame_rollback")
                                                             : TEXT(" resident_drop_reason=first_sample");
        }
    }
    else
    {
        Line += TEXT(" textures_scanned=unavailable textures_streamable=unavailable resident_bytes=unavailable "
                     "requested_bytes=unavailable full_bytes=unavailable textures_below_requested=unavailable "
                     "textures_below_full=unavailable textures_stream_pending=unavailable "
                     "textures_excluded_no_resource=unavailable textures_excluded_virtual=unavailable "
                     "textures_excluded_state_invalid=unavailable resident_drop_bytes=unavailable "
                     "resident_drop_textures=unavailable");
        Reasons += FString::Printf(TEXT(" residency_reason=%s"), PoolReason ? PoolReason : TEXT("not_scanned"));
    }
    Line += TEXT(" drop_substitute=net_resident_decrease_between_samples");

    // What Shipping never updates, and what no checked source counts: always unavailable, never 0.
    Line += TEXT(" required_bytes=unavailable wanted_bytes=unavailable budget_bytes=unavailable over_budget_bytes=unavailable "
                 "stats_reason=streamer_stats_not_updated_in_shipping "
                 "evicted_bytes=unavailable evicted_reason=no_counter_found_in_checked_sources");
    Line += S.bResidencyScanned ? FString::Printf(TEXT(" scan_ms=%.3f"), S.ScanMs) : FString(TEXT(" scan_ms=unavailable"));
    return Line + Reasons;
}

void FTexturePressureTelemetry::Emit(const FString& Line)
{
    // stderr in every configuration (Shipping compiles UE_LOG out; the measurements run the Shipping package).
    fprintf(stderr, "%s\n", TCHAR_TO_UTF8(*Line));
#if !UE_BUILD_SHIPPING
    if (Lines_ForTest.Num() >= 4096)
    {
        Lines_ForTest.RemoveAt(0, 2048);
    }
    Lines_ForTest.Add(Line);
#endif
}
