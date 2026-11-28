// Copyright (c) 2026 RGL Integration for CARLA.
// Texture pressure telemetry (-texture-pressure-telemetry=1, default off): grep-friendly `texture_pressure` key=value
// lines on stderr. A `config` line (the texture streaming pool: CVars, who set them, the pool the streamer uses) on the
// first sample and whenever one of those values changes, and a `sample` line every N CARLA frames
// (-texture-pressure-telemetry-every=N, default 40): the RHI's texture memory and the streamer's pool, and a scan of the
// 2D textures' resident / requested / full mip bytes.
//
// What Shipping cannot give is printed as unavailable with a reason, never as 0: the streamer's required / wanted /
// budget / over-budget values (updated only with STATS or in Test builds), an eviction counter (none found), and the
// RHI and pool values under a non-Vulkan or uninitialized RHI (NullRHI returns its initial values). resident_drop_* is
// an approximation (per texture, the decrease of resident bytes between two samples), not an eviction counter.
//
// Off: the delegate is never registered (nothing runs). On: game thread only (FWorldDelegates::OnWorldPostActorTick).

#pragma once

#include "CoreMinimal.h"
#include "UObject/ObjectKey.h"
#include "Delegates/IDelegateInstance.h"
#include "Engine/EngineBaseTypes.h"

class UWorld;

class FTexturePressureTelemetry
{
public:
    /// -texture-pressure-telemetry=<0|1> and -texture-pressure-telemetry-every=<N> from CommandLine (FParse::Value: every
    /// configuration, Shipping included). Returns the switch; OutEvery is at least 1 (default 40).
    static bool ReadSwitch(const TCHAR* CommandLine, int32& OutEvery);

    /// Registers the post-actor-tick delegate when bEnable; with bEnable false nothing is registered.
    void Start(bool bEnable, int32 InEvery);
    /// Removes the delegate (no-op when none) and forgets every baseline.
    void Stop();
    bool IsRegistered() const { return TickHandle.IsValid(); }

    /// Why the drop columns have no value.
    enum class EDropState : uint8 { Valid, FirstSample, WorldChanged, FrameRollback };

    /// Everything one line prints, read before the line is formatted (FormatLine is pure).
    struct FSample
    {
        uint64 Frame = 0;
        bool bSimT = false;
        double SimT = 0.0;
        uint64 GFrame = 0;
        uint64 WorldSerial = 0;
        // The pool's CVars (always printed) and the RHI's pool percentage.
        int32 PoolCVarMiB = -1;
        FString PoolCVarSetBy;
        int32 FixedPoolCVar = 0;
        FString FixedPoolSetBy;
        int32 LimitToVramCVar = 0;
        FString LimitToVramSetBy;
        int32 FullyLoadUsedTexturesCVar = 0;
        int32 VramPercentage = 0;
        // The guards, in the order of the invalidation rules.
        bool bRhiPresent = false;       // GDynamicRHI != nullptr
        bool bRhiInitialized = false;   // GIsRHIInitialized
        bool bRhiVulkan = false;        // RHIGetInterfaceType() == Vulkan
        bool bStreamingEnabled = false; // IsTextureStreamingEnabled() (the streamer exists)
        // RHI and pool (raw; the rules decide what is printed).
        int64 PoolBytes = 0;            // GetPoolSize()
        int64 TotalGraphicsMemory = -1;
        uint64 StreamingMemorySize = 0; // printed as rhi_pool_tracked_bytes (on Vulkan: every texture not excluded)
        uint64 NonStreamingMemorySize = 0;
        int64 PoolHeadroom = 0;         // FTextureMemoryStats::ComputeAvailableMemorySize()
        // The residency scan (2D textures with a resource, a valid state, not virtual).
        bool bResidencyScanned = false;
        int32 TexturesScanned = 0;
        int32 TexturesStreamable = 0;
        int32 ExcludedNoResource = 0;
        int32 ExcludedVirtual = 0;
        int32 ExcludedStateInvalid = 0;
        int32 BelowRequested = 0;
        int32 BelowFull = 0;
        int32 StreamPending = 0;
        uint64 ResidentBytes = 0;
        uint64 RequestedBytes = 0;
        uint64 FullBytes = 0;
        EDropState Drop = EDropState::FirstSample;
        uint64 DropBytes = 0;
        int32 DropTextures = 0;
        double ScanMs = 0.0;
    };

    /// The line of Kind (config or sample) for S, after the invalidation rules: (1) an RHI guard false: pool, total
    /// graphics, RHI and residency columns unavailable with that reason; (2) streaming disabled: pool and residency
    /// unavailable (streaming_disabled); (3) total graphics memory <= 0: unavailable (rhi_total_unknown); (4) an
    /// unlimited pool: headroom and over-pool unavailable (pool_unlimited). A config line carries the pool part only.
    static FString FormatLine(const TCHAR* Kind, const FSample& S);

    /// max(0, Previous - Current): one texture's resident decrease between two samples.
    static uint64 ResidentDrop(uint64 Previous, uint64 Current) { return Previous > Current ? Previous - Current : 0; }

    /// The delegate: TickAt(World, the current CARLA frame) for a game world.
    void OnWorldPostActorTick(UWorld* World, ELevelTick TickType, float DeltaSeconds);

    /// The schedule of one World at Frame (the delegate's body and the tests' seam). Each World has its own due frame,
    /// baseline and serial, so several game worlds ticking at the same CARLA frame each sample. A World samples on its
    /// first tick and then at its first tick on or after each multiple of Every; a frame below the World's last frame
    /// (a rollback) resets that World (a sample now, a new serial, no drop baseline: resident_drop_reason=frame_rollback).
    void TickAt(UWorld* World, uint64 Frame);

    /// One sample of World now at the current CARLA frame, whatever the schedule: a config line first when the pool
    /// values changed (or none was printed), then the sample line.
    void SampleNow(UWorld* World);

#if !UE_BUILD_SHIPPING
    /// Lines printed by this instance (newest last; capped).
    TArray<FString> Lines_ForTest;
#endif

private:
    /// The state of one World (keyed by the World): its schedule, its serial and its drop baseline.
    struct FWorldState
    {
        bool bDueValid = false;
        uint64 NextDue = 0;
        bool bHaveLastFrame = false;
        uint64 LastFrame = 0;
        uint64 WorldSerial = 0;
        EDropState NoBaselineReason = EDropState::FirstSample;   // why the next scan has no baseline
        bool bHaveBaseline = false;
        TMap<FObjectKey, uint64> PrevResident;   // per texture: the resident bytes at the previous sample
    };

    /// The state of World (created on first use, with the next serial; states of worlds that are gone are dropped).
    FWorldState& StateFor(UWorld* World);
    void SampleAt(UWorld* World, uint64 Frame);
    void ReadPoolValues(FSample& S);
    void ScanResidency(UWorld* World, FWorldState& W, FSample& S);
    void Emit(const FString& Line);

    FDelegateHandle TickHandle;
    int32 Every = 40;
    // The config line (the pool is process-wide): printed on the first sample and when the pool values change.
    bool bConfigPrinted = false;
    FString LastConfigKey;
    uint64 LastWorldSerial = 0;
    TMap<FObjectKey, FWorldState> Worlds;
};
