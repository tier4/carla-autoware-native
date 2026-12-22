// Copyright (c) 2026 RGL Integration for CARLA.
// Implementation of IRGLBackend that wraps all rgl_* API calls.
// This file lives in the CarlaRGL module so that RGL library linkage
// is fully isolated from the Carla module.

#pragma once

#include "Carla/RGL/IRGLBackend.h"
#include "RGLVisibilitySampling.h"

#ifdef WITH_RGL

#include <util/disable-ue4-macros.h>
#include <rgl/api/core.h>
#include <rgl/api/extensions/ros2.h>
#include "RGLUdpStamp.h"
#include <util/enable-ue4-macros.h>

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

/// Point cloud format definitions matching AWSIM's PointCloudFormatLibrary.
/// See: AWSIM/Assets/Awsim/Scripts/Entity/Sensor/Lidar/PointCloudFormatLibrary.cs
struct FRGLPointCloudFormat
{
    const char* Name;
    const rgl_field_t* Fields;
    int32 FieldCount;
};

/// Session state holding all RGL graph nodes and buffers for one LiDAR sensor.
/// Replaces ARGLLidar::FRGLLidarImpl from the monolithic implementation.
struct FRGLSession
{
    // ---- Graph nodes ----
    rgl_node_t UseRaysNode = nullptr;
    rgl_node_t SetRangeNode = nullptr;
    rgl_node_t SetRingIdsNode = nullptr;
    rgl_node_t RaysTransformNode = nullptr;
    rgl_node_t RaytraceNode = nullptr;
    rgl_node_t CompactNode = nullptr;
    rgl_node_t ToSensorNode = nullptr;
    rgl_node_t YieldNode = nullptr;
    rgl_node_t Ue5ToRos2Node = nullptr;
    rgl_node_t FormatNode = nullptr;
    rgl_node_t Ros2PublishNode = nullptr;
    rgl_node_t UdpPublishNode = nullptr;  // UDP raw packet publish (optional)
    rgl_node_t AngularNoiseRayNode = nullptr;
    rgl_node_t AngularNoiseHitpointNode = nullptr;
    rgl_node_t DistanceNoiseNode = nullptr;

    // ---- Ray pattern buffers ----
    TArray<rgl_mat3x4f> RayTransforms;
    TArray<int32> RingIds;
    TArray<rgl_vec2f> RayRanges;  // per-ray range (min,max) in meters; empty = uniform
    TArray<int8> RayMask;  // per-ray mask (1=enabled, 0=masked); empty = no mask

    // ---- Cache state ----
    bool bRayPatternCached = false;
    int32 CachedTotalRays = 0;

    // ---- Configuration (copied from CreateSession) ----
    FRGLSessionConfig Config;

    // ---- World reference (for scene manager updates during Tick) ----
    TWeakObjectPtr<UWorld> World;

    // ---- ROS2 state ----
    bool bRos2Active = false;
    bool bUdpActive = false;

    // ---- Wall stamp mode of the UDP packets (-ros2-stamp-clock=wall; see RGLUdpStamp.h) ----
    bool bUdpWallStamp = false;                // set with the UDP node when the run is in wall mode
    std::string UdpStampLidar;                 // name in captures.log ("udp-<dest ip>-<dest port>")
    RGLUdpStamp::FPacketTiming UdpTiming;      // packet timing of the model and return count
    bool bUdpPending = false;                  // a capture whose graph run was started, outcome not yet known
    RGLUdpStamp::FCapture UdpPending;

    // ---- Self cutout (rgl_self_cutout_radius; see IRGLBackend::SetSelfCutout) ----
    TWeakObjectPtr<AActor> SelfCutoutVehicle;
    float SelfCutoutRadiusCm = 0.0f;           // <= 0 = off
    float SelfCutoutMinElevationDeg = 0.0f;    // vertical field of view of the ray pattern
    float SelfCutoutMaxElevationDeg = 0.0f;

    // ---- The sensor's carrier (see IRGLBackend::SetAuditParent; the audit and the scene sync use it) ----
    TWeakObjectPtr<AActor> AuditParent;        // root of the sensor's attach chain; null = not attached

    // ---- Debug hit dump (rgl.Debug.HitDumpDir) ----
    uint64 HitDumpScans = 0;                   // raytraces seen while the dump is on
    bool bHitDumpReported = false;             // first written file announced
    bool bHitDumpFailureReported = false;      // first failure announced

    // ---- tier4: object-level returns (IRGLBackend::SetObjectHitCounting / GetObjectHits) ----
    bool bVisibilityOnly = false;              // Config.bVisibilityOnly: traces a ray subset, only counts (always)
    bool bCountObjectHits = false;             // CountYieldNode is attached and read back after each capture
    rgl_node_t CountYieldNode = nullptr;       // Yield(ENTITY_ID_I32), child of CompactNode
    TSet<const void*> CountSubscribers;        // who asked for the counting (full-resolution sessions)
    bool bCountPending = false;                // a counted capture ran; its ids are not read back yet
    uint64 PendingFrame = 0;                   // GFrameCounter of that capture
    double PendingSceneTime = 0.0;             // simulation time of that frame (s)
    int32 PendingRaysCast = 0;
    FRGLObjectHits LatestHits;                 // the latest counted capture read back
    bool bCountFailureReported = false;
    TArray<int32> EntityIdScratch;
    std::vector<uint32_t> CountScratch;
    // Full pattern (GenerateRayPattern): azimuth steps, step angle and ray count; visibility-only sessions trace the
    // subset RGLVisibilitySampling selects from it.
    int32 PatternSteps = 0;
    float PatternStepDeg = 0.0f;
    int32 FullPatternRays = 0;
    RGLVisibilitySampling::Strategy VisibilityStrategy = RGLVisibilitySampling::Strategy::Lattice;
    int32 VisibilityStride = 1;                // K = round(1 / rgl_visibility_ray_ratio)
    int32 VisibilityShift = 0;                 // lattice shift a (chosen with the first pattern)

    bool AllNodesValid() const
    {
        if (bVisibilityOnly)
        {
            // rays -> range -> rays transform -> raytrace -> compact -> yield(ENTITY_ID)
            return UseRaysNode && SetRangeNode && RaysTransformNode && RaytraceNode && CompactNode && CountYieldNode;
        }
        return UseRaysNode && SetRangeNode && RaysTransformNode && RaytraceNode &&
               CompactNode && ToSensorNode && YieldNode;
        // Optional nodes (not validated here):
        //   FormatNode, Ros2PublishNode (only when ROS2 topic is set)
        //   UdpPublishNode               (only when UDP is enabled and the
        //                                 RGL UDP extension is present)
    }
};

/// Concrete IRGLBackend implementation using the RGL library.
class FRGLBackendImpl : public IRGLBackend
{
public:
    virtual ~FRGLBackendImpl();

    virtual FRGLSessionHandle CreateSession(const FRGLSessionConfig& Config, UWorld* World) override;
    virtual void DestroySession(FRGLSessionHandle Handle) override;
    virtual void SetSimulationTime(double InSimulationTime) override { SimulationTime = InSimulationTime; }
    virtual void SetStampClock(carla::ros2::StampClockRuntime* InClock, uint32 InEpisode) override;

    /// Test seam: called at each step of a wall-mode UDP capture, in order. Step / A / B:
    /// "scene_time" / scene time ns / its frame, "offset" / interval k / o_c, "run" / capture_id / 0,
    /// "commit" / capture_id / 0, "fail" / capture_id / 0.
    using FUdpStampTrace = std::function<void(const char* Step, int64_t A, int64_t B)>;
    void SetUdpStampTraceForTest(FUdpStampTrace InTrace) { UdpStampTrace = std::move(InTrace); }

    /// Settles every capture still in flight. Runs right before any call that synchronizes all RGL graphs (a hook
    /// of the loader), and at the run's end and the backend's destruction.
    void FlushUdpCaptures();
    virtual FRGLTickResult Tick(
        FRGLSessionHandle Handle,
        const FTransform& SensorWorldTransform,
        float EffectiveDelta,
        float& InOutHorizontalAngle,
        bool bNeedResults,
        bool bNeedWorldPoints) override;
    virtual void SetSelfCutout(FRGLSessionHandle Handle, AActor* Vehicle, float RadiusCm) override;
    virtual void SetAuditParent(FRGLSessionHandle Handle, AActor* RootParent) override;

    // tier4: object-level returns
    virtual bool SetObjectHitCounting(FRGLSessionHandle Handle, const void* Subscriber, bool bEnable) override;
    virtual bool GetObjectHits(FRGLSessionHandle Handle, FRGLObjectHits& Out) override;
    virtual void GetActorCoverage(UWorld* World, TMap<uint32, FRGLActorCoverage>& Out) const override;
    virtual bool GetSceneDiagnostics(UWorld* World, FRGLSceneDiagnostics& Out) const override;
    virtual void RequestSceneSync(UWorld* World) override;

private:
    /// tier4: reads the ids of the session's counted capture back and counts them (LatestHits).
    /// No-op without a capture pending. Called before anything reruns the session's graph (its next Tick), by
    /// GetObjectHits and before the counting branch goes.
    void SettleObjectHits(FRGLSession* Session) const;
    /// tier4: uploads the visibility subset of the full pattern GenerateRayPattern just made (TotalRays rays). Returns the
    /// subset's ray count (0 on failure).
    int32 UploadVisibilityPattern(FRGLSession* Session, int32 TotalRays);

    double SimulationTime = -1.0;  // Elapsed since episode start; -1 = not set
    carla::ros2::StampClockRuntime* StampClock = nullptr;  // wall stamp mode only (see SetStampClock)
    uint32 StampClockEpisode = 0;
    std::map<std::string, const FRGLSession*> UdpWallNames;  // wall-mode UDP outputs alive, by name
    std::vector<FRGLSession*> UdpPendingSessions;            // sessions with a capture in flight
    FUdpStampTrace UdpStampTrace;

    /// Wall mode: whether the requested UDP output must be refused (fatal for the run, logged).
    bool RefuseWallUdp(const FLidarDescription& Desc);
    /// Wall mode: marks a session whose UDP node was created.
    void SetUpWallUdp(FRGLSession* Session, const FLidarDescription& Desc);
    /// Settles one session's capture in flight: recorded when its UDP node finished without error, otherwise
    /// counted as failed. Called before anything synchronizes that session's graph: by FlushUdpCaptures (before a
    /// call that synchronizes all graphs), at the start of its Tick (its own node updates synchronize its graph),
    /// in DestroySession, and before the object hit counting reads its graph back or changes it (SettleUdpCaptureNow).
    void SettleUdpCapture(FRGLSession* Session);
    /// SettleUdpCapture, and takes the session off UdpPendingSessions.
    void SettleUdpCaptureNow(FRGLSession* Session);
    void TraceUdp(const char* Step, int64_t A, int64_t B) const { if (UdpStampTrace) UdpStampTrace(Step, A, B); }

    /// Generate ray pattern transforms for the given session.
    /// Returns the total number of rays generated.
    int32 GenerateRayPattern(FRGLSession* Session, float DeltaSeconds, float& InOutHorizontalAngle);

    /// Collect results from the RGL graph into an FRGLTickResult.
    void CollectResults(FRGLSession* Session, const FTransform& SensorWorldTransform,
                        bool bNeedWorldPoints, FRGLTickResult& OutResult);
};

#else // !WITH_RGL

/// Stub implementation when RGL is not available.
class FRGLBackendImpl : public IRGLBackend
{
public:
    virtual ~FRGLBackendImpl() = default;

    virtual FRGLSessionHandle CreateSession(const FRGLSessionConfig& /*Config*/, UWorld* /*World*/) override
    {
        return nullptr;
    }

    virtual void DestroySession(FRGLSessionHandle /*Handle*/) override {}
    virtual void SetSimulationTime(double /*InSimulationTime*/) override {}

    virtual FRGLTickResult Tick(
        FRGLSessionHandle /*Handle*/,
        const FTransform& /*SensorWorldTransform*/,
        float /*EffectiveDelta*/,
        float& /*InOutHorizontalAngle*/,
        bool /*bNeedResults*/,
        bool /*bNeedWorldPoints*/) override
    {
        return FRGLTickResult();
    }
};

#endif // WITH_RGL
