#pragma once
#include "CoreMinimal.h"
#include "Carla/Sensor/LidarDescription.h"

class AActor;

using FRGLSessionHandle = void*;

struct FRGLSessionConfig
{
    FLidarDescription LidarDesc;
    FString Ros2Topic;
    FString Ros2FrameId;
    FString Ros2Reliability;
    FString Ros2Durability;
    FString Ros2History;
    int32 Ros2HistoryDepth = 5;
    FString Ros2Format;
};

struct FRGLTickResult
{
    TArray<FVector> HitPoints;       // sensor-local, meters (RGL coords)
    TArray<float> Distances;          // meters
    TArray<float> Intensities;
    int32 TotalHits = 0;
    TArray<FVector> WorldPoints;      // UE coords, cm (for debug draw)
    TArray<float> WorldIntensities;
};

/// Why a lidar tick did not scan (lidar_work skip_last_reason=). NoSession is counted by the sensor (no session to
/// write to); ZeroPoints is the ray_cast lidars' (no point requested this tick).
enum class ELidarWorkSkip : uint8
{
    None,
    NoSession,
    InvalidNodes,
    NoRays,
    ZeroScale,
    ZeroPoints,
};

/// State of a ray pattern / ray mask setup step of an RGL session, as the work counters saw it.
/// NotRun = not run since the counters were enabled; None = (mask only) the pattern has no mask.
enum class ERGLSetupState : uint8
{
    NotRun,
    Ok,
    Failed,
    None,
};

/// Work counters of one RGL session (-lidar-work-counters=1), cumulative since IRGLBackend::EnableWorkCounters.
/// Plain data: the backend fills it only for a session whose counters were enabled; with the switch off nothing is
/// written. The setup states travel with the counts so that the sensor decides rays_known= from one snapshot.
struct FRGLWorkCounters
{
    uint64 ScansOk = 0;              // rgl_graph_run accepted (not a GPU completion)
    uint64 ScansFailed = 0;          // rgl_graph_run returned an error
    uint64 ScansSkipped = 0;         // early returns of Tick after the session was found
    ELidarWorkSkip SkipLastReason = ELidarWorkSkip::None;
    uint64 RaysAttempted = 0;        // CachedTotalRays per accepted run, only while RaySetup == Ok
    uint64 RaysMasked = 0;           // rays cut by the ray mask per accepted run, only while MaskSetup == Ok
    uint64 ScansOkRaysUnknown = 0;   // accepted runs counted while RaySetup != Ok
    ERGLSetupState RaySetup = ERGLSetupState::NotRun;
    ERGLSetupState MaskSetup = ERGLSetupState::NotRun;
    uint32 RaySetupFailures = 0;
    uint32 MaskSetupFailures = 0;
    int32 RaysPerScan = 0;           // CachedTotalRays of the current pattern (0 = none yet)
    uint64 ReadbackOk = 0;           // result read-backs (bNeedResults) that succeeded, zero points included
    uint64 ReadbackFailed = 0;
};

class IRGLBackend
{
public:
    virtual ~IRGLBackend() = default;
    virtual FRGLSessionHandle CreateSession(const FRGLSessionConfig& Config, UWorld* World) = 0;
    virtual void DestroySession(FRGLSessionHandle Handle) = 0;
    /// Set simulation time (elapsed since episode start) for ROS2 timestamp synchronization.
    virtual void SetSimulationTime(double InSimulationTime) = 0;
    virtual FRGLTickResult Tick(
        FRGLSessionHandle Handle,
        const FTransform& SensorWorldTransform,
        float EffectiveDelta,
        float& InOutHorizontalAngle,
        bool bNeedResults,
        bool bNeedWorldPoints) = 0;
    /// Self cutout (rgl_self_cutout_radius): the surfaces of Vehicle within RadiusCm of this sensor
    /// and inside its vertical field of view are left out of the scene, for every sensor (other
    /// vehicles' included); the radius should stay about the size of the sensor's housing.
    /// Vehicle may be nullptr (sensor not attached to a vehicle yet). RadiusCm <= 0 = off.
    /// The sensor calls it again whenever the vehicle it is attached to changes.
    virtual void SetSelfCutout(FRGLSessionHandle /*Handle*/, AActor* /*Vehicle*/, float /*RadiusCm*/) {}
    /// The actor at the root of this sensor's attach chain (nullptr = not attached). Not only for the scene audit
    /// (rgl.Scene.Audit, parent_stream_radius_m): the scene sync uses it too (on World Partition maps the parts of
    /// a sensor's carrier keep their registration at any distance, and the stream warning looks at the carrier's
    /// streaming source). The sensor calls it every tick before Tick().
    virtual void SetAuditParent(FRGLSessionHandle /*Handle*/, AActor* /*RootParent*/) {}
    /// Work counters (-lidar-work-counters=1): from now on the session counts its scans, rays and setup outcomes into an
    /// FRGLWorkCounters. Sessions never enabled count nothing (the default path is unchanged).
    virtual void EnableWorkCounters(FRGLSessionHandle /*Handle*/) {}
    /// Copies the session's counters into Out. False = no counters (not enabled, no session, or no backend support).
    virtual bool GetWorkCounters(FRGLSessionHandle /*Handle*/, FRGLWorkCounters& /*Out*/) const { return false; }
};

class CARLA_API FRGLBackendRegistry
{
public:
    static void Register(IRGLBackend* Backend);
    static void Unregister();
    static IRGLBackend* Get();
private:
    static IRGLBackend* Instance;
};
