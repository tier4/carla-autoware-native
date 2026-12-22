#pragma once
#include "CoreMinimal.h"
#include "Carla/Sensor/LidarDescription.h"

class AActor;

namespace carla {
namespace ros2 {
  class StampClockRuntime;
}  // namespace ros2
}  // namespace carla

using FRGLSessionHandle = void*;

struct FRGLSessionConfig
{
    FLidarDescription LidarDesc;
    // Sensor actor name for log messages.
    FString SensorName;
    FString Ros2Topic;
    FString Ros2FrameId;
    FString Ros2Reliability;
    FString Ros2Durability;
    FString Ros2History;
    int32 Ros2HistoryDepth = 5;
    FString Ros2Format;
    // tier4: visibility-only session ("rgl_visibility_only"). The session traces a subset of the
    // lidar's own ray pattern (same pose, ranges, ring layout, ego ignore) and only counts the
    // returns per object: no point cloud, no UDP or ROS 2 output, no noise, no formatting.
    bool bVisibilityOnly = false;
    // Fraction of the full pattern's rays a visibility-only session traces ("rgl_visibility_ray_ratio").
    float VisibilityRayRatio = 0.1f;
    // How the subset is chosen ("rgl_visibility_sampling"): "lattice" (default; a sheared lattice
    // over azimuth step x channel), "azimuth" (every k-th azimuth step) or "channel" (every k-th channel).
    FString VisibilitySampling = TEXT("lattice");
};

/// tier4: where the per-object returns of a capture come from.
enum class ERGLObjectHitSource : uint8
{
    None = 0,
    /// The lidar's own full-resolution rays: the returns it actually outputs (exact counts).
    FullResolution = 1,
    /// A visibility-only session: returns on a subset of the rays (observed counts, not exact).
    Lightweight = 2,
};

/// tier4: returns per CARLA actor of one capture (one Tick that traced rays) of a session.
/// Counts are taken after the session's own hit filtering (range limits, IS_HIT compaction and,
/// for full-resolution sessions, the configured noise), i.e. they are the points the simulated
/// lidar emits; they are not filtered by the Autoware driver (crop box, min/max range).
struct FRGLObjectHits
{
    bool bValid = false;
    ERGLObjectHitSource Source = ERGLObjectHitSource::None;
    /// GFrameCounter of the frame the capture was traced in.
    uint64 Frame = 0;
    /// Simulation time of that frame (the object poses the rays hit), seconds since episode start.
    double SceneTimeSeconds = 0.0;
    /// Rays traced by the session for this capture, and rays of the lidar's full pattern.
    int32 RaysCast = 0;
    int32 RaysFullPattern = 0;
    /// Returns in the capture that hit something (all entities).
    uint32 TotalHits = 0;
    /// Returns on entities that carry no CARLA actor id (map geometry, unregistered actors).
    uint32 UnattributedHits = 0;
    /// CARLA actor id -> returns on that actor's entities.
    TMap<uint32, uint32> HitsByActorId;
};

/// tier4: how a CARLA actor is represented in the RGL scene of a world.
struct FRGLActorCoverage
{
    /// Entities registered with this actor's id (all component kinds).
    int32 Entities = 0;
    /// The actor has skeletal mesh components that belong in the scene (scope rgl.SkeletalMesh.Scope).
    bool bSkeletalExpected = false;
    /// Every expected skeletal component of the actor is registered and posed.
    bool bSkeletalComplete = false;
};

/// tier4: scene-wide diagnostics of the RGL scene of a world.
struct FRGLSceneDiagnostics
{
    bool bValid = false;
    int32 SkeletalBudget = 0;        // rgl.SkeletalMesh.MaxEntities
    int32 SkeletalCandidates = 0;    // skeletal components that would be registered without the budget
    int32 SkeletalRegistered = 0;
    double LastFullSyncSceneTime = -1.0;  // simulation time of the last full component scan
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

class IRGLBackend
{
public:
    virtual ~IRGLBackend() = default;
    virtual FRGLSessionHandle CreateSession(const FRGLSessionConfig& Config, UWorld* World) = 0;
    virtual void DestroySession(FRGLSessionHandle Handle) = 0;
    /// Set simulation time (elapsed since episode start) for ROS2 timestamp synchronization.
    virtual void SetSimulationTime(double InSimulationTime) = 0;
    /// The run's StampClock in wall stamp mode (-ros2-stamp-clock=wall) and the episode number it knows the current
    /// episode by; nullptr (and 0) in the default sim mode. The sensor passes it before CreateSession and with
    /// SetSimulationTime every tick; the backend stamps the UDP packets through it (one offset per capture).
    virtual void SetStampClock(carla::ros2::StampClockRuntime* /*Clock*/, uint32 /*Episode*/) {}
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

    // ---- tier4: object-level returns (ground truth / simulated detection) ----

    /// Count the returns per CARLA actor in every capture of this session from now on (full-resolution
    /// sessions; visibility-only sessions always count). Adds an ENTITY_ID yield to the existing graph:
    /// the point cloud outputs and the traced rays are unchanged. Off by default.
    /// Subscriber identifies the caller (any non-null address of its own): the session counts while at least one
    /// subscriber has it enabled, so callers that share a lidar do not switch each other off.
    /// bEnable true: returns whether the session counts now (false: not subscribed, retry later).
    /// bEnable false: returns false if this was the last subscriber but the counting branch could not be removed
    /// from the graph; the session no longer reads it, but the branch still runs (logged).
    virtual bool SetObjectHitCounting(FRGLSessionHandle /*Handle*/, const void* /*Subscriber*/, bool /*bEnable*/) { return false; }
    /// The returns per actor of the session's latest counted capture; false if there is none yet.
    virtual bool GetObjectHits(FRGLSessionHandle /*Handle*/, FRGLObjectHits& /*Out*/) { return false; }
    /// CARLA actor id -> coverage, for every actor that has entities or expected skeletal components in the
    /// RGL scene of World. Actors absent from the map are not in the scene at all.
    virtual void GetActorCoverage(UWorld* /*World*/, TMap<uint32, FRGLActorCoverage>& /*Out*/) const {}
    /// Scene-wide diagnostics of the RGL scene of World (false if there is no scene).
    virtual bool GetSceneDiagnostics(UWorld* /*World*/, FRGLSceneDiagnostics& /*Out*/) const { return false; }
    /// Ask the scene of World to scan the world for new components at its next update instead of waiting
    /// for the periodic sync (rgl.Scene.SyncIntervalSeconds). Cheap to call; at most one scan per update.
    virtual void RequestSceneSync(UWorld* /*World*/) {}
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
