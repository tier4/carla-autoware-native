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
