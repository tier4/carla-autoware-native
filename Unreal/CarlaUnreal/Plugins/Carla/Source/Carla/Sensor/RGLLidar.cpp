// Copyright (c) 2026 RGL Integration for CARLA.
// Implementation of ARGLLidar: GPU-accelerated LiDAR sensor using RGL.
//
// All RGL-specific logic is delegated to the IRGLBackend interface.
// When no backend is registered (CarlaRGL module not loaded), the sensor
// produces no output.

#include "Carla/Sensor/RGLLidar.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/RGL/IRGLBackend.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include <util/ue-header-guard-begin.h>
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "Math/UnrealMathUtility.h"
#include "Components/LineBatchComponent.h"
#include <util/ue-header-guard-end.h>

#include <util/disable-ue4-macros.h>
#include <carla/Logging.h>
#include <carla/geom/Math.h>
#include <carla/sensor/data/LidarData.h>
#include <util/enable-ue4-macros.h>

#include <cmath>

/// Root of Sensor's attach chain (the actor carrying CARLA's World Partition streaming source when the sensor
/// rides on a spawned vehicle), or nullptr when the sensor is not attached.
static AActor* RglLidarAttachRootActor(const AActor* Sensor)
{
    AActor* Root = nullptr;
    int32 Depth = 0;
    for (AActor* Parent = Sensor ? Sensor->GetAttachParentActor() : nullptr; Parent && Depth < 32;
         Parent = Parent->GetAttachParentActor(), ++Depth)
    {
        Root = Parent;
    }
    return Root;
}

// ============================================================================
// Constructor / Destructor
// ============================================================================

ARGLLidar::ARGLLidar(const FObjectInitializer& ObjectInitializer)
    : Super(ObjectInitializer)
{
    PrimaryActorTick.bCanEverTick = true;
}

ARGLLidar::~ARGLLidar()
{
    DestroyRGLGraph();
}

// ============================================================================
// Sensor Definition (used by SensorFactory for auto-discovery)
// ============================================================================

FActorDefinition ARGLLidar::GetSensorDefinition()
{
    return UActorBlueprintFunctionLibrary::MakeLidarDefinition(TEXT("rgl"));
    // Registered as sensor.lidar.rgl in CARLA Python API
}

// ============================================================================
// Set: configure from actor description
// ============================================================================

void ARGLLidar::Set(const FActorDescription& ActorDescription)
{
    Super::Set(ActorDescription);
    UActorBlueprintFunctionLibrary::SetLidar(ActorDescription, Description);

    // Read optional visualization attributes
    auto ShowAttr = GetAttribute(TEXT("rgl_lidar_show_points"));
    if (ShowAttr.has_value())
    {
        bRglShowLidarPoints = ShowAttr->Value.ToBool();
    }

    auto PointRateAttr = GetAttribute(TEXT("rgl_lidar_draw_point_rate"));
    if (PointRateAttr.has_value())
    {
        RglLidarDrawPointRate = FMath::Clamp(FCString::Atof(*PointRateAttr->Value), 0.0f, 1.0f);
    }

    auto LifeTimeAttr = GetAttribute(TEXT("rgl_lidar_draw_life_time"));
    if (LifeTimeAttr.has_value())
    {
        RglLidarDrawLifeTime = FMath::Max(0.0f, FCString::Atof(*LifeTimeAttr->Value));
    }

    auto SelfCutoutAttr = GetAttribute(TEXT("rgl_self_cutout_radius"));
    if (SelfCutoutAttr.has_value())
    {
        RglSelfCutoutRadius = FMath::Max(0.0f, FCString::Atof(*SelfCutoutAttr->Value));
    }
    if (RglSelfCutoutRadius > 0.0f)
    {
        UE_LOG(LogCarla, Log, TEXT("ARGLLidar: self cutout radius=%.3f m"), RglSelfCutoutRadius);
    }

    UE_LOG(LogCarla, Log,
        TEXT("ARGLLidar configured: Channels=%d Range=%.0f cm PPS=%d Freq=%.1f Hz FOV=[%.1f,%.1f] HorizFOV=%.1f ShowLidar=%s PointRate=%.2f LifeTime=%.2f"),
        Description.Channels, Description.Range,
        Description.PointsPerSecond, Description.RotationFrequency,
        Description.LowerFovLimit, Description.UpperFovLimit,
        Description.HorizontalFov,
        bRglShowLidarPoints ? TEXT("ON") : TEXT("OFF"),
        RglLidarDrawPointRate, RglLidarDrawLifeTime);
}

// ============================================================================
// BeginPlay / EndPlay
// ============================================================================

void ARGLLidar::BeginPlay()
{
    Super::BeginPlay();

    LidarMeasurement = carla::sensor::data::LidarData(Description.Channels);

    CreateRGLGraph();
    if (!bGraphCreated)
    {
        UE_LOG(LogCarla, Warning,
            TEXT("ARGLLidar: RGL graph not created. Sensor will produce no output."));
    }
}

void ARGLLidar::EndPlay(EEndPlayReason::Type EndPlayReason)
{
    DestroyRGLGraph();
    Super::EndPlay(EndPlayReason);
}

// ============================================================================
// PostPhysTick: main entry point called each physics tick
// ============================================================================

void ARGLLidar::PostPhysTick(UWorld* World, ELevelTick TickType, float DeltaSeconds)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(ARGLLidar::PostPhysTick);

    // Synchronize RGL scene time with CARLA episode time (same as /clock topic).
    if (IRGLBackend* RGLBackend = FRGLBackendRegistry::Get())
    {
        if (UCarlaEpisode* Episode = UCarlaStatics::GetCurrentEpisode(World))
        {
            RGLBackend->SetSimulationTime(Episode->GetElapsedGameTime());
        }
    }

    // Use the sensor tick interval instead of the physics step delta.
    // PostPhysTick receives the physics step (e.g., 0.01s at 100Hz), but
    // the LiDAR should simulate the full sensor_tick period (e.g., 0.1s at 10Hz)
    // to produce a complete rotational scan per publish event.
    const float SensorTickInterval = GetActorTickInterval();
    const float EffectiveDelta = (SensorTickInterval > 0.0f) ? SensorTickInterval : DeltaSeconds;
    SimulateLidar(EffectiveDelta);

    // Draw debug points in UE5 viewport (game thread, safe)
    if (bRglShowLidarPoints)
    {
        RglDrawLidarPoints(World);
    }

    // Send data to clients via the CARLA data pipeline (skip if no listeners)
    if (AreStreamClientsListening())
    {
        auto DataStream = GetDataStream(*this);
        DataStream.SerializeAndSend(*this, LidarMeasurement, DataStream.PopBufferFromPool());
    }

    // ROS 2 output of the RGL point cloud comes only from RGL's own rclcpp
    // node (rgl_lidar_topic_name). It is deliberately not routed through
    // CARLA's native ROS 2 publisher: that path re-packs the points into
    // carla::sensor::data::LidarData (approximate channel, no per-point time)
    // and costs a full extra serialization per scan. Upstream enables every
    // sensor stream for ROS 2 by default, so leaving this path in made each RGL
    // scan publish twice.
}

// ============================================================================
// RGL backend delegation
// ============================================================================

void ARGLLidar::CreateRGLGraph()
{
    if (bGraphCreated) return;

    IRGLBackend* Backend = FRGLBackendRegistry::Get();
    if (!Backend)
    {
        UE_LOG(LogCarla, Warning,
            TEXT("ARGLLidar: No RGL backend registered (CarlaRGL module not loaded or ENABLE_RGL=OFF)."));
        // Work counters: still counted without a backend (every tick a no_session skip, then the final line).
        BeginRglWorkCounters(nullptr);
        return;
    }

    FRGLSessionConfig Config;
    Config.LidarDesc = Description;

    auto TopicAttr = GetAttribute(TEXT("rgl_lidar_topic_name"));
    if (TopicAttr.has_value()) Config.Ros2Topic = TopicAttr->Value;

    auto FrameAttr = GetAttribute(TEXT("rgl_lidar_topic_frame_id"));
    Config.Ros2FrameId = FrameAttr.has_value() ? FrameAttr->Value : TEXT("lidar");

    auto RelAttr = GetAttribute(TEXT("rgl_lidar_topic_reliability"));
    Config.Ros2Reliability = RelAttr.has_value() ? RelAttr->Value : TEXT("best_effort");

    auto DurAttr = GetAttribute(TEXT("rgl_lidar_topic_durability"));
    Config.Ros2Durability = DurAttr.has_value() ? DurAttr->Value : TEXT("volatile");

    auto HistAttr = GetAttribute(TEXT("rgl_lidar_topic_history"));
    Config.Ros2History = HistAttr.has_value() ? HistAttr->Value : TEXT("keep_last");

    auto DepthAttr = GetAttribute(TEXT("rgl_lidar_topic_history_depth"));
    Config.Ros2HistoryDepth = DepthAttr.has_value() ? FCString::Atoi(*DepthAttr->Value) : 5;

    auto FmtAttr = GetAttribute(TEXT("rgl_lidar_pointcloud_format"));
    Config.Ros2Format = FmtAttr.has_value() ? FmtAttr->Value : TEXT("PointXYZIRCAEDT");

    RGLSessionHandle = Backend->CreateSession(Config, GetWorld());
    if (!RGLSessionHandle)
    {
        UE_LOG(LogCarla, Error, TEXT("ARGLLidar: Backend failed to create session."));
        // Work counters: still counted without a session (every tick a no_session skip, then the final line).
        BeginRglWorkCounters(nullptr);
        return;
    }

    bGraphCreated = true;
    bRglRos2Active = !Config.Ros2Topic.IsEmpty();
    UE_LOG(LogCarla, Log, TEXT("ARGLLidar: Session created via CarlaRGL backend"));

    BeginRglWorkCounters(Backend);
}

void ARGLLidar::BeginRglWorkCounters(IRGLBackend* Backend)
{
    // Work counters (-lidar-work-counters=1): decided here, on the game thread, before the first tick. The registered
    // line is the zero baseline of this inst (the actor registry does not know the sensor yet). Without a session
    // (no backend or CreateSession failed) the sensor key is the actor and every tick counts as a no_session skip.
    if (!FLidarWorkCounters::IsEnabled() || bRglWorkCounters)
    {
        return;
    }
    bRglWorkCounters = true;
    uint64 SensorKey = static_cast<uint64>(reinterpret_cast<UPTRINT>(this));
    if (Backend != nullptr && RGLSessionHandle != nullptr)
    {
        Backend->EnableWorkCounters(RGLSessionHandle);
        SensorKey = static_cast<uint64>(reinterpret_cast<UPTRINT>(RGLSessionHandle));
    }
    double SimT = 0.0;
    const bool bSimT = LidarWorkCounters::EpisodeSimTime(this, SimT);
    RglWorkCounters.Begin(ELidarWorkBackend::Rgl, SensorKey, FLidarWorkCounters::EveryFrames(),
        LidarWorkCounters::CarlaFrame(), bSimT, SimT);
}

void ARGLLidar::DestroyRGLGraph()
{
    // Work counters: the final line from the counts already folded, once, before the session goes (also when there
    // never was a session: the final line then carries the no_session skips).
    if (bRglWorkCounters)
    {
        RglWorkCounters.EmitFinal();
        bRglWorkCounters = false;
    }

    if (!RGLSessionHandle)
    {
        bGraphCreated = false;
        return;
    }

    IRGLBackend* Backend = FRGLBackendRegistry::Get();
    if (Backend)
    {
        Backend->DestroySession(RGLSessionHandle);
    }
    RGLSessionHandle = nullptr;
    bGraphCreated = false;
}

void ARGLLidar::FoldRglWorkCounters(IRGLBackend* Backend, bool bNoSession)
{
    double SimT = 0.0;
    const bool bSimT = LidarWorkCounters::EpisodeSimTime(this, SimT);
    RglWorkCounters.Stamp(LidarWorkCounters::CarlaFrame(), bSimT, SimT);
    if (RglWorkCounters.NeedsActorId())
    {
        uint32 Id = 0;
        const ELidarWorkActorId State = LidarWorkCounters::FindActorId(this, Id);
        RglWorkCounters.SetActorId(State, Id);
    }
    FRGLWorkCounters Session;
    if (bNoSession || Backend == nullptr || !Backend->GetWorkCounters(RGLSessionHandle, Session))
    {
        RglWorkCounters.FoldRglNoSession();
    }
    else
    {
        RglWorkCounters.FoldRgl(Session);
    }
    RglWorkCounters.MaybeEmit();
}

void ARGLLidar::SimulateLidar(float DeltaSeconds)
{
    if (!bGraphCreated || !RGLSessionHandle)
    {
        if (bRglWorkCounters)
        {
            FoldRglWorkCounters(nullptr, /*bNoSession=*/true);
        }
        return;
    }

    IRGLBackend* Backend = FRGLBackendRegistry::Get();
    if (!Backend)
    {
        if (bRglWorkCounters)
        {
            FoldRglWorkCounters(nullptr, /*bNoSession=*/true);
        }
        return;
    }

    // The point cloud of this sensor reaches ROS only through RGL itself (its own
    // ROS2 node or UDP packets), never through the ROS2 path of the data stream. The
    // ROS visibility of the stream (on by default, ROS2TopicVisibility) therefore
    // must not count as a listener: it would read every point back from the GPU and
    // repack it each scan for nobody.
    const bool bNeedResults = AreStreamClientsListening() || bRglShowLidarPoints;

    if (RglSelfCutoutRadius > 0.0f)
    {
        UpdateRglSelfCutoutVehicle(*Backend);
    }

    // Scene audit (rgl.Scene.Audit): which actor this sensor rides on. Cheap; the attach chain can change any tick.
    Backend->SetAuditParent(RGLSessionHandle, RglLidarAttachRootActor(this));

    FRGLTickResult Result = Backend->Tick(
        RGLSessionHandle,
        GetActorTransform(),
        DeltaSeconds,
        CurrentHorizontalAngle,
        bNeedResults,
        bRglShowLidarPoints);

    // Work counters: this tick's outcome, before any early return (game thread).
    if (bRglWorkCounters)
    {
        FoldRglWorkCounters(Backend, /*bNoSession=*/false);
    }

    if (!bNeedResults || Result.TotalHits <= 0) return;

    // Populate LidarMeasurement from backend result
    std::vector<uint32_t> PointsPerChannel(Description.Channels, 0);
    const uint32_t Base = static_cast<uint32_t>(Result.TotalHits) / Description.Channels;
    const uint32_t Rem = static_cast<uint32_t>(Result.TotalHits) % Description.Channels;
    for (uint32_t ch = 0; ch < Description.Channels; ++ch)
        PointsPerChannel[ch] = Base + (ch < Rem ? 1 : 0);

    LidarMeasurement.ResetMemory(PointsPerChannel);
    LidarMeasurement.SetHorizontalAngle(
        carla::geom::Math::ToRadians(CurrentHorizontalAngle));

    for (int32 i = 0; i < Result.TotalHits; ++i)
    {
        float Intensity = Result.Intensities[i];
        if (Description.AtmospAttenRate > 0.0f)
            Intensity *= std::exp(-Description.AtmospAttenRate * Result.Distances[i]);

        carla::sensor::data::LidarDetection Det(
            Result.HitPoints[i].X, Result.HitPoints[i].Y,
            Result.HitPoints[i].Z, Intensity);
        LidarMeasurement.WritePointSync(Det);
    }
    LidarMeasurement.WriteChannelCount(PointsPerChannel);

    // Copy debug draw buffers
    if (bRglShowLidarPoints)
    {
        RglLidarDrawWorldPoints = MoveTemp(Result.WorldPoints);
        RglLidarDrawIntensities = MoveTemp(Result.WorldIntensities);
    }
}

void ARGLLidar::UpdateRglSelfCutoutVehicle(IRGLBackend& Backend)
{
    // The vehicle is the first ACarlaWheeledVehicle up the attach chain; without one, the first
    // APawn. Clients often attach sensors through intermediate (empty) actors, so walk every level.
    AActor* Vehicle = nullptr;
    AActor* FirstPawn = nullptr;
    int32 Depth = 0;
    for (AActor* Parent = GetAttachParentActor(); Parent && Depth < 32; Parent = Parent->GetAttachParentActor(), ++Depth)
    {
        if (Parent->IsA<ACarlaWheeledVehicle>())
        {
            Vehicle = Parent;
            break;
        }
        if (!FirstPawn && Parent->IsA<APawn>())
        {
            FirstPawn = Parent;
        }
    }
    if (!Vehicle)
    {
        Vehicle = FirstPawn;
    }

    if (bRglSelfCutoutReported && RglSelfCutoutVehicle.Get() == Vehicle)
    {
        return;
    }
    RglSelfCutoutVehicle = Vehicle;
    bRglSelfCutoutReported = true;
    Backend.SetSelfCutout(RGLSessionHandle, Vehicle, RglSelfCutoutRadius * 100.0f);
    UE_LOG(LogCarla, Log, TEXT("ARGLLidar: self cutout vehicle=%s radius=%.3f m"),
        Vehicle ? *Vehicle->GetName() : TEXT("none"), RglSelfCutoutRadius);
}

// ============================================================================
// Debug visualization (always compiled, uses LidarMeasurement data)
// ============================================================================

void ARGLLidar::RglDrawLidarPoints(UWorld* World)
{
    static constexpr float POINT_SIZE = 5.0f;
    static constexpr uint8 DEPTH_PRIORITY = SDPG_World;

    // UE 5.8 replaced UWorld::PersistentLineBatcher with GetLineBatcher().
    ULineBatchComponent* LineBatcher =
        World ? World->GetLineBatcher(UWorld::ELineBatcherType::WorldPersistent) : nullptr;
    if (LineBatcher == nullptr)
    {
        return;
    }

    const int32 PointCount = RglLidarDrawWorldPoints.Num();
    if (PointCount <= 0)
    {
        return;
    }

    const int32 MaxPoints = FMath::Max(1, FMath::RoundToInt(PointCount * RglLidarDrawPointRate));
    const int32 Step = FMath::Max(1, PointCount / MaxPoints);

    for (int32 i = 0; i < PointCount; i += Step)
    {
        const float Intensity = RglLidarDrawIntensities[i];
        const float R = FMath::Clamp(Intensity, 0.0f, 1.0f);
        const float G = FMath::Clamp(1.0f - Intensity, 0.0f, 1.0f);
        const FLinearColor Color(R, G, 0.0f);

        LineBatcher->DrawPoint(RglLidarDrawWorldPoints[i], Color, POINT_SIZE, DEPTH_PRIORITY, RglLidarDrawLifeTime);
    }
}
