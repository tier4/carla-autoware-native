// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/InertialMeasurementUnitHighPrecision.h"
#include "Carla.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"

// UE5 engine/physics headers: repo convention uses the (no-op) UE header guard.
#include <util/ue-header-guard-begin.h>
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h" // complete Chaos::FPBDRigidsSolver for *SimCallbackObject_External
#include "HAL/PlatformProcess.h" // raw sink: GetDllHandle / GetDllExport
#include <util/ue-header-guard-end.h>

// LibCarla headers: disable-ue4-macros block.
#include <util/disable-ue4-macros.h>
#include "carla/geom/Math.h"
#include "carla/geom/QuaternionAngularVelocity.h"
#include "carla/ros2/ROS2.h"
#if PLATFORM_LINUX
// ImuMath.h uses M_PI, which only LibCarla's own targets define on MSVC; the
// raw sink is Linux only, so include it there.
#include "carla/ros2/publishers/ImuMath.h"
#endif
#if PLATFORM_LINUX && defined(WITH_ROS2)
#include "Carla/Sensor/RawSinkTimeMap.h"
#endif
#include <util/enable-ue4-macros.h>

#if PLATFORM_LINUX
#include "Carla/Sensor/RawSinkExit.h"
#endif

#include <string>

AInertialMeasurementUnitHighPrecision::AInertialMeasurementUnitHighPrecision(
    const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
}

FActorDefinition AInertialMeasurementUnitHighPrecision::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeIMUHighPrecisionDefinition();
}

void AInertialMeasurementUnitHighPrecision::Set(const FActorDescription &ActorDescription)
{
  // Base class reads noise/bias attributes.
  Super::Set(ActorDescription);

  // Read high-precision-specific attributes.
  const FString ModeStr = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("substep_mode"), ActorDescription.Variations, TEXT("auto"));
  if (ModeStr.Equals(TEXT("substep"), ESearchCase::IgnoreCase))
  {
    ConfiguredMode = EIMUOutputMode::Substep;
  }
  else if (ModeStr.Equals(TEXT("upsample"), ESearchCase::IgnoreCase))
  {
    ConfiguredMode = EIMUOutputMode::Upsample;
  }
  else
  {
    ConfiguredMode = EIMUOutputMode::Auto; // "auto" or unrecognised
  }

  OutputRateHz = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
      TEXT("output_rate_hz"), ActorDescription.Variations, 200.0f);

  RawSinkLibrary = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("raw_sink_library"), ActorDescription.Variations, TEXT(""));
  RawSinkConfig = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("raw_sink_config"), ActorDescription.Variations, TEXT(""));
}

// =========================================================================
// Raw sink: an external shared library receives every sample through the C
// interface in carla_imu_raw_sink.h. It is independent of the ROS 2 publish
// (enable_for_ros): each output can be switched on or off on its own.
// =========================================================================

namespace
{
  // Called from a sink-owned thread; UE_LOG is thread safe.
  void RawSinkLog(void *User, int Level, const char *Message)
  {
    const FString &Name = *static_cast<const FString *>(User);
    const FString Text = UTF8_TO_TCHAR(Message);
    if (Level == CARLA_IMU_RAW_SINK_LOG_ERROR)
    {
      UE_LOG(LogCarla, Error, TEXT("%s: %s"), *Name, *Text);
    }
    else if (Level == CARLA_IMU_RAW_SINK_LOG_WARNING)
    {
      UE_LOG(LogCarla, Warning, TEXT("%s: %s"), *Name, *Text);
    }
    else
    {
      UE_LOG(LogCarla, Log, TEXT("%s: %s"), *Name, *Text);
    }
  }
} // namespace

void AInertialMeasurementUnitHighPrecision::StartRawSinkOnce()
{
  if (RawSinkLibrary.IsEmpty() || bRawSinkTried)
  {
    return;
  }
  bRawSinkTried = true;

#if PLATFORM_LINUX
  RawSinkDll = FPlatformProcess::GetDllHandle(*RawSinkLibrary);
  if (RawSinkDll == nullptr)
  {
    UE_LOG(LogCarla, Error,
        TEXT("%s: could not load raw_sink_library '%s'; no raw output for this sensor."),
        *GetName(), *RawSinkLibrary);
    return;
  }
  const auto AbiVersion = reinterpret_cast<carla_imu_raw_sink_abi_version_fn>(
      FPlatformProcess::GetDllExport(RawSinkDll, TEXT("carla_imu_raw_sink_abi_version")));
  const auto Create = reinterpret_cast<carla_imu_raw_sink_create_fn>(
      FPlatformProcess::GetDllExport(RawSinkDll, TEXT("carla_imu_raw_sink_create")));
  RawSinkPush = reinterpret_cast<carla_imu_raw_sink_push_fn>(
      FPlatformProcess::GetDllExport(RawSinkDll, TEXT("carla_imu_raw_sink_push")));
  RawSinkDestroy = reinterpret_cast<carla_imu_raw_sink_destroy_fn>(
      FPlatformProcess::GetDllExport(RawSinkDll, TEXT("carla_imu_raw_sink_destroy")));
  if (AbiVersion == nullptr || Create == nullptr || RawSinkPush == nullptr ||
      RawSinkDestroy == nullptr || AbiVersion() != CARLA_IMU_RAW_SINK_ABI_VERSION)
  {
    UE_LOG(LogCarla, Error,
        TEXT("%s: '%s' is not an IMU raw sink of ABI version %d; "
             "no raw output for this sensor."),
        *GetName(), *RawSinkLibrary, CARLA_IMU_RAW_SINK_ABI_VERSION);
    StopRawSink();
    return;
  }

#if defined(WITH_ROS2)
  // Wall stamp mode: the sink must take the run's stamp map (optional export,
  // looked up in wall mode only). A library without it is refused here,
  // before its sink is created: the run fails (fatal error).
  const UCarlaEpisode *StampEpisode = UCarlaStatics::GetCurrentEpisode(GetWorld());
  if (carla::ros2::StampClockRuntime *Clock =
          (StampEpisode != nullptr) ? StampEpisode->GetStampClock() : nullptr)
  {
    RawSinkTimeMapFeed = new RawSinkTimeMap::FFeed();
    std::string Error;
    if (!RawSinkTimeMapFeed->Start(Clock, std::string(TCHAR_TO_UTF8(*GetName())),
            "carla_imu_raw_sink_set_time_map_v1",
            [this](const char *Export)
            {
              return FPlatformProcess::GetDllExport(RawSinkDll, UTF8_TO_TCHAR(Export));
            },
            &Error))
    {
      UE_LOG(LogCarla, Error,
          TEXT("%s: raw sink '%s' refused in wall stamp mode: %s"),
          *GetName(), *RawSinkLibrary, UTF8_TO_TCHAR(Error.c_str()));
      StopRawSink();
      return;
    }
  }
#endif

  // Reserved before the sink is created: a fatal error that comes meanwhile
  // waits for it (and destroys it) before it shuts any library down.
  RawSinkEntry = RawSinkExit::Registry().Reserve();
  if (!RawSinkEntry)
  {
    // A fatal error is stopping the server: no new sink.
    StopRawSink();
    return;
  }
  RawSinkLogName = new FString(GetName());
  char ErrorText[512] = {0};
  RawSink = Create(TCHAR_TO_UTF8(*RawSinkConfig), &RawSinkLog, RawSinkLogName,
      ErrorText, sizeof(ErrorText));
  if (RawSink == nullptr)
  {
    UE_LOG(LogCarla, Error,
        TEXT("%s: raw sink '%s' did not start: %s; no raw output for this sensor."),
        *GetName(), *RawSinkLibrary, UTF8_TO_TCHAR(ErrorText));
    StopRawSink();
    return;
  }
  {
    // From now on the registry alone destroys the sink (the sensor's stop or
    // a fatal error, exactly once) and owns the log callback's user data,
    // freed after the destroy. Every sample goes through the entry.
    FString *const LogName = RawSinkLogName;
    RawSinkLogName = nullptr;
    const carla_imu_raw_sink_destroy_fn Destroy = RawSinkDestroy;
    if (!RawSinkExit::Registry().Activate(RawSinkEntry, RawSink,
            [Destroy](void *Handle) { Destroy(Handle); }, [LogName]() { delete LogName; }))
    {
      // A fatal error stopped the outputs meanwhile: the sink is destroyed.
      StopRawSink();
      return;
    }
  }
#if defined(WITH_ROS2)
  if (RawSinkTimeMapFeed != nullptr)
  {
    // Wall stamp mode: from now on the sink is handed the stamp map on every
    // world tick, starting with the kept intervals.
    const UCarlaEpisode *StampEpisode = UCarlaStatics::GetCurrentEpisode(GetWorld());
    std::string Error;
    if (!RawSinkTimeMapFeed->Attach(
            (StampEpisode != nullptr) ? StampEpisode->GetStampClock() : nullptr, RawSinkEntry,
            std::string(TCHAR_TO_UTF8(*GetName())), &Error))
    {
      UE_LOG(LogCarla, Error, TEXT("%s: %s; raw sink stopped."),
          *GetName(), UTF8_TO_TCHAR(Error.c_str()));
      StopRawSink();
      return;
    }
  }
#endif
  UE_LOG(LogCarla, Log, TEXT("%s: raw sink '%s' started"), *GetName(), *RawSinkLibrary);
#else
  UE_LOG(LogCarla, Error,
      TEXT("%s: raw_sink_library is only supported on Linux; no raw output for this sensor."),
      *GetName());
#endif
}

bool AInertialMeasurementUnitHighPrecision::IsStreamEnabledForRos()
{
  // This sensor publishes to ROS 2 itself (per substep), not through the
  // stream, so it has to look at the stream's ROS flag the way the client's
  // enable_for_ros / disable_for_ros set it (single-GPU streaming server).
  auto *GameInstance = UCarlaStatics::GetGameInstance(GetWorld());
  if (GameInstance == nullptr)
  {
    return true;
  }
  const auto StreamId = carla::streaming::detail::token_type(GetToken()).get_stream_id();
  return GameInstance->GetServer().GetStreamingServer().IsEnabledForROS(StreamId);
}

void AInertialMeasurementUnitHighPrecision::StopRawSink()
{
#if PLATFORM_LINUX && defined(WITH_ROS2)
  // Before the sink goes: the stamp map is never handed to it again.
  delete RawSinkTimeMapFeed;
#endif
  RawSinkTimeMapFeed = nullptr;
#if PLATFORM_LINUX
  if (RawSinkEntry)
  {
    // Destroys the sink (joins its threads; its log callback is not called
    // after this), or waits until the destroy a fatal error started is done.
    // An entry whose sink was never created is abandoned.
    RawSinkExit::Registry().RemoveSink(RawSinkEntry);
    RawSinkEntry.reset();
  }
#endif
  RawSink = nullptr;
  RawSinkPush = nullptr;
  RawSinkDestroy = nullptr;
  delete RawSinkLogName;
  RawSinkLogName = nullptr;
  if (RawSinkDll != nullptr)
  {
    FPlatformProcess::FreeDllHandle(RawSinkDll);
    RawSinkDll = nullptr;
  }
}

// =========================================================================
// Phase 1 frame-rate gyro (fallback path, used when substep is unavailable).
// =========================================================================

// Angular velocity from the finite difference of the sensor's own world
// rotation, following AWSIM's ImuSensor.cs (physics-independent). The result
// is expressed in the sensor's local frame (CARLA: X-fwd, Y-right, Z-up) so
// that the reused CarlaIMUPublisher produces ROS output identical in
// convention to the standard IMU.
carla::geom::Vector3D AInertialMeasurementUnitHighPrecision::ComputeGyroscope()
{
  const double CurrentTime = GetEpisode().HasExternalTime()
      ? GetEpisode().GetElapsedGameTime() : static_cast<float>(GetWorld()->GetTimeSeconds());
  const FQuat CurrentRotation =
      GetRootComponent()->GetComponentTransform().GetRotation();

  // First valid frame: seed state and report zero.
  if (!FMath::IsFinite(PrevGyroTime))
  {
    PrevGyroTime = CurrentTime;
    PrevRotation = CurrentRotation;
    return carla::geom::Vector3D{};
  }

  const float DeltaTime = static_cast<float>(CurrentTime - PrevGyroTime);
  PrevGyroTime = CurrentTime;

  if (DeltaTime <= 0.0f)
  {
    PrevRotation = CurrentRotation;
    return carla::geom::Vector3D{};
  }

  const auto Omega = carla::geom::AngularVelocityFromQuaternions(
      {PrevRotation.W, PrevRotation.X, PrevRotation.Y, PrevRotation.Z},
      {CurrentRotation.W, CurrentRotation.X, CurrentRotation.Y, CurrentRotation.Z},
      DeltaTime);
  const FVector WorldAngularVelocity(Omega[0], Omega[1], Omega[2]);
  FVector LocalAngularVelocity =
      CurrentRotation.UnrotateVector(WorldAngularVelocity);

  PrevRotation = CurrentRotation;

  // Guard against NaN from invalid rotation data.
  if (LocalAngularVelocity.ContainsNaN())
  {
    LocalAngularVelocity = FVector::ZeroVector;
  }

  // Reuse the base noise/bias model so behavior matches the standard IMU.
  return ComputeGyroscopeNoise(LocalAngularVelocity);
}

// =========================================================================
// Substep callback registration / teardown.
// =========================================================================

void AInertialMeasurementUnitHighPrecision::FeedSubstepProxy()
{
  if (FIMUSubstepInput* Input = SubstepCallback->GetProducerInputData_External())
  {
    Input->Proxy = VehicleProxy;
  }
}

void AInertialMeasurementUnitHighPrecision::PrepareObservation(double FrameSeconds)
{
  Super::PrepareObservation(FrameSeconds);
  // Chaos consumes an input per game frame, even when sensor_tick suppresses
  // this frame's publication. Keep sampling between two sensor observations.
  if (SubstepCallback && PhysicsOwner.IsValid())
  {
    FeedSubstepProxy();
  }
}

void AInertialMeasurementUnitHighPrecision::RegisterSubstepCallback()
{
  // In upsample mode we intentionally skip registering the substep callback.
  if (ConfiguredMode == EIMUOutputMode::Upsample)
  {
    return;
  }

  UWorld* World = GetWorld();
  if (World == nullptr) return;
  FPhysScene_Chaos* Scene = static_cast<FPhysScene_Chaos*>(World->GetPhysicsScene());
  if (Scene == nullptr) return;
  Chaos::FPhysicsSolver* Solver = Scene->GetSolver();
  if (Solver == nullptr) return;

  // Owner vehicle root primitive -> physics proxy.
  AActor* Owner = GetOwner();
  // An attached kit may contain non-physical base_link and sensor-kit actors.
  if (GetEpisode().HasExternalTime() && GetAttachParentActor())
  {
    Owner = GetAttachParentActor();
    while (Owner->GetAttachParentActor()) Owner = Owner->GetAttachParentActor();
  }
  PhysicsOwner = Owner;
  UPrimitiveComponent* Root = (Owner != nullptr)
      ? Cast<UPrimitiveComponent>(Owner->GetRootComponent()) : nullptr;
  FBodyInstance* BI = (Root != nullptr) ? Root->GetBodyInstance() : nullptr;
  VehicleProxy = (BI != nullptr)
      ? static_cast<Chaos::FSingleParticlePhysicsProxy*>(BI->GetPhysicsActorHandle())
      : nullptr;
  if (VehicleProxy == nullptr)
  {
    UE_LOG(LogCarla, Warning,
        TEXT("imu_highprecision: no vehicle physics proxy; substep unavailable, "
             "falling back to upsample ZOH path"));
    return;
  }
  SubstepCallback = Solver->CreateAndRegisterSimCallbackObject_External<FIMUSubstepCallback>();
}

void AInertialMeasurementUnitHighPrecision::UnregisterSubstepCallback()
{
  DeferredSamples.Reset();
  LastSampleNs = -1;
  PhysicsOwner.Reset();
  if (SubstepCallback == nullptr) return;
  UWorld* World = GetWorld();
  FPhysScene_Chaos* Scene = (World != nullptr)
      ? static_cast<FPhysScene_Chaos*>(World->GetPhysicsScene()) : nullptr;
  if (Scene != nullptr && Scene->GetSolver() != nullptr)
  {
    Scene->GetSolver()->UnregisterAndFreeSimCallbackObject_External(SubstepCallback);
  }
  SubstepCallback = nullptr;
}

void AInertialMeasurementUnitHighPrecision::EndPlay(EEndPlayReason::Type EndPlayReason)
{
  UnregisterSubstepCallback();
  StopRos2Pacing();
  StopRawSink();
  Super::EndPlay(EndPlayReason);
}

void AInertialMeasurementUnitHighPrecision::BeginDestroy()
{
  // Actors destroyed without EndPlay must not leave a sink thread running.
  StopRos2Pacing();
  StopRawSink();
  Super::BeginDestroy();
}

// =========================================================================
// Per-substep publish helper (ROS2 + streaming) with per-substep timestamp.
// =========================================================================

void AInertialMeasurementUnitHighPrecision::PublishSubstepSample(
    double TimeOffsetSeconds,
    const carla::geom::Vector3D &Accelerometer,
    const carla::geom::Vector3D &Gyroscope,
    float Compass,
    bool bSendToClient)
{
  auto DataStream = GetDataStream(*this);
  if (bSendToClient && GetEpisode().HasExternalTime())
    DataStream.SetTimestamp(GetEpisode().GetElapsedGameTime() - TimeOffsetSeconds);

#if PLATFORM_LINUX
  if (RawSinkEntry)
  {
    // Same CARLA -> REP-103 conversion as the ROS 2 IMU publisher, so the sink
    // receives exactly what the topic would have carried.
    const auto Accel = carla::ros2::AccelToRos(Accelerometer.x, Accelerometer.y, Accelerometer.z);
    const auto Gyro = carla::ros2::GyroToRos(Gyroscope.x, Gyroscope.y, Gyroscope.z);
    carla_imu_raw_sample RawSample;
    RawSample.sim_time_s = GetEpisode().GetElapsedGameTime() - TimeOffsetSeconds;
    for (int Axis = 0; Axis < 3; ++Axis)
    {
      RawSample.gyro_radps[Axis] = Gyro[Axis];
      RawSample.accel_mps2[Axis] = Accel[Axis];
    }
    // Nothing reaches the sink once it is being destroyed or a fatal error
    // stopped the outputs.
    RawSinkEntry->Use([this, &RawSample](void *Handle) { RawSinkPush(Handle, &RawSample); });
  }
#endif

  #if defined(WITH_ROS2)
  // Independent of the raw sink: the ROS 2 publish follows this sensor's ROS
  // flag (enable_for_ros / disable_for_ros, on by default with the server's
  // default topic visibility), so either output can be on or off.
  auto ROS2 = carla::ros2::ROS2::GetInstance();
  if (ROS2->IsEnabled() && bRos2StreamEnabled)
  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("ROS2 Send");
    auto StreamId = carla::streaming::detail::token_type(GetToken()).get_stream_id();
    AActor* ParentActor = GetAttachParentActor();
    FTransform SensorFTransform = DataStream.GetSensorTransform();
    if (ParentActor)
    {
      SensorFTransform =
          GetActorTransform().GetRelativeTransform(ParentActor->GetActorTransform());
    }
    const carla::geom::Transform SensorTransform(SensorFTransform);
    if (Ros2Pacer)
    {
      // Paced: stamp and publishers are resolved now, the publish itself runs
      // on the pacer thread at its release time (SubmitRos2Batch).
      // The task checks again that ROS 2 is still on when it runs.
      auto Publish = ROS2->PrepareIMUStamped(
          TimeOffsetSeconds, DataStream.GetSensorType(), StreamId,
          SensorTransform, Accelerometer, Gyroscope, Compass, this);
      Ros2Batch.push_back([ROS2, Publish]()
      {
        if (ROS2->IsEnabled())
        {
          Publish();
        }
      });
      Ros2BatchLags.push_back(TimeOffsetSeconds);
    }
    else
    {
      ROS2->ProcessDataFromIMUStamped(
          TimeOffsetSeconds, DataStream.GetSensorType(), StreamId,
          SensorTransform, Accelerometer, Gyroscope, Compass, this);
    }
  }
  #endif

  // The client stream carries one sample per sensor tick (sensor_tick holds,
  // as for every other sensor); the samples between ticks go to ROS 2 and the
  // raw sink only.
  if (bSendToClient)
  {
    TRACE_CPUPROFILER_EVENT_SCOPE(AInertialMeasurementUnitHighPrecision::SerializeAndSend);
    DataStream.SerializeAndSend(*this, Accelerometer, Gyroscope, Compass);
  }
}

// =========================================================================
// ZOH upsample helper: emits N copies of a frame-rate IMU value.
// =========================================================================

static void EmitZOHSamples(
    AInertialMeasurementUnitHighPrecision* Sensor,
    float OutputRateHz,
    float DeltaTime)
{
  // A long render stall must not enqueue an unbounded ZOH replay.
  const double Span = Sensor->GetEpisode().HasExternalTime()
      ? FMath::Min<double>(DeltaTime, UCarlaEpisode::ExternalMaxLagNs * 1.e-9) : DeltaTime;
  const int32 N = FMath::Max(1, FMath::RoundToInt(OutputRateHz * static_cast<float>(Span)));
  const carla::geom::Vector3D G = Sensor->ComputeGyroscope();
  const carla::geom::Vector3D A = Sensor->ComputeAccelerometerAtTime(
      Sensor->GetEpisode().HasExternalTime() ? Sensor->GetEpisode().GetElapsedGameTime()
                                             : static_cast<float>(Sensor->GetWorld()->GetTimeSeconds()));
  const float Compass = Sensor->ComputeCompass();
  for (int32 k = 0; k < N; ++k)
  {
    // Timestamps are evenly spaced across the frame ending at the frame stamp.
    // Sample k=0 is the oldest (furthest before the frame stamp),
    // sample k=N-1 is the most recent (at the frame stamp).
    const double tOffset =
        static_cast<double>(N - 1 - k) * Span / N;
    Sensor->PublishSubstepSample(tOffset, A, G, Compass, k == N - 1);
  }
}

// =========================================================================
// PostPhysTick: mode-dispatch to substep path, upsample ZOH path, or fallback.
// =========================================================================

// =========================================================================
// Paced ROS 2 publish (-ros2-imu-pacing).
// =========================================================================

void AInertialMeasurementUnitHighPrecision::StartRos2PacingOnce()
{
  if (bRos2PacingTried)
  {
    return;
  }
  bRos2PacingTried = true;
  auto *GameInstance = UCarlaStatics::GetGameInstance(GetWorld());
  if (GameInstance == nullptr)
  {
    return;
  }
  const FString Text = GameInstance->GetCarlaSettings().ROS2ImuPacing;
  carla::ros2::ImuPacingConfig Config;
  if (!carla::ros2::ImuPacingConfig::Parse(std::string(TCHAR_TO_UTF8(*Text)), Config))
  {
    UE_LOG(LogCarla, Error,
        TEXT("%s: -ros2-imu-pacing='%s' is not off, substep or a whole number of "
             "microseconds; publishing without pacing."),
        *GetName(), *Text);
    return;
  }
  if (Config.mode == carla::ros2::ImuPacingConfig::Mode::Off)
  {
    return;
  }
  Ros2Pacing = Config;
  Ros2Pacer = std::make_unique<carla::ros2::ImuPacer>();
  const bool External = GetEpisode().HasExternalTime();
  // An external solver can deliver 200 samples per 50 ms. A 1 ms floor
  // would throttle that stream to 1 kHz even with an arbitrarily large queue.
  // Keep scheduled offsets but let the worker catch up after a late batch.
  const double StockGap = Config.mode == carla::ros2::ImuPacingConfig::Mode::Fixed
      ? std::min(Config.interval_s, 0.001) : 0.001;
  Ros2Pacer->SetMinGap(External ? 0.0 : StockGap);
  Ros2Pacer->SetMaxPending(External ? MaxPendingSamples : 64);
  Ros2Pacer->Start();
  UE_LOG(LogCarla, Log, TEXT("%s: ROS 2 publish paced (%s)"), *GetName(), *Text);
}

void AInertialMeasurementUnitHighPrecision::StopRos2Pacing()
{
  // Drops what is not published yet; the pacer thread is joined, so no
  // stamp of this sensor goes out after this point.
  std::size_t Dropped = Ros2Batch.size();
  if (Ros2Pacer)
  {
    Dropped += Ros2Pacer->Stop();
    Ros2Pacer.reset();
  }
  Ros2Batch.clear();
  Ros2BatchLags.clear();
#if defined(WITH_ROS2)
  // Wall stamp mode: counted in the stamp clock records (no effect otherwise).
  carla::ros2::ROS2::GetInstance()->NotePendingDropped(Dropped);
#else
  (void)Dropped;
#endif
}

void AInertialMeasurementUnitHighPrecision::SubmitRos2Batch()
{
  if (!Ros2Pacer || Ros2Batch.empty())
  {
    Ros2Batch.clear();
    Ros2BatchLags.clear();
    return;
  }
  const std::vector<double> Offsets =
      carla::ros2::ImuPacingOffsets(Ros2Pacing, Ros2BatchLags, LastFrameSpanS);
  Ros2Pacer->SubmitBatch(std::move(Ros2Batch), Offsets);
  Ros2Batch.clear();
  Ros2BatchLags.clear();

  // The pacer drops the oldest waiting publishes when it cannot keep up.
  const std::size_t Dropped = Ros2Pacer->DroppedCount();
  const double NowS = FPlatformTime::Seconds();
  if (Dropped > Ros2DroppedReported && (Ros2DropReportWallS < 0.0 || NowS - Ros2DropReportWallS >= 1.0))
  {
    UE_LOG(LogCarla, Warning,
        TEXT("%s: paced ROS 2 publish fell behind; %llu samples dropped so far."),
        *GetName(), static_cast<unsigned long long>(Dropped));
    Ros2DroppedReported = Dropped;
    Ros2DropReportWallS = NowS;
  }
}

void AInertialMeasurementUnitHighPrecision::PostPhysTick(
    UWorld* World, ELevelTick TickType, float DeltaTime)
{
  const double NowS = FPlatformTime::Seconds();
  if (LastPostPhysWallS >= 0.0)
  {
    LastFrameSpanS = NowS - LastPostPhysWallS;
  }
  LastPostPhysWallS = NowS;

  StartRos2PacingOnce();
  Ros2Batch.clear();
  Ros2BatchLags.clear();
  PostPhysTickSamples(World, TickType, DeltaTime);
#if defined(WITH_ROS2)
  // ROS 2 or this sensor's ROS output switched off: drop what still waits.
  if (Ros2Pacer &&
      (!bRos2StreamEnabled || !carla::ros2::ROS2::GetInstance()->IsEnabled()))
  {
    Ros2Pacer->Clear();
  }
#endif
  SubmitRos2Batch();
}

void AInertialMeasurementUnitHighPrecision::PostPhysTickSamples(
    UWorld* World, ELevelTick TickType, float DeltaTime)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(AInertialMeasurementUnitHighPrecision::PostPhysTick);

  StartRawSinkOnce();
  // Read once per frame: the samples of this frame are published below.
  bRos2StreamEnabled = IsStreamEnabledForRos();

  // Upsample-only mode: skip substep registration entirely; emit ZOH samples.
  if (ConfiguredMode == EIMUOutputMode::Upsample)
  {
    ResetSubstepHistory();
    EmitZOHSamples(this, OutputRateHz, DeltaTime);
    return;
  }

  // Auto / Substep mode: try to register the substep callback on first tick.
  const bool bRegistering = SubstepCallback == nullptr && VehicleProxy == nullptr;
  if (bRegistering)
  {
    RegisterSubstepCallback();
  }

  // No callback registered (no valid proxy): fall back to ZOH upsample.
  // The base PrevLocation/PrevTime will be seeded by ComputeAccelerometerAtTime on
  // the first call; the base NaN guard handles the first-sample transition.
  if (SubstepCallback == nullptr)
  {
    ResetSubstepHistory();
    EmitZOHSamples(this, OutputRateHz, DeltaTime);
    return;
  }

  // Keep the original update for stock UE and the registration frame.
  if (!GetEpisode().HasExternalTime() || bRegistering)
  {
    FeedSubstepProxy();
  }

  // Drain all substep samples accumulated since the last frame.
  TArray<FIMUSubstepSample> Frame = MoveTemp(DeferredSamples);
  while (Chaos::TSimCallbackOutputHandle<FIMUSubstepOutput> Out =
             SubstepCallback->PopFutureOutputData_External())
  {
    Frame.Append(Out->Samples);
  }

  // The solver can already be ahead of the scene view while we drain the queue.
  const int64 FrameNs = FMath::RoundToInt64(GetEpisode().GetElapsedGameTime() * 1.e9);
  const int32 Future = Frame.IndexOfByPredicate(
      [FrameNs](const FIMUSubstepSample& Sample) { return Sample.SolvedNs > FrameNs; });
  if (Future != INDEX_NONE)
  {
    // Preserve the newest solves, but never publish a future observation.
    const int32 Start = FMath::Max(Future, Frame.Num() - MaxPendingSamples);
    if (Start > Future)
    {
      UE_LOG(LogCarla, Warning, TEXT("%s: dropped %d deferred IMU samples"),
          *GetName(), Start - Future);
    }
    DeferredSamples.Append(Frame.GetData() + Start, Frame.Num() - Start);
    Frame.SetNum(Future);
    if (Frame.IsEmpty()) return;
  }
  if (GetEpisode().HasExternalTime() && !Frame.IsEmpty())
  {
    const int64 Oldest = FrameNs - UCarlaEpisode::ExternalMaxLagNs;
    int32 Skip = FMath::Max(0, Frame.Num() - MaxPendingSamples);
    while (Skip < Frame.Num() && Frame[Skip].SolvedNs < Oldest) ++Skip;
    if (Skip)
    {
      UE_LOG(LogCarla, Warning, TEXT("%s: dropped %d stale IMU samples"), *GetName(), Skip);
      Frame.RemoveAt(0, Skip, EAllowShrinking::No);
      ResetSubstepHistory();
      LastSampleNs = -1;
    }
  }
  // In auto mode, select actual solved samples at the requested output rate.
  // Explicit substep mode retains every solve. Never synthesize a sample in the future.
  if (!Frame.IsEmpty() && Frame[0].SolvedNs >= 0 &&
      ConfiguredMode == EIMUOutputMode::Auto && OutputRateHz > 0.0f)
  {
    const int64 Period = FMath::Max<int64>(1, FMath::RoundToInt64(1.e9 / OutputRateHz));
    int32 Count = 0;
    for (auto& Sample : Frame)
    {
      if (LastSampleNs < 0 && Sample.SolvedNs % Period >= FMath::RoundToInt64(Sample.Dt * 1.e9)) continue;
      if (LastSampleNs >= 0 && Sample.SolvedNs / Period <= LastSampleNs / Period) continue;
      if (LastSampleNs >= 0) Sample.Dt = float(double(Sample.SolvedNs - LastSampleNs) * 1.e-9);
      LastSampleNs = Sample.SolvedNs;
      Frame[Count++] = Sample;
    }
    Frame.SetNum(Count);
    if (Frame.IsEmpty()) return;
  }
  else if (!Frame.IsEmpty() && Frame[0].SolvedNs >= 0)
  {
    // Explicit substep mode: account for gaps after dropping a backlog.
    for (auto& Sample : Frame)
    {
      if (LastSampleNs >= 0 && Sample.SolvedNs > LastSampleNs)
        Sample.Dt = static_cast<float>(double(Sample.SolvedNs - LastSampleNs) * 1.e-9);
      LastSampleNs = Sample.SolvedNs;
    }
  }
  const int32 N = Frame.Num();

  // No samples this frame (e.g. first frame before the physics thread has fired,
  // or a brief transition out of substep). The base PrevLocation/PrevTime become
  // stale when we were in the substep path last frame, which would cause a
  // one-frame spike in the base accelerometer. Fall back to ZOH upsample;
  // the base NaN/IsFinite guard will re-seed on the next valid call.
  if (N == 0)
  {
    if (GetEpisode().HasExternalTime()) return;
    // The next substep sample must not be differenced against a rotation or
    // positions from before this gap (it would be divided by one substep dt).
    ResetSubstepHistory();
    EmitZOHSamples(this, OutputRateHz, DeltaTime);
    return;
  }

  // Capture the mount (sensor relative to the vehicle body) once.
  if (!bMountCaptured)
  {
    if (!PhysicsOwner.IsValid()) return;
    const FTransform Rel = GetEpisode().HasExternalTime()
        ? GetActorTransform().GetRelativeTransform(PhysicsOwner->GetActorTransform())
        : GetRootComponent()->GetRelativeTransform();
    MountRelRot = Rel.GetRotation();
    MountOffsetLocal = Rel.GetLocation();
    bMountCaptured = true;
  }

  const ACarlaGameModeBase* GameMode = UCarlaStatics::GetGameMode(GetWorld());
  const float GRAVITY = (GameMode != nullptr) ? GameMode->IMUSensorGravity : -9.81f;
  // Convert UE's cm to meters (matches the base accelerometer convention).
  constexpr float TO_METERS = 1e-2f;

  // Compass uses the current frame value (low-rate orientation reference).
  const float Compass = ComputeCompass();

  // Precompute suffix sums of Dt for accurate per-substep timestamps.
  // SuffixDt[k] = sum of Frame[j].Dt for j = k+1 .. N-1.
  // This is the elapsed time from the END of substep k to the frame stamp,
  // which equals the per-substep time offset for sample k.
  TArray<double> SuffixDt;
  SuffixDt.SetNumUninitialized(N);
  SuffixDt[N - 1] = 0.0;
  for (int32 j = N - 2; j >= 0; --j)
  {
    SuffixDt[j] = SuffixDt[j + 1] + static_cast<double>(Frame[j + 1].Dt);
  }

  for (int32 k = 0; k < N; ++k)
  {
    const FIMUSubstepSample& S = Frame[k];

    // GetQ/GetP are the solved values at OnPostSolve_Internal time.
    const FQuat   BodyRot = S.RotQ;
    const FVector BodyPos = S.PosP;

    const FQuat   ImuRot = BodyRot * MountRelRot;
    const FVector ImuPos = BodyPos + BodyRot.RotateVector(MountOffsetLocal);

    carla::geom::Vector3D Gyro{};
    carla::geom::Vector3D Accel{};

    if (bSubstepPrevValid && S.Dt > 0.0f)
    {
      // Gyro: quaternion log map, also accurate for small angular rates.
      const auto Omega = carla::geom::AngularVelocityFromQuaternions(
          {PrevImuRot.W, PrevImuRot.X, PrevImuRot.Y, PrevImuRot.Z},
          {ImuRot.W, ImuRot.X, ImuRot.Y, ImuRot.Z},
          S.Dt);
      FVector wWorld(Omega[0], Omega[1], Omega[2]);
      FVector wLocal = ImuRot.UnrotateVector(wWorld);
      if (wLocal.ContainsNaN())
      {
        wLocal = FVector::ZeroVector;
      }
      Gyro = ComputeGyroscopeNoise(wLocal);

      // Accel: 2nd derivative (quadratic interpolation, same form as the base)
      // evaluated at the IMU point, plus gravity (cm -> m).
      if (!PrevImuPos[0].ContainsNaN() && !PrevImuPos[1].ContainsNaN() &&
          FMath::IsFinite(PrevSubDt) && PrevSubDt > 0.0f)
      {
        const float H1 = S.Dt;
        const float H2 = PrevSubDt;
        const float H12 = H1 + H2;
        const FVector A = PrevImuPos[1] / (H1 * H2);
        const FVector B = PrevImuPos[0] / (H2 * H12);
        const FVector C = ImuPos / (H1 * H12);
        FVector aWorld = TO_METERS * -2.0f * (A - B - C);
        aWorld.Z += GRAVITY;
        FVector aLocal = ImuRot.UnrotateVector(aWorld);
        Accel = ComputeAccelerometerNoise(aLocal);
      }
    }

    // Per-substep timestamp: use accumulated suffix dt for accuracy with
    // non-uniform substep sizes (robust to variable substep dt).
    const double Offset = S.SolvedNs >= 0 ? double(FrameNs - S.SolvedNs) * 1.e-9 : SuffixDt[k];
    PublishSubstepSample(Offset, Accel, Gyro, Compass, k == N - 1);

    // Advance integration state.
    PrevImuRot = ImuRot;
    bSubstepPrevValid = true;
    PrevImuPos[0] = PrevImuPos[1];
    PrevImuPos[1] = ImuPos;
    PrevSubDt = S.Dt;
  }

  // Substep path published each sample with its own timestamp; do NOT call
  // Super::PostPhysTick (avoids a duplicate frame-rate publish).
}
