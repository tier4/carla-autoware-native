// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: sensor.other.autoware_objects. See AutowareObjectsSensor.h and
// Docs/autoware_objects.md. The engine-independent logic (classification,
// identity, kinematics, visibility aggregation, detection model, delays) is in
// LibCarla (carla/ros2/AutowareObjects.h, AutowareDetectionModel.h) and unit
// tested there; this file reads the simulation and wires it together.

#include "Carla/Autoware/Sensors/AutowareObjectsSensor.h"

#include "Carla.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/RGL/IRGLBackend.h"
#include "Carla/Sensor/RGLLidar.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "Carla/Walker/WalkerBase.h"

#include <util/ue-header-guard-begin.h>
#include "Components/PrimitiveComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "Rendering/SkeletalMeshRenderData.h"
#include "Rendering/SkeletalMeshLODRenderData.h"
#include "Rendering/SkinWeightVertexBuffer.h"
#include "Engine/World.h"
#include "Misc/FileHelper.h"
#include <util/ue-header-guard-end.h>

#include <util/disable-ue4-macros.h>
#include <carla/ros2/AutowareDetectionModel.h>
#include <carla/ros2/AutowareLocalizationConfig.h>
#include <carla/ros2/AutowareMapTransform.h>
#include <carla/ros2/AutowareObjects.h>
#include <carla/ros2/publishers/AutowareObjectsPublisher.h>
#include <carla/ros2/types/msg/DetectedObjects.h>
#include <carla/ros2/types/msg/ObjectLidarVisibilityArray.h>
#include <carla/ros2/types/msg/TrackedObjects.h>
#include <carla/rpc/ObjectLabel.h>
#if defined(WITH_ROS2)
#include <carla/ros2/ROS2.h>
#endif
#include <util/enable-ue4-macros.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ao = carla::ros2::autoware_objects;
namespace cmsg = carla::ros2::msg;

namespace
{
constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kCmToM = 0.01;
/// Frames of object snapshots kept for LiDAR captures that arrive a frame late.
constexpr int32 kSnapshotFrames = 8;
/// Pedestrian boxes are at least this long and wide (a walker's mesh box can be
/// thinner than the space a walking person takes).
constexpr double kMinPedestrianSize = 0.4;

std::string ToStd(const FString &S) { return std::string(TCHAR_TO_UTF8(*S)); }

/// One object of one frame, in the Autoware map frame.
struct FObjectSample
{
  uint32 ActorId = 0u;
  uint8 Label = ao::UNKNOWN;
  std::string RoleName;
  double X = 0.0, Y = 0.0, Z = 0.0, Yaw = 0.0;
  double Length = 0.0, Width = 0.0, Height = 0.0;
  double DistanceXY = 0.0;
  ao::KinematicsEstimate Kinematics;
};

/// The objects in range at one frame.
struct FFrameSample
{
  uint64 Frame = 0u;
  double SimTime = 0.0;
  int32 StampSec = 0;
  uint32 StampNsec = 0u;
  carla::ros2::AutowareMapPose Ego;  // the sensor (base_link) in the map frame
  std::vector<FObjectSample> Objects;
};

struct FGroundTruthSample
{
  std::optional<cmsg::TrackedObjects> Objects;
  std::optional<cmsg::ObjectLidarVisibilityArray> Visibility;
};

struct FObjectGeometry
{
  uint8 Label = ao::UNKNOWN;
  FBox LocalBox{ForceInit};
};

struct FLidarSource
{
  TWeakObjectPtr<ARGLLidar> Lidar;
  bool bCountingEnabledHere = false;
  uint64 LastFrame = 0u;
};

enum class EVelocitySource : uint8 { Auto, FiniteDifference, Simulation };

} // namespace

struct FAutowareObjectsSensorState
{
  // ---- configuration ----
  double SamplePeriod = 0.1;
  carla::ros2::AutowareObjectsTopics Topics;
  double Range = 300.0;
  bool bGroundTruthVisibleOnly = false;
  bool bLidarVisibility = true;
  bool bRequestSceneSync = true;
  ao::ClassificationOverrides Overrides;
  EVelocitySource VelocitySource = EVelocitySource::Auto;
  ao::DetectionModel Model;
  bool bModelError = false;
  bool bUnknownAssumeVisible = true;
  ao::DetectionNoise Noise;
  double PointsScale = 1.0;
  bool bPersistence = true;
  ao::DetectionPersistence Persistence;
  double DetectionDelay = 0.0;
  double GroundTruthDelay = 0.0;
  carla::ros2::AutowareLocalizationConfig MapConfig;

  // ---- runtime ----
  ao::IdentityRegistry Identity;
  ao::KinematicsTracker Tracker;
  uint64 NoiseSeed = 0u;
  uint64 SampleIndex = 0u;
  TMap<uint32, FObjectGeometry> Geometry;
  std::deque<FFrameSample> Snapshots;
  TArray<FLidarSource> Lidars;
  // Newest capture of each lidar not yet used by a sample.
  std::map<const ARGLLidar *, ao::LidarCapture> Pending;
  double NextLidarRefresh = -1.0;
  ao::SampleSchedule Schedule;
  ao::DelayQueue<cmsg::DetectedObjects> DetectedQueue;
  ao::DelayQueue<FGroundTruthSample> GroundTruthQueue;
  TWeakObjectPtr<ACarlaWheeledVehicle> Ego;
  double NextEgoSearch = -1.0;

  double NextDiagnostics = 0.0;
};

// ===========================================================================

AAutowareObjectsSensor::AAutowareObjectsSensor(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
  PrimaryActorTick.TickGroup = TG_PostPhysics;
}

FActorDefinition AAutowareObjectsSensor::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeAutowareObjectsDefinition();
}

void AAutowareObjectsSensor::Set(const FActorDescription &Description)
{
  Super::Set(Description);
  // The sensor samples on its own period ("sample_period") but has to see
  // every frame: LiDAR captures are matched to the object poses of the frame
  // they were traced in.
  SetActorTickInterval(0.0f);

  State = MakeShared<FAutowareObjectsSensorState>();
  FAutowareObjectsSensorState &S = *State;
  const auto &A = Description.Variations;
  using BP = UActorBlueprintFunctionLibrary;
  const auto Str = [&A](const TCHAR *Name, const TCHAR *Default) {
    return BP::RetrieveActorAttributeToString(Name, A, Default);
  };
  const auto Bool = [&A](const TCHAR *Name, bool Default) {
    return BP::RetrieveActorAttributeToBool(Name, A, Default);
  };
  // Map coordinates need double precision: parse the attribute's value text
  // (every attribute type keeps it; RetrieveActorAttributeToString would
  // refuse a Float attribute and return the default).
  const auto Double = [&A](const TCHAR *Name, double Default) {
    const FActorAttribute *Attribute = A.Find(Name);
    return (Attribute == nullptr || Attribute->Value.IsEmpty()) ? Default : FCString::Atod(*Attribute->Value);
  };

  S.SamplePeriod = FMath::Max(0.0, Double(TEXT("sample_period"), 0.1));
  S.Schedule.SetPeriod(S.SamplePeriod);
  // Finite-difference velocities span at least this much history (negative:
  // the sample period), so a pose applied a frame late is not a velocity spike.
  const double Window = Double(TEXT("velocity_window"), -1.0);
  S.Tracker.SetWindow(Window < 0.0 ? S.SamplePeriod : Window);
  if (Bool(TEXT("publish_ground_truth_objects"), true))
  {
    S.Topics.ground_truth_objects = ToStd(Str(TEXT("ground_truth_objects_topic"),
        TEXT("/perception/object_recognition/ground_truth/objects")));
  }
  if (Bool(TEXT("publish_detected_objects"), false))
  {
    S.Topics.detected_objects = ToStd(Str(TEXT("detected_objects_topic"),
        TEXT("/perception/object_recognition/detection/objects")));
  }
  if (Bool(TEXT("publish_object_visibility"), true))
  {
    S.Topics.object_visibility = ToStd(Str(TEXT("object_visibility_topic"),
        TEXT("/perception/object_recognition/ground_truth/object_visibility")));
  }
  for (const std::string &Name : carla::ros2::DisableDuplicateTopics(S.Topics))
  {
    UE_LOG(LogCarla, Error, TEXT("autoware_objects: topic '%s' is configured for two outputs of different types; "
        "only the first one (ground truth, visibility, detections) is published"), UTF8_TO_TCHAR(Name.c_str()));
  }
  if (S.Topics.ground_truth_objects.empty() && S.Topics.object_visibility.empty() && S.Topics.detected_objects.empty())
  {
    return;
  }
  S.Range = FMath::Max(0.0, Double(TEXT("range"), 300.0));

  const FString GtFilter = Str(TEXT("ground_truth_filter"), TEXT("range")).ToLower();
  S.bGroundTruthVisibleOnly = GtFilter == TEXT("visible");
  if (GtFilter != TEXT("range") && GtFilter != TEXT("visible"))
  {
    UE_LOG(LogCarla, Error, TEXT("autoware_objects: ground_truth_filter '%s' is not range|visible; using range"), *GtFilter);
  }
  const FString VisSource = Str(TEXT("visibility_source"), TEXT("auto")).ToLower();
  S.bLidarVisibility = VisSource != TEXT("none");
  S.bRequestSceneSync = Bool(TEXT("request_scene_sync"), true);

  std::string OverrideErrors;
  S.Overrides = ao::ClassificationOverrides::Parse(ToStd(Str(TEXT("classification_overrides"), TEXT(""))), &OverrideErrors);
  if (!OverrideErrors.empty())
  {
    UE_LOG(LogCarla, Error, TEXT("autoware_objects: classification_overrides: %s"), UTF8_TO_TCHAR(OverrideErrors.c_str()));
  }
  S.Identity.SetSource(Str(TEXT("uuid_source"), TEXT("actor_id")).ToLower() == TEXT("role_name")
      ? ao::UuidSource::RoleName : ao::UuidSource::ActorId);
  const FString Velocity = Str(TEXT("velocity_source"), TEXT("auto")).ToLower();
  S.VelocitySource = Velocity == TEXT("finite_difference") ? EVelocitySource::FiniteDifference
      : Velocity == TEXT("simulation") ? EVelocitySource::Simulation : EVelocitySource::Auto;

  S.GroundTruthDelay = FMath::Max(0.0, Double(TEXT("ground_truth_publishing_delay"), 0.0));
  S.MapConfig.reference_map_x = Double(TEXT("reference_map_x"), 0.0);
  S.MapConfig.reference_map_y = Double(TEXT("reference_map_y"), 0.0);
  S.MapConfig.reference_map_z = Double(TEXT("reference_map_z"), 0.0);
  S.MapConfig.reference_map_yaw = Double(TEXT("reference_map_yaw_rad"), 0.0);
  S.MapConfig.reference_carla_base_x = Double(TEXT("reference_carla_base_x"), 0.0);
  S.MapConfig.reference_carla_base_y = Double(TEXT("reference_carla_base_y"), 0.0);
  S.MapConfig.reference_carla_base_z = Double(TEXT("reference_carla_base_z"), 0.0);
  S.MapConfig.reference_carla_base_yaw = Double(TEXT("reference_carla_base_yaw_rad"), 0.0);
  S.MapConfig.map_to_carla_scale = Double(TEXT("map_to_carla_scale"), 1.0);
  S.MapConfig.map_to_carla_xy_yaw = Double(TEXT("map_to_carla_xy_yaw_rad"), 0.0);
  S.MapConfig.map_to_carla_yaw = Double(TEXT("map_to_carla_yaw_rad"), 0.0);

  // The visibility topic includes the detection decision even when detections are off.
  if (S.Topics.detected_objects.empty() && S.Topics.object_visibility.empty())
  {
    return;
  }
  S.NoiseSeed = static_cast<uint64>(BP::RetrieveActorAttributeToInt(TEXT("noise_seed"), A, 0));
  const FString ModelKind = Str(TEXT("detection_model"), TEXT("passthrough")).ToLower();
  S.Model.min_points = Double(TEXT("detection_min_points"), 1.0);
  S.PointsScale = FMath::Max(0.0, Double(TEXT("detection_points_scale"), 1.0));
  if (ModelKind == TEXT("lut") || ModelKind == TEXT("logistic"))
  {
    const FString Path = Str(TEXT("detection_model_file"), TEXT(""));
    FString Json;
    std::string Error;
    if (Path.IsEmpty() || !FFileHelper::LoadFileToString(Json, *Path))
    {
      Error = "cannot read detection_model_file '" + ToStd(Path) + "'";
    }
    else
    {
      ao::DetectionModel Loaded;
      if (ao::ParseDetectionModelJson(ToStd(Json),
              ModelKind == TEXT("lut") ? ao::DetectionModelKind::Lut : ao::DetectionModelKind::Logistic,
              Loaded, Error))
      {
        Loaded.min_points = S.Model.min_points;
        S.Model = std::move(Loaded);
        Error.clear();
        UE_LOG(LogCarla, Log, TEXT("autoware_objects: detection model %s from %s (%s)"),
            *ModelKind, *Path, UTF8_TO_TCHAR(S.Model.description.c_str()));
      }
    }
    if (!Error.empty())
    {
      // No silent fallback: detections would not follow the requested model.
      S.bModelError = true;
      UE_LOG(LogCarla, Error, TEXT("autoware_objects: %s; detected objects are not published"),
          UTF8_TO_TCHAR(Error.c_str()));
    }
  }
  else if (ModelKind != TEXT("passthrough"))
  {
    S.bModelError = true;
    UE_LOG(LogCarla, Error, TEXT("autoware_objects: detection_model '%s' is not passthrough|lut|logistic; detected objects are not published"), *ModelKind);
  }
  S.bPersistence = Str(TEXT("detection_persistence"), TEXT("model")).ToLower() != TEXT("none");
  S.bUnknownAssumeVisible = Str(TEXT("detection_unknown_visibility"), TEXT("assume_visible")).ToLower() != TEXT("drop");
  S.Noise.position_stddev = FMath::Max(0.0, Double(TEXT("detection_position_stddev"), 0.0));
  S.Noise.missing_probability = FMath::Clamp(Double(TEXT("detection_missing_probability"), 0.0), 0.0, 1.0);
  S.DetectionDelay = FMath::Max(0.0, Double(TEXT("detection_publishing_delay"), 0.0));
}

void AAutowareObjectsSensor::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
  if (State.IsValid())
  {
    if (IRGLBackend *Backend = FRGLBackendRegistry::Get())
    {
      for (const FLidarSource &Source : State->Lidars)
      {
        if (Source.bCountingEnabledHere && Source.Lidar.IsValid() && Source.Lidar->GetRGLSessionHandle() != nullptr)
        {
          Backend->SetObjectHitCounting(Source.Lidar->GetRGLSessionHandle(), this, false);
        }
      }
    }
  }
#if defined(WITH_ROS2)
  carla::ros2::ROS2::GetInstance()->UnregisterAutowareObjects(this);
#endif
  Super::EndPlay(EndPlayReason);
}

ACarlaWheeledVehicle *AAutowareObjectsSensor::FindEgo() const
{
  for (AActor *Parent = GetAttachParentActor(); Parent; Parent = Parent->GetAttachParentActor())
  {
    if (ACarlaWheeledVehicle *Vehicle = Cast<ACarlaWheeledVehicle>(Parent))
    {
      return Vehicle;
    }
  }
  return nullptr;
}

namespace
{

/// Skin the walker's current pose in component space. Cooked meshes can discard
/// CPU buffers; in that case keep the registered actor box rather than reading
/// GPU-only buffers or forcing a render-thread readback.
void FitWalkerBox(const AActor &Actor, FBox &Out)
{
  const AWalkerBase *Walker = Cast<AWalkerBase>(&Actor);
  if (!Walker || Walker->bUsesWheelChair)
  {
    return; // The registered wheelchair box includes the attached chair.
  }
  USkeletalMeshComponent *Mesh = Walker->GetMesh();
  const auto *Asset = Mesh ? Mesh->GetSkeletalMeshAsset() : nullptr;
  const auto *Data = Asset ? Asset->GetResourceForRendering() : nullptr;
  if (!Data || Mesh->GetComponentSpaceTransforms().Num() < Asset->GetRefSkeleton().GetRawBoneNum())
  {
    return;
  }
  for (const FSkeletalMeshLODRenderData &Lod : Data->LODRenderData)
  {
    const auto &Positions = Lod.StaticVertexBuffers.PositionVertexBuffer;
    const FSkinWeightVertexBuffer *Weights = Lod.GetSkinWeightVertexBuffer();
    if (!Positions.GetAllowCPUAccess() || !Positions.GetNumVertices() ||
        !Weights || Weights->GetNumVertices() != Positions.GetNumVertices() ||
        !Weights->GetDataVertexBuffer() || !Weights->GetDataVertexBuffer()->GetWeightData() ||
        (Weights->GetVariableBonesPerVertex() &&
         (!Weights->GetLookupVertexBuffer() || !Weights->GetLookupVertexBuffer()->GetLookupData())))
    {
      continue;
    }
    TArray<FMatrix44f> Matrices;
    Mesh->CacheRefToLocalMatrices(Matrices);
    TArray<FVector3f> Vertices;
    USkinnedMeshComponent::ComputeSkinnedPositions(Mesh, Vertices, Matrices, Lod, *Weights);
    const FTransform ToActor = Mesh->GetComponentTransform().GetRelativeTransform(Actor.GetActorTransform());
    FBox Bounds(ForceInit);
    for (const auto &Section : Lod.RenderSections)
    {
      if (!Section.bDisabled)
      {
        for (uint32 I = Section.BaseVertexIndex; I < Section.BaseVertexIndex + Section.NumVertices; ++I)
        {
          Bounds += ToActor.TransformPosition(FVector(Vertices[I]));
        }
      }
    }
    if (Bounds.IsValid && Bounds.GetVolume() > 0.0)
    {
      Out = Bounds;
      return;
    }
  }
}

uint8 ClassifyActor(const FCarlaActor &View, const ao::ClassificationOverrides &Overrides)
{
  const FActorInfo *Info = View.GetActorInfo();
  ao::ClassificationInput In;
  In.is_walker = View.GetActorType() == FCarlaActor::ActorType::Walker;
  if (Info != nullptr)
  {
    const auto &V = Info->Description.Variations;
    const auto Get = [&V](const TCHAR *Key) {
      const FActorAttribute *A = V.Find(Key);
      return A != nullptr ? ToStd(A->Value) : std::string{};
    };
    In.type_id = ToStd(Info->Description.Id);
    In.base_type = Get(TEXT("base_type"));
    In.special_type = Get(TEXT("special_type"));
    const std::string Wheels = Get(TEXT("number_of_wheels"));
    In.number_of_wheels = Wheels.empty() ? 0 : std::atoi(Wheels.c_str());
    for (const auto Tag : Info->SemanticTags)
    {
      In.semantic_tags.push_back(static_cast<uint8_t>(Tag));
    }
  }
  return ao::Classify(In, Overrides);
}

std::string RoleNameOf(const FCarlaActor &View)
{
  const FActorInfo *Info = View.GetActorInfo();
  if (Info == nullptr)
  {
    return {};
  }
  const FActorAttribute *A = Info->Description.Variations.Find(TEXT("role_name"));
  return A != nullptr ? ToStd(A->Value) : std::string{};
}

bool SimulatesPhysics(const AActor &Actor)
{
  const UPrimitiveComponent *Root = Cast<UPrimitiveComponent>(Actor.GetRootComponent());
  return Root != nullptr && Root->IsSimulatingPhysics();
}

void SetStamp(cmsg::Header &Header, int32 Sec, uint32 Nsec)
{
  Header.stamp.sec = Sec;
  Header.stamp.nanosec = Nsec;
  Header.frame_id = "map";
}

void SetPose(cmsg::PoseWithCovariance &P, double X, double Y, double Z, double Yaw)
{
  P.pose.position.x = X;
  P.pose.position.y = Y;
  P.pose.position.z = Z;
  P.pose.orientation.x = 0.0;
  P.pose.orientation.y = 0.0;
  P.pose.orientation.z = std::sin(Yaw * 0.5);
  P.pose.orientation.w = std::cos(Yaw * 0.5);
}

void SetShape(cmsg::Shape &Shape, const FObjectSample &O)
{
  Shape.type = cmsg::Shape::BOUNDING_BOX;
  Shape.dimensions.x = O.Length;
  Shape.dimensions.y = O.Width;
  Shape.dimensions.z = O.Height;
}

void SetTwist(cmsg::TwistWithCovariance &T, const FObjectSample &O)
{
  double Bx = 0.0, By = 0.0;
  ao::MapToBody(O.Yaw, O.Kinematics.vx, O.Kinematics.vy, Bx, By);
  T.twist.linear.x = Bx;
  T.twist.linear.y = By;
  T.twist.linear.z = O.Kinematics.vz;
  T.twist.angular.z = O.Kinematics.yaw_rate;
}

} // namespace

void AAutowareObjectsSensor::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaSeconds)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(AAutowareObjectsSensor::PostPhysTick);
  Super::PostPhysTick(World, TickType, DeltaSeconds);
  if (!State.IsValid())
  {
    return;
  }
  const UCarlaEpisode &Episode = GetEpisode();
  if (!Episode.bIsPrimaryServer)
  {
    return;  // the primary server publishes
  }
  FAutowareObjectsSensorState &S = *State;
  const bool bPublishTruth = !S.Topics.ground_truth_objects.empty();
  const bool bPublishVisibility = !S.Topics.object_visibility.empty();
  const bool bPublishDetections = !S.Topics.detected_objects.empty() && !S.bModelError;
  if (!bPublishTruth && !bPublishVisibility && !bPublishDetections)
  {
    return;  // every output off: the sensor does nothing (and counts no returns)
  }
#if defined(WITH_ROS2)
  auto ROS2 = carla::ros2::ROS2::GetInstance();
  if (!ROS2->IsEnabled())
  {
    return;
  }
#else
  return;
#endif
  const double Now = Episode.GetElapsedGameTime();
  const uint64 Frame = GFrameCounter;
  IRGLBackend *Backend = FRGLBackendRegistry::Get();

  // ---- the ego ----
  if (!S.Ego.IsValid() && Now >= S.NextEgoSearch)
  {
    S.Ego = FindEgo();
    S.NextEgoSearch = Now + 1.0;
  }
  ACarlaWheeledVehicle *Ego = S.Ego.Get();
  if (Ego == nullptr)
  {
    return;
  }

  // ---- the LiDARs on the ego (refreshed every second: they may spawn later) ----
  if (S.bLidarVisibility && Backend != nullptr && Now >= S.NextLidarRefresh)
  {
    S.NextLidarRefresh = Now + 1.0;
    S.Lidars.RemoveAll([](const FLidarSource &L) { return !L.Lidar.IsValid(); });
    TArray<AActor *> Attached;
    Ego->GetAttachedActors(Attached, true, true);
    for (AActor *Actor : Attached)
    {
      ARGLLidar *Lidar = Cast<ARGLLidar>(Actor);
      if (Lidar == nullptr)
      {
        continue;
      }
      FLidarSource *Known = S.Lidars.FindByPredicate([Lidar](const FLidarSource &L) { return L.Lidar.Get() == Lidar; });
      if (Known == nullptr)
      {
        Known = &S.Lidars.AddDefaulted_GetRef();
        Known->Lidar = Lidar;
      }
      if (!Known->bCountingEnabledHere && !Lidar->IsRglVisibilityOnly() && Lidar->GetRGLSessionHandle() != nullptr)
      {
        Known->bCountingEnabledHere = Backend->SetObjectHitCounting(Lidar->GetRGLSessionHandle(), this, true);
      }
    }
  }

  // ---- snapshot of this frame ----
  FFrameSample Sample;
  Sample.Frame = Frame;
  Sample.SimTime = Now;
#if defined(WITH_ROS2)
  ROS2->GetFrameStamp(Sample.StampSec, Sample.StampNsec);
#endif
  const FCarlaActor *SelfView = Episode.FindCarlaActor(this);
  const FTransform SelfWorld = SelfView != nullptr ? SelfView->GetActorGlobalTransform() : GetActorTransform();
  const FVector EgoLoc = SelfWorld.GetLocation();
  const carla::ros2::AutowareMapPose EgoMap = carla::ros2::CarlaToAutowareMap(
      S.MapConfig, EgoLoc.X * kCmToM, EgoLoc.Y * kCmToM, EgoLoc.Z * kCmToM, SelfWorld.Rotator().Yaw);

  Sample.Ego = EgoMap;
  TSet<uint32> Alive;
  for (const auto &It : Episode.GetActorRegistry())
  {
    const FCarlaActor *View = It.Value.Get();
    if (View == nullptr)
    {
      continue;
    }
    const auto Type = View->GetActorType();
    if (Type != FCarlaActor::ActorType::Vehicle && Type != FCarlaActor::ActorType::Walker)
    {
      continue;
    }
    const AActor *Actor = View->GetActor();
    if (Actor == nullptr || View->IsDormant() || Actor == Ego)
    {
      continue;  // dormant actors are not in the world (and not in the LiDAR scene)
    }
    const uint32 Id = View->GetActorId();
    Alive.Add(Id);
    const FActorInfo *Info = View->GetActorInfo();
    if (Info == nullptr)
    {
      continue;
    }
    const FTransform ActorWorld = View->GetActorGlobalTransform();
    FObjectGeometry *Geometry = S.Geometry.Find(Id);
    if (!Geometry)
    {
      Geometry = &S.Geometry.Add(Id);
      Geometry->Label = ClassifyActor(*View, S.Overrides);
      if (const auto *Vehicle = Cast<ACarlaWheeledVehicle>(Actor))
      {
        Geometry->LocalBox = Vehicle->GetClosedVehicleCuboid();
      }
      else
      {
        const FBoundingBox &Box = Info->BoundingBox;
        Geometry->LocalBox = FBox(-Box.Extent, Box.Extent).TransformBy(FTransform(Box.Rotation, Box.Origin));
      }
    }
    // Keep the dimensions in the actor's local axes. Projecting the eight
    // corners onto a level box would change a rigid vehicle's size on slopes.
    const FVector Forward = ActorWorld.GetRotation().GetForwardVector();
    const double YawDeg = FMath::RadiansToDegrees(std::atan2(Forward.Y, Forward.X));
    const auto MapCenter = [&](const FBox &Box) {
      const FVector Center = ActorWorld.TransformPosition(Box.GetCenter());
      return carla::ros2::CarlaToAutowareMap(
          S.MapConfig, Center.X * kCmToM, Center.Y * kCmToM, Center.Z * kCmToM, YawDeg);
    };
    auto Map = MapCenter(Geometry->LocalBox);

    // Kinematics: the engine's velocity only for physics-driven actors;
    // actors moved by teleport (set_transform, scenario bridges) and walkers
    // get a finite difference of their poses.
    ao::KinematicsEstimate Kin;
    const ao::PoseSample Pose{Now, Map.x, Map.y, Map.z, Map.yaw};
    const bool bPhysics = SimulatesPhysics(*Actor);
    const bool bUseSimulation = S.VelocitySource == EVelocitySource::Simulation ||
        (S.VelocitySource == EVelocitySource::Auto && bPhysics && Type == FCarlaActor::ActorType::Vehicle);
    if (bUseSimulation)
    {
      const FVector V = View->GetActorVelocity() * kCmToM;
      const FVector W = View->GetActorAngularVelocity();  // deg/s, UE axes
      Kin.origin = ao::KinematicsEstimate::Origin::Simulation;
      carla::ros2::CarlaToAutowareMapVector(S.MapConfig, V.X, V.Y, V.Z, Kin.vx, Kin.vy, Kin.vz);
      Kin.yaw_rate = -W.Z * kPi / 180.0;  // left-handed UE yaw -> right-handed
      S.Tracker.Observe(Id, Pose, Kin);
    }
    else
    {
      Kin = S.Tracker.Update(Id, Pose);
    }

    // Fit limbs only for frames that can be sampled. Keep the velocity
    // reference above fixed to the actor so a swinging arm cannot move it.
    FBox Bounds = Geometry->LocalBox;
    if (Type == FCarlaActor::ActorType::Walker && S.Schedule.Due(Now) &&
        std::hypot(Map.x - EgoMap.x, Map.y - EgoMap.y) <= S.Range + Bounds.GetExtent().Size() * kCmToM)
    {
      FitWalkerBox(*Actor, Bounds);
      Map = MapCenter(Bounds);
    }
    const double Dx = Map.x - EgoMap.x;
    const double Dy = Map.y - EgoMap.y;
    const double Dz = Map.z - EgoMap.z;
    if (std::sqrt(Dx * Dx + Dy * Dy + Dz * Dz) > S.Range)
    {
      continue;
    }
    const FVector HalfSize = Bounds.GetExtent() * ActorWorld.GetScale3D().GetAbs();
    FObjectSample O;
    O.ActorId = Id;
    O.Label = Geometry->Label;
    O.RoleName = RoleNameOf(*View);
    O.X = Map.x;
    O.Y = Map.y;
    O.Z = Map.z;
    O.Yaw = Map.yaw;
    O.Length = 2.0 * HalfSize.X * kCmToM;
    O.Width = 2.0 * HalfSize.Y * kCmToM;
    O.Height = 2.0 * HalfSize.Z * kCmToM;
    if (O.Label == ao::PEDESTRIAN)
    {
      O.Length = FMath::Max(O.Length, kMinPedestrianSize);
      O.Width = FMath::Max(O.Width, kMinPedestrianSize);
    }
    O.DistanceXY = std::sqrt(Dx * Dx + Dy * Dy);
    O.Kinematics = Kin;
    Sample.Objects.push_back(std::move(O));
  }
  // Forget the identities of actors that are gone before naming new ones: a
  // scenario entity respawned in the same frame keeps its role_name UUID.
  S.Identity.Prune([&Alive](uint32 Id) { return Alive.Contains(Id); });
  S.Snapshots.push_back(std::move(Sample));
  while (S.Snapshots.size() > static_cast<size_t>(kSnapshotFrames))
  {
    S.Snapshots.pop_front();
  }

  // ---- LiDAR captures ----
  int32 LidarCount = 0;
  if (S.bLidarVisibility && Backend != nullptr)
  {
    for (FLidarSource &Source : S.Lidars)
    {
      ARGLLidar *Lidar = Source.Lidar.Get();
      if (Lidar == nullptr || Lidar->GetRGLSessionHandle() == nullptr)
      {
        continue;
      }
      ++LidarCount;
      FRGLObjectHits Hits;
      if (!Backend->GetObjectHits(Lidar->GetRGLSessionHandle(), Hits) || !Hits.bValid || Hits.Frame <= Source.LastFrame)
      {
        continue;
      }
      Source.LastFrame = Hits.Frame;
      ao::LidarCapture C;
      C.source = Hits.Source == ERGLObjectHitSource::Lightweight ? ao::VisibilitySource::Lightweight
                                                                 : ao::VisibilitySource::FullResolution;
      C.frame = Hits.Frame;
      C.scene_time = Hits.SceneTimeSeconds;
      C.rays_cast = Hits.RaysCast;
      C.rays_full = Hits.RaysFullPattern;
      for (const auto &KV : Hits.HitsByActorId)
      {
        C.hits.emplace(KV.Key, KV.Value);
      }
      // Keep the newest capture when a lidar is faster than the sample period.
      S.Pending[Lidar] = std::move(C);
      S.Schedule.NoteCapture(Now);
    }
    for (auto It = S.Pending.begin(); It != S.Pending.end();)
    {
      const bool bAlive = S.Lidars.ContainsByPredicate([&It](const FLidarSource &L) { return L.Lidar.Get() == It->first; });
      It = bAlive ? std::next(It) : S.Pending.erase(It);
    }
  }

  // ---- whether to sample, and which frame ----
  // With LiDAR visibility a sample takes each lidar's newest capture: once every
  // lidar has delivered one since the last sample (the lidars may capture in
  // different frames), at the frame of the latest of them, whose poses the
  // counts belong to (a lidar that captured a frame earlier counts the same
  // actors). The wait is bounded (SampleSchedule): a sample goes ahead without a
  // lidar that does not deliver (lidars_counted < lidars_expected; objects get
  // NO_CAPTURE when no lidar delivered).
  const FFrameSample *CaptureSnapshot = nullptr;
  if (!S.Pending.empty())
  {
    uint64 Latest = 0u;
    for (const auto &KV : S.Pending)
    {
      Latest = std::max<uint64>(Latest, static_cast<uint64>(KV.second.frame));
    }
    const auto It = std::find_if(S.Snapshots.rbegin(), S.Snapshots.rend(),
        [Latest](const FFrameSample &F) { return F.Frame == Latest; });
    CaptureSnapshot = It != S.Snapshots.rend() ? &*It : nullptr;
  }
  const FFrameSample *Snapshot = nullptr;
  std::vector<ao::LidarCapture> Captures;
  switch (S.Schedule.Decide(Now, static_cast<std::size_t>(LidarCount), S.Pending.size(),
      CaptureSnapshot != nullptr ? std::optional<double>(CaptureSnapshot->SimTime) : std::nullopt))
  {
    case ao::SampleSchedule::Action::CaptureFrame:
      Snapshot = CaptureSnapshot;
      for (auto &KV : S.Pending)
      {
        Captures.push_back(std::move(KV.second));
      }
      S.Pending.clear();
      break;
    case ao::SampleSchedule::Action::CurrentFrame:
      Snapshot = &S.Snapshots.back();
      S.Pending.clear();
      break;
    case ao::SampleSchedule::Action::Wait:
      break;
  }

  if (Snapshot != nullptr)
  {
    ++S.SampleIndex;
    S.Schedule.Sampled(Snapshot->SimTime);

    // Coverage of the RGL scene, to tell missing objects from occluded ones.
    TMap<uint32, FRGLActorCoverage> Coverage;
    const bool bNeedVisibility = bPublishVisibility || bPublishDetections || S.bGroundTruthVisibleOnly;
    const bool bEvaluate = bNeedVisibility && S.bLidarVisibility && LidarCount > 0 && Backend != nullptr;
    if (bEvaluate)
    {
      Backend->GetActorCoverage(World, Coverage);
    }
    std::vector<const ao::LidarCapture *> CapturePtrs;
    for (const auto &C : Captures)
    {
      CapturePtrs.push_back(&C);
    }

    FGroundTruthSample Truth;
    std::optional<cmsg::DetectedObjects> Detected;
    if (bPublishDetections)
    {
      SetStamp(Detected.emplace().header, Snapshot->StampSec, Snapshot->StampNsec);
    }
    if (bPublishTruth)
    {
      SetStamp(Truth.Objects.emplace().header, Snapshot->StampSec, Snapshot->StampNsec);
    }
    if (bPublishVisibility)
    {
      auto &Visibility = Truth.Visibility.emplace();
      SetStamp(Visibility.header, Snapshot->StampSec, Snapshot->StampNsec);
      if (!Captures.empty())
      {
        double T = Captures.front().scene_time;
        for (const auto &C : Captures)
        {
          T = FMath::Max(T, C.scene_time);
        }
        ao::SplitSeconds(T, Visibility.capture_stamp.sec, Visibility.capture_stamp.nanosec);
      }
      else
      {
        Visibility.capture_stamp = Visibility.header.stamp;
      }
      Visibility.frame = Snapshot->Frame;
      Visibility.lidars_expected = static_cast<uint16_t>(bEvaluate ? LidarCount : 0);
      Visibility.lidars_counted = static_cast<uint16_t>(Captures.size());
    }

    bool bRequestSync = false;
    for (const FObjectSample &O : Snapshot->Objects)
    {
      bool bInScene = true;
      if (bEvaluate)
      {
        const FRGLActorCoverage *Cov = Coverage.Find(O.ActorId);
        bInScene = Cov != nullptr && Cov->Entities > 0 && (!Cov->bSkeletalExpected || Cov->bSkeletalComplete);
      }
      const ao::ObjectVisibility Vis = ao::AggregateVisibility(
          O.ActorId, bInScene, CapturePtrs, static_cast<uint16_t>(bEvaluate ? LidarCount : 0));
      if (Vis.status == ao::VisibilityStatus::NotInScene)
      {
        if (Truth.Visibility)
        {
          Truth.Visibility->scene_incomplete = true;
        }
        bRequestSync = true;
      }

      const auto PreviousDuplicates = S.Identity.duplicates;
      const std::array<uint8_t, 16> Uuid = S.Identity.Get(Episode.GetId(), O.ActorId, O.RoleName);
      if (S.Identity.duplicates != PreviousDuplicates)
      {
        UE_LOG(LogCarla, Warning, TEXT("autoware_objects: duplicate role name for actor %u, uuid_role_duplicates=%llu"),
            O.ActorId, static_cast<unsigned long long>(S.Identity.duplicates));
      }

      // Visibility also reports the model decision, even without a detection publisher.
      ao::DetectionDecision Decision;
      bool bEvaluable = false;
      if (Detected || (Truth.Visibility && !S.bModelError))
      {
        double Points = std::numeric_limits<double>::quiet_NaN();
        bEvaluable = true;
        switch (Vis.status)
        {
          case ao::VisibilityStatus::Visible:
          case ao::VisibilityStatus::NoReturns:
            // Returns the detector would see: the simulated lidars' returns times the
            // share the real sensing pipeline keeps (driver downsampling, filters).
            Points = Vis.estimated_full_points * S.PointsScale;
            break;
          case ao::VisibilityStatus::NotEvaluated:
            break;  // clairvoyant
          default:
            bEvaluable = S.bUnknownAssumeVisible;  // visibility unknown
            break;
        }
        ao::Rng Rng(ao::ObjectSampleSeed(S.NoiseSeed, Uuid, S.SampleIndex));
        Decision = ao::DecideDetection(
            S.Model, S.Noise, Rng, O.Label, Points, O.DistanceXY, bEvaluable,
            S.bPersistence ? &S.Persistence : nullptr, O.ActorId, Snapshot->SimTime);
        // Outside the detector's output range (base_link frame): never detected.
        if (!S.Model.output_range_base_link.empty())
        {
          const double Dx = O.X - Snapshot->Ego.x;
          const double Dy = O.Y - Snapshot->Ego.y;
          double Bx = 0.0, By = 0.0;
          ao::MapToBody(Snapshot->Ego.yaw, Dx, Dy, Bx, By);
          if (!S.Model.InOutputRange(Bx, By, O.Z - Snapshot->Ego.z))
          {
            Decision.detected = false;
            Decision.probability = 0.0;
            if (S.bPersistence)
            {
              S.Persistence.Record(O.ActorId, Snapshot->SimTime, false);
            }
          }
        }
      }
      if (Detected && Decision.detected)
      {
        cmsg::DetectedObject D;
        D.existence_probability = 1.0f;
        cmsg::ObjectClassification C;
        C.label = O.Label;
        C.probability = 1.0f;
        D.classification.push_back(C);
        SetPose(D.kinematics.pose_with_covariance, O.X + Decision.dx, O.Y + Decision.dy, O.Z, O.Yaw);
        D.kinematics.has_position_covariance = false;
        D.kinematics.orientation_availability = O.Label == ao::UNKNOWN
            ? cmsg::DetectedObjectKinematics::UNAVAILABLE : cmsg::DetectedObjectKinematics::SIGN_UNKNOWN;
        SetTwist(D.kinematics.twist_with_covariance, O);
        D.kinematics.has_twist = O.Kinematics.origin != ao::KinematicsEstimate::Origin::None;
        D.kinematics.has_twist_covariance = false;
        SetShape(D.shape, O);
        Detected->objects.push_back(std::move(D));
      }

      // Ground truth.
      if (S.bGroundTruthVisibleOnly && Vis.status != ao::VisibilityStatus::Visible)
      {
        continue;
      }
      if (Truth.Objects)
      {
        cmsg::TrackedObject T;
        T.object_id.uuid = Uuid;
        T.existence_probability = 1.0f;
        cmsg::ObjectClassification C;
        C.label = O.Label;
        C.probability = 1.0f;
        T.classification.push_back(C);
        SetPose(T.kinematics.pose_with_covariance, O.X, O.Y, O.Z, O.Yaw);
        SetTwist(T.kinematics.twist_with_covariance, O);
        if (O.Kinematics.has_acceleration)
        {
          double Ax = 0.0, Ay = 0.0;
          ao::MapToBody(O.Yaw, O.Kinematics.ax, O.Kinematics.ay, Ax, Ay);
          T.kinematics.acceleration_with_covariance.accel.linear.x = Ax;
          T.kinematics.acceleration_with_covariance.accel.linear.y = Ay;
          T.kinematics.acceleration_with_covariance.accel.linear.z = O.Kinematics.az;
        }
        T.kinematics.orientation_availability = cmsg::TrackedObjectKinematics::AVAILABLE;
        T.kinematics.is_stationary = false;
        SetShape(T.shape, O);
        Truth.Objects->objects.push_back(std::move(T));
      }
      if (Truth.Visibility)
      {
        cmsg::ObjectLidarVisibility V;
        V.object_id.uuid = Uuid;
        V.actor_id = O.ActorId;
        V.status = static_cast<uint8_t>(Vis.status);
        V.source = static_cast<uint8_t>(Vis.source);
        V.observed_points = Vis.observed_points;
        V.ray_sampling_ratio = static_cast<float>(Vis.sampling_ratio);
        V.estimated_full_points = static_cast<float>(Vis.estimated_full_points);
        V.lidars_counted = Vis.captures;
        V.distance_m = static_cast<float>(O.DistanceXY);
        V.detection_evaluated = bEvaluable;
        V.detection_probability = V.detection_evaluated
            ? static_cast<float>(Decision.probability) : std::numeric_limits<float>::quiet_NaN();
        V.detected = Decision.detected;
        Truth.Visibility->objects.push_back(std::move(V));
      }
    }
    if (bRequestSync && S.bRequestSceneSync && Backend != nullptr)
    {
      Backend->RequestSceneSync(World);
    }
    if (Detected)
    {
      S.DetectedQueue.Push(Snapshot->SimTime, std::move(*Detected));
    }
    if (Truth.Objects || Truth.Visibility)
    {
      S.GroundTruthQueue.Push(Snapshot->SimTime, std::move(Truth));
    }
  }

#if defined(WITH_ROS2)
  if (bPublishDetections)
  {
    for (auto &D : S.DetectedQueue.PopReady(Now, S.DetectionDelay))
    {
      ROS2->ProcessAutowareObjects(this, S.Topics, &D, nullptr, nullptr);
    }
  }
  if (bPublishTruth || bPublishVisibility)
  {
    for (auto &GT : S.GroundTruthQueue.PopReady(Now, S.GroundTruthDelay))
    {
      ROS2->ProcessAutowareObjects(this, S.Topics, nullptr,
          GT.Objects ? &*GT.Objects : nullptr, GT.Visibility ? &*GT.Visibility : nullptr);
    }
  }
#endif

  // ---- housekeeping ----
  S.Tracker.Prune([&Alive](uint32 Id) { return Alive.Contains(Id); });
  S.Persistence.Prune([&Alive](uint32 Id) { return Alive.Contains(Id); });
  for (auto It = S.Geometry.CreateIterator(); It; ++It)
  {
    if (!Alive.Contains(It.Key()))
    {
      It.RemoveCurrent();
    }
  }
  if (Now >= S.NextDiagnostics)
  {
    S.NextDiagnostics = Now + 5.0;
    FRGLSceneDiagnostics Diag;
    const bool bDiag = Backend != nullptr && Backend->GetSceneDiagnostics(World, Diag) && Diag.bValid;
    if (bDiag && Diag.SkeletalCandidates > Diag.SkeletalBudget)
    {
      UE_LOG(LogCarla, Warning,
          TEXT("autoware_objects: %d skeletal meshes (vehicles, walkers) exceed the RGL budget rgl.SkeletalMesh.MaxEntities=%d: "
               "the farthest are missing from the LiDAR scene and reported as not_in_scene"),
          Diag.SkeletalCandidates, Diag.SkeletalBudget);
    }
  }
}
