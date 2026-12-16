// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "Carla/Sensor/Sensor.h"

#include "Carla/Actor/ActorDefinition.h"
#include "Carla/Actor/ActorDescription.h"

#include "AutowareObjectsSensor.generated.h"

class ACarlaWheeledVehicle;
struct FAutowareObjectsSensorState;

/// tier4: object ground truth and simulated object detection for Autoware
/// ("sensor.other.autoware_objects"). Attach it to the Autoware ego at
/// base_link. At a fixed sample period it publishes, in the Autoware map frame:
///   - /perception/object_recognition/ground_truth/objects (TrackedObjects): every
///     vehicle and walker in range, with a stable UUID, an annotation-style
///     oriented box (yaw only, as the TIER IV 3D annotation spec v4.2),
///     velocity and class;
///   - .../ground_truth/object_visibility (carla_autoware_msgs/ObjectLidarVisibilityArray):
///     the LiDAR returns each object got from the RGL lidars on the ego (exact
///     counts from full-resolution lidars, estimates from visibility-only ones);
///   - /perception/object_recognition/detection/objects (DetectedObjects, off by
///     default): the objects a detection model decides were detected, with
///     scenario_simulator_v2-style noise, misses and delay.
/// The ground truth never goes through the detection model or its noise.
/// The sensor sends nothing to CARLA clients (no data stream).
UCLASS()
class CARLA_API AAutowareObjectsSensor : public ASensor
{
  GENERATED_BODY()

public:

  explicit AAutowareObjectsSensor(const FObjectInitializer &ObjectInitializer);

  static FActorDefinition GetSensorDefinition();

  void Set(const FActorDescription &ActorDescription) override;

  void PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaSeconds) override;

protected:

  void BeginPlay() override;

  void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:

  /// The vehicle this sensor is attached to (through any number of actors).
  ACarlaWheeledVehicle *FindEgo() const;

  TSharedPtr<FAutowareObjectsSensorState> State;
};
