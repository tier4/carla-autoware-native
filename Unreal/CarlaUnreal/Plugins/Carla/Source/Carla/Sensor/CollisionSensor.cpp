// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/CollisionSensor.h"
#include "Carla.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaEngine.h"
#include "Carla/Game/CarlaGameInstance.h"
#include "Carla/Game/CarlaGameModeBase.h"

ACollisionSensor::ACollisionSensor(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = false;
}

FActorDefinition ACollisionSensor::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeGenericSensorDefinition(
    TEXT("other"),
    TEXT("collision"));
}

void ACollisionSensor::SetOwner(AActor* NewOwner)
{
  Super::SetOwner(NewOwner);

  /// @todo Deregister previous owner if there was one.

  if (NewOwner != nullptr)
  {
    NewOwner->OnActorHit.AddDynamic(this, &ACollisionSensor::OnCollisionEvent);
  }
}

void ACollisionSensor::OnCollisionEvent(
  AActor* Actor,
  AActor* OtherActor,
  FVector NormalImpulse,
  const FHitResult& Hit)
{
  if (Actor == nullptr || OtherActor == nullptr)
  {
    return;
  }

  uint64_t CurrentFrame = FCarlaEngine::GetFrameCounter();

  // remove all items from previous frames
  CollisionRegistry.erase(
    std::remove_if(
      CollisionRegistry.begin(),
      CollisionRegistry.end(),
      [CurrentFrame](std::tuple<uint64_t, AActor*, AActor*> Item)
      {
        return std::get<0>(Item) < CurrentFrame;
      }),
    CollisionRegistry.end());

  // check if this collision has been procesed already in this frame
  for (auto& Collision : CollisionRegistry)
  {
    if (std::get<0>(Collision) == CurrentFrame &&
      std::get<1>(Collision) == Actor &&
      std::get<2>(Collision) == OtherActor)
    {
      return;
    }
  }

  const auto& CurrentEpisode = GetEpisode();
  constexpr float TO_METERS = 1e-2;
  NormalImpulse *= TO_METERS;
  const carla::geom::Vector3D Impulse(
      static_cast<float>(NormalImpulse.X),
      static_cast<float>(NormalImpulse.Y),
      static_cast<float>(NormalImpulse.Z));

  // Snapshot the participants, transform and frame at the hit. The primary
  // has already advanced its frame counter, but physics has not handed off
  // that frame's time yet. Both output paths must wait for the same stamp.
  const AActor* Parent = GetAttachParentActor();
  const FTransform Relative = Parent
      ? GetActorTransform().GetRelativeTransform(Parent->GetActorTransform())
      : GetActorTransform();
  auto Publish = [Weak = TWeakObjectPtr<ACollisionSensor>(this),
      Data = GetDataStream(*this), First = CurrentEpisode.SerializeActor(Actor),
      Second = CurrentEpisode.SerializeActor(OtherActor), Impulse, Relative,
      OtherId = OtherActor->GetUniqueID()]() mutable
  {
    auto* Self = Weak.Get();
    if (!Self) return;
    if (Self->GetEpisode().HasExternalTime())
    {
      Data.SetTimestamp(Self->GetEpisode().GetElapsedGameTime());
    }
    Data.SerializeAndSend(*Self, First, Second, Impulse);
#if defined(WITH_ROS2)
    auto ROS2 = carla::ros2::ROS2::GetInstance();
    if (ROS2->IsEnabled())
    {
      auto StreamId = carla::streaming::detail::token_type(Self->GetToken()).get_stream_id();
      ROS2->ProcessDataFromCollisionSensor(0, StreamId, Relative, OtherId, Impulse, Self);
    }
#endif
  };
  if (CurrentEpisode.HasExternalTime())
  {
    auto* Active = UCarlaStatics::GetCurrentEpisode(GetWorld());
    if (Active == &CurrentEpisode)
    {
      Active->GetSensorManager().DispatchAfterPhysics(MoveTemp(Publish));
    }
  }
  else
  {
    Publish();
  }

  if (CurrentEpisode.GetRecorder()->IsEnabled())
  {
    CurrentEpisode.GetRecorder()->AddCollision(Actor, OtherActor);
  }
  CollisionRegistry.emplace_back(CurrentFrame, Actor, OtherActor);
}
