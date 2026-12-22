// This work is licensed under the terms of the MIT license.
#include "Carla/Sensor/ExternalSensor.h"
#include "Carla/Game/CarlaEpisode.h"

AExternalSensor::AExternalSensor(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
}

void AExternalSensor::PostPhysTick(UWorld*, ELevelTick, float)
{
#if CARLA_HAS_SENSOR_PROVIDERS
  if (ExternalSession)
  {
    // Attachment can change after spawn. Skip intermediate sensor-kit actors.
    AActor* Carrier = nullptr;
    for (AActor* Parent = GetAttachParentActor(); Parent; Parent = Parent->GetAttachParentActor())
    {
      Carrier = Parent;
    }
    ExternalSession->Update(Carrier, GetActorTransform(), GetEpisode().GetElapsedGameTime());
  }
#endif
}

void AExternalSensor::EndPlay(EEndPlayReason::Type Reason)
{
  ExternalSession.Reset();
  Super::EndPlay(Reason);
}
