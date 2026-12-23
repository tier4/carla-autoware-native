// This work is licensed under the terms of the MIT license.
#include "Carla/Sensor/ExternalSensor.h"
#include "Carla/Game/CarlaEpisode.h"
#if __has_include("ISimulationClockProvider.h")
#include "ISimulationClockProvider.h"
#endif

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
#if __has_include("ISimulationSensorTimestamp.h")
    if (GetEpisode().GetStampClock())
    {
      const auto Stamp = GetEpisode().GetWallFrameNs();
      if (!Stamp.IsSet()) return;
      ExternalSession->SetOutputTimestamp({FMath::RoundToInt64(GetEpisode().GetElapsedGameTime() * 1.e9),
                                           Stamp.GetValue()});
    }
#endif
    ExternalSession->Update(Carrier, GetActorTransform(), GetEpisode().GetElapsedGameTime());
  }
#endif
}

void AExternalSensor::Flush()
{
#ifdef SIMULATION_CLOCK_HAS_STEPPING
  if (ExternalSession)
  {
    ExternalSession->Flush();
  }
#endif
}

void AExternalSensor::EndPlay(EEndPlayReason::Type Reason)
{
  ExternalSession.Reset();
  Super::EndPlay(Reason);
}
