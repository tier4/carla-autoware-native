// This work is licensed under the terms of the MIT license.
#pragma once

#include "Carla/Sensor/Sensor.h"
// Optional engine extension. A standard build has no provider dependency.
#if __has_include("ISimulationSensorProvider.h")
#define CARLA_HAS_SENSOR_PROVIDERS 1
#include "ISimulationSensorProvider.h"
#include "Features/IModularFeatures.h"

namespace ExternalSensors
{
  inline TArray<ISimulationSensorProvider*> Providers()
  {
    check(IsInGameThread());
    return IModularFeatures::Get().GetModularFeatureImplementations<ISimulationSensorProvider>(
        ISimulationSensorProvider::FeatureName());
  }
}
#else
#define CARLA_HAS_SENSOR_PROVIDERS 0
#endif

#include "ExternalSensor.generated.h"

/// Provider-owned output. The template contributes attributes only.
UCLASS()
class CARLA_API AExternalSensor : public ASensor
{
  GENERATED_BODY()
  friend class ASensorFactory;
  TSharedPtr<class ISimulationSensorSession> ExternalSession;
  void EndPlay(EEndPlayReason::Type Reason) override;

public:
  explicit AExternalSensor(const FObjectInitializer& ObjectInitializer);
  void PostPhysTick(UWorld* World, ELevelTick TickType, float DeltaSeconds) override;
  void Flush();
};
