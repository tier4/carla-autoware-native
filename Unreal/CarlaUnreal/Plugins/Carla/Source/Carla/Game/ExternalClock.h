// This work is licensed under the terms of the MIT license.
#pragma once

#if __has_include("ISimulationClockProvider.h")
#define CARLA_HAS_EXTERNAL_CLOCK 1
#include "ISimulationClockProvider.h"
#include "Features/IModularFeatures.h"

// The game thread samples the provider at the synchronized frame boundary.
class FExternalSimulationClock
{
  using FReader = TSharedPtr<const ISimulationTimeSource, ESPMode::ThreadSafe>;
  FReader Source;
public:
  explicit FExternalSimulationClock(FReader InSource) : Source(MoveTemp(InSource))
  {
#if defined(WITH_ROS2)
    carla::ros2::ROS2::GetInstance()->SetExternalClock(true);
#endif
  }

  ~FExternalSimulationClock()
  {
#if defined(WITH_ROS2)
    carla::ros2::ROS2::GetInstance()->SetExternalClock(false);
#endif
  }

  double FrameSeconds() const { return double(Source->FrameNs()) * 1.e-9; }

  static TSharedPtr<FExternalSimulationClock> Open(UWorld& World)
  {
    for (auto* Provider : IModularFeatures::Get().GetModularFeatureImplementations<ISimulationClockProvider>(
        ISimulationClockProvider::FeatureName()))
    {
      if (auto Reader = Provider->Acquire(World))
        return MakeShared<FExternalSimulationClock>(MoveTemp(Reader));
    }
    return {};
  }
};
#else
#define CARLA_HAS_EXTERNAL_CLOCK 0
#endif
