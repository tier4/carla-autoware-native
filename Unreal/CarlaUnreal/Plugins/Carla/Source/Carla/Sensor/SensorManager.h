// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

class ASensor;

class FSensorManager
{

public:

  void RegisterSensor(ASensor* Sensor);

  void DeRegisterSensor(ASensor* Sensor);

  void BeginExternalFrame();
  void PrepareExternalFrame(UWorld* World, double FrameSeconds);

  // Wait for external sensors that still compute earlier frames.
  void FlushExternalSensors();

  // Game-thread events raised between the frame counter and clock updates.
  void DispatchAfterPhysics(TUniqueFunction<void()>&& Event);

  void PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaSeconds);

private:

  TArray<ASensor*> SensorList;
  bool bAwaitingFrameTime = false;
  TArray<TUniqueFunction<void()>> PendingEvents;

};
