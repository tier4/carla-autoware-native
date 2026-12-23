// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "SensorManager.h"
#include "Carla/Sensor/CarlaLidarSubsystem.h"
#include "Carla/Sensor/ExternalSensor.h"
#include "Engine/World.h"
#include "Sensor.h"
#include "Carla/Sensor/ImageUtil.h"

void FSensorManager::RegisterSensor(ASensor* Sensor)
{
  SensorList.Emplace(Sensor);
}

void FSensorManager::DeRegisterSensor(ASensor* Sensor)
{
  SensorList.Remove(Sensor);
}

void FSensorManager::BeginExternalFrame()
{
  // A world change may have cancelled the previous frame.
  PendingEvents.Reset();
  bAwaitingFrameTime = true;
}

void FSensorManager::DispatchAfterPhysics(TUniqueFunction<void()>&& Event)
{
  if (bAwaitingFrameTime)
  {
    PendingEvents.Add(MoveTemp(Event));
  }
  else
  {
    Event();
  }
}

void FSensorManager::PrepareExternalFrame(UWorld* World, double FrameSeconds)
{
  if (auto* Lidars = World->GetSubsystem<UCarlaLidarSubsystem>())
  {
    Lidars->PrepareExternalFrame(FrameSeconds);
  }
  bAwaitingFrameTime = false;
  for (ASensor* Sensor : SensorList)
  {
    Sensor->PrepareObservation(FrameSeconds);
  }
  for (auto& Event : PendingEvents)
  {
    Event();
  }
  PendingEvents.Reset();
}

void FSensorManager::FlushExternalSensors()
{
  for (ASensor* Sensor : SensorList)
  {
    if (auto* External = Cast<AExternalSensor>(Sensor))
    {
      External->Flush();
    }
  }
}

void FSensorManager::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaSeconds)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(FSensorManager::PostPhysTick);

  UCarlaLidarSubsystem* LidarSubsystem = World ? World->GetSubsystem<UCarlaLidarSubsystem>() : nullptr;
  if (LidarSubsystem != nullptr) 
  {
    LidarSubsystem->StartLidarSimulations(World, DeltaSeconds);
  }

  for (ASensor * Sensor : SensorList) 
  {
    Sensor->PostPhysTickInternal(World, TickType, DeltaSeconds);
  }
  // Every camera above only recorded its GPU copy; synchronize the GPU once
  // and deliver the whole batch (one pipeline drain per tick instead of one
  // per camera).
  ImageUtil::FlushBatchedReadbacks();

  if (LidarSubsystem != nullptr) 
  {
    LidarSubsystem->FinishLidarSimulations(World, DeltaSeconds);
  }
}
