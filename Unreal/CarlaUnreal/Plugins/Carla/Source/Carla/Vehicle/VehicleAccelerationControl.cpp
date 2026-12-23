// Copyright (c) 2026 TIER IV, Inc.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// TODO: Add gear-aware input (e.g. allow reverse when in reverse gear, keep forward-only in drive).

#include "VehicleAccelerationControl.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "PBDRigidsSolver.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

UVehicleAccelerationControl::UVehicleAccelerationControl()
{
  PrimaryComponentTick.bCanEverTick = true;
}

void UVehicleAccelerationControl::BeginPlay()
{
  Super::BeginPlay();

  SetComponentTickEnabled(false);
  // Run after physics so our velocity override is applied after the vehicle simulation
  SetTickGroup(ETickingGroup::TG_PostPhysics);

  OwnerVehicle = GetOwner();
  ACarlaWheeledVehicle* CarlaVehicle = Cast<ACarlaWheeledVehicle>(OwnerVehicle);
  if (CarlaVehicle && CarlaVehicle->GetMesh())
  {
    PrimitiveComponent = Cast<UPrimitiveComponent>(CarlaVehicle->GetMesh());
  }
  if (PrimitiveComponent == nullptr)
  {
    PrimitiveComponent = Cast<UPrimitiveComponent>(OwnerVehicle->GetRootComponent());
  }
  ControlledForwardSpeed = 0.f;
}

void UVehicleAccelerationControl::Activate(bool bReset)
{
  Super::Activate(bReset);

  TargetAcceleration = FVector();
  FilteredTargetAcceleration = FVector();
  AppliedAcceleration = FVector();
  SetComponentTickEnabled(true);
}

void UVehicleAccelerationControl::Activate(FVector Acceleration, bool bReset)
{
  Super::Activate(bReset);

  TargetAcceleration = Acceleration;
  FilteredTargetAcceleration = Acceleration;
  AppliedAcceleration = Acceleration;
  if (PrimitiveComponent != nullptr)
  {
    const FVector Vel = PrimitiveComponent->GetPhysicsLinearVelocity();
    const FVector Forward = OwnerVehicle->GetActorTransform().TransformVectorNoScale(FVector(1, 0, 0));
    const FVector ForwardDir = Forward.GetSafeNormal();
    ControlledForwardSpeed = FVector::DotProduct(Vel, ForwardDir);
  }
  else
  {
    ControlledForwardSpeed = 0.f;
  }
  SetComponentTickEnabled(true);
}

void UVehicleAccelerationControl::SetTargetAcceleration(const FVector& Acceleration)
{
  TargetAcceleration = Acceleration;
  // Do not reset AppliedAcceleration or ControlledForwardSpeed here; the jerk limit
  // moves AppliedAcceleration towards the (possibly filtered) target over time.
}

void UVehicleAccelerationControl::SetJerkLimit(float InJerkLimitPosCmps3, float InJerkLimitNegCmps3)
{
  JerkLimitPosCmps3 = InJerkLimitPosCmps3;
  JerkLimitNegCmps3 = InJerkLimitNegCmps3;
}

void UVehicleAccelerationControl::Deactivate()
{
  SetComponentTickEnabled(false);
  Super::Deactivate();
}

void UVehicleAccelerationControl::TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction *ThisTickFunction)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(UVehicleAccelerationControl::TickComponent);
  if (PrimitiveComponent == nullptr)
  {
    return;
  }
  PrimitiveComponent->WakeRigidBody(NAME_None);

  const FTransform Transf = OwnerVehicle->GetActorTransform();
  const FVector ForwardDir = Transf.TransformVectorNoScale(FVector(1, 0, 0)).GetSafeNormal();
  // tier4: optional first-order lag (exponential smoothing) on the target, in
  // vehicle-local space: alpha = 1 - exp(-dt/tau).
  FVector CommandAcceleration = TargetAcceleration;
  if (DeltaTime > 0.0f && TargetLagTauS > 0.0f)
  {
    const float Alpha = 1.0f - FMath::Exp(-DeltaTime / TargetLagTauS);
    FilteredTargetAcceleration += Alpha * (TargetAcceleration - FilteredTargetAcceleration);
    CommandAcceleration = FilteredTargetAcceleration;
  }
  else
  {
    FilteredTargetAcceleration = TargetAcceleration;
  }

  // tier4: optional jerk limit (rate limit on the acceleration command) in vehicle-local space.
  if (DeltaTime > 0.0f && (JerkLimitPosCmps3 > 0.0f || JerkLimitNegCmps3 > 0.0f))
  {
    const FVector Diff = CommandAcceleration - AppliedAcceleration;
    const float MaxInc = (JerkLimitPosCmps3 > 0.0f) ? (JerkLimitPosCmps3 * DeltaTime) : TNumericLimits<float>::Max();
    const float MaxDec = (JerkLimitNegCmps3 > 0.0f) ? (JerkLimitNegCmps3 * DeltaTime) : TNumericLimits<float>::Max();
    AppliedAcceleration.X += FMath::Clamp(Diff.X, -MaxDec, MaxInc);
    AppliedAcceleration.Y += FMath::Clamp(Diff.Y, -MaxDec, MaxInc);
    AppliedAcceleration.Z += FMath::Clamp(Diff.Z, -MaxDec, MaxInc);
  }
  else
  {
    AppliedAcceleration = CommandAcceleration;
  }

  const FVector WorldAcceleration = Transf.TransformVector(AppliedAcceleration);
  const float ForwardAccel = FVector::DotProduct(WorldAcceleration, ForwardDir);

  // Integrate only forward speed; preserve lateral velocity from physics so tires can generate cornering force
  ControlledForwardSpeed += ForwardAccel * DeltaTime;
  // Clamp to non-negative so we never go into reverse
  // TODO: Add gear-aware input (e.g. allow reverse when in reverse gear, keep forward-only in drive).
  ControlledForwardSpeed = FMath::Max(0.f, ControlledForwardSpeed);

  // Preserve the original game-thread update unless this episode actually
  // acquired an independent physics clock.
  const UCarlaEpisode* Episode = UCarlaStatics::GetCurrentEpisode(GetWorld());
  if (Episode == nullptr || !Episode->HasExternalTime())
  {
    const FVector CurrentVel = PrimitiveComponent->GetPhysicsLinearVelocity();
    const FVector LateralVel = CurrentVel - FVector::DotProduct(CurrentVel, ForwardDir) * ForwardDir;
    const FVector NewVel = (ControlledForwardSpeed * ForwardDir) + LateralVel;

    PrimitiveComponent->SetPhysicsLinearVelocity(NewVel, false, "None");
    return;
  }

  // Replace only the forward speed, on the physics thread. A physics clock that runs
  // independently of the game tick is ahead of the velocity read here: writing that
  // whole vector back would undo the lateral motion the tires produced since then, and
  // the vehicle would run straight on in a turn.
  FBodyInstance* Body = PrimitiveComponent->GetBodyInstance();
  Chaos::FSingleParticlePhysicsProxy* Proxy = Body ? Body->GetPhysicsActor() : nullptr;
  Chaos::FPhysicsSolverBase* Solver = Proxy ? Proxy->GetSolverBase() : nullptr;
  if (Solver == nullptr)
  {
    return;
  }
  const FVector LocalForward = Proxy->GetGameThreadAPI().R().UnrotateVector(ForwardDir);
  const float Speed = ControlledForwardSpeed;
  Solver->EnqueueCommandImmediate([Proxy, LocalForward, Speed]()
  {
    if (Chaos::FRigidBodyHandle_Internal* Rigid = Proxy->GetPhysicsThreadAPI())
    {
      const FVector Direction = Rigid->R().RotateVector(LocalForward);
      const FVector Velocity = Rigid->V();
      Rigid->SetV(Velocity + (Speed - FVector::DotProduct(Velocity, Direction)) * Direction);
    }
  });
}
