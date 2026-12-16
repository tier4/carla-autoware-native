// tier4: CARLA actor registry lookups for the RGL backend (object-level returns). The CarlaRGL module tags RGL entities
// with the CARLA actor they belong to; these functions keep the registry's headers (and their module dependencies)
// out of that module.
#pragma once

#include "CoreMinimal.h"

class AActor;
class UWorld;

namespace RGLActorLookup
{
    /// The id of Actor in the actor registry of World's current CARLA episode; false if Actor is not registered (or
    /// there is no episode).
    CARLA_API bool FindActorId(const UWorld* World, const AActor* Actor, uint32& OutId);
    /// Actors registered in World's current episode (-1 without an episode).
    CARLA_API int32 RegistryNum(const UWorld* World);
    /// The registered actors (those with a live AActor) of World's current episode.
    CARLA_API void GetRegisteredActors(const UWorld* World, TArray<AActor*>& Out);
}
