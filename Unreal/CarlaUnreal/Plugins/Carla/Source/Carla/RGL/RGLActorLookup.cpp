// tier4: see RGLActorLookup.h
#include "Carla/RGL/RGLActorLookup.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Actor/CarlaActor.h"

namespace RGLActorLookup
{
    bool FindActorId(const UWorld* World, const AActor* Actor, uint32& OutId)
    {
        OutId = 0;
        UCarlaEpisode* Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
        if (!Episode || !Actor) return false;
        const FCarlaActor* CarlaActor = Episode->GetActorRegistry().FindCarlaActor(Actor);
        if (!CarlaActor) return false;
        OutId = CarlaActor->GetActorId();
        return true;
    }

    int32 RegistryNum(const UWorld* World)
    {
        UCarlaEpisode* Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
        return Episode ? Episode->GetActorRegistry().Num() : -1;
    }

    void GetRegisteredActors(const UWorld* World, TArray<AActor*>& Out)
    {
        Out.Reset();
        UCarlaEpisode* Episode = World ? UCarlaStatics::GetCurrentEpisode(World) : nullptr;
        if (!Episode) return;
        for (const auto& Pair : Episode->GetActorRegistry())
        {
            const FCarlaActor* CarlaActor = Pair.Value.Get();
            AActor* Actor = CarlaActor ? const_cast<AActor*>(CarlaActor->GetActor()) : nullptr;
            if (IsValid(Actor)) Out.Add(Actor);
        }
    }
}
