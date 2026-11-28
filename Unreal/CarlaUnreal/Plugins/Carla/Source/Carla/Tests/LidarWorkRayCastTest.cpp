// Copyright (c) 2026 RGL Integration for CARLA.
// Lidar work counters (-lidar-work-counters=1) of the ray_cast lidar: the counts after the drop-off, and the point cloud
// unchanged by the counters. In the Carla module (not CarlaRGL) because ARayCastLidar's header reaches CarlaEngine.h /
// CarlaEpisode.h, whose inline code depends on WITH_ROS2, which only the Carla module defines: a CarlaRGL test that
// includes it would compile those inline functions differently from Carla (an ODR break in a ROS 2 editor build).
// Runs on the game world of EmptyMap (-game -nullrhi); an ARayCastLidar spawned deferred (BeginPlay needs a CARLA episode).

#include "Carla/Sensor/RayCastLidar.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Components/StaticMeshComponent.h"
#if WITH_EDITOR
#include "StaticMeshCompiler.h"
#endif
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS
#include "Carla/Sensor/LidarWorkCounters.h"
#include "Carla/Sensor/LidarDescription.h"

namespace LidarWorkRayCastTests
{
static UWorld* LwRcGameWorld()
{
    for (const FWorldContext& Ctx : GEngine->GetWorldContexts())
        if (Ctx.WorldType == EWorldType::Game || Ctx.WorldType == EWorldType::PIE) return Ctx.World();
    return nullptr;
}

/// The engine cube, returned only after the editor's asynchronous static mesh build is done (the tests run in the
/// editor binary: the first load of an asset in a process leaves it compiling). Cooked builds never compile.
static UStaticMesh* LwRcLoadCube()
{
    UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
#if WITH_EDITOR
    if (Mesh && Mesh->IsCompiling())
    {
        FStaticMeshCompilingManager::Get().FinishCompilation({ Mesh });
    }
#endif
    return Mesh;
}

/// A 4 m Static box 15 m in front of SensorCm. The mesh and the mobility are set while the component is unregistered
/// (a registered Static component refuses SetStaticMesh once the world has begun play).
static AStaticMeshActor* LwRcSpawnBox(UWorld* World, const FVector& SensorCm)
{
    UStaticMesh* Cube = LwRcLoadCube();
    if (!Cube) return nullptr;
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Params.bDeferConstruction = true;
    const FTransform Tf(FRotator::ZeroRotator, SensorCm + FVector(1500.f, 0.f, 0.f), FVector(4.f));
    AStaticMeshActor* Actor = World->SpawnActor<AStaticMeshActor>(AStaticMeshActor::StaticClass(), Tf, Params);
    if (!Actor) return nullptr;
    UStaticMeshComponent* Comp = Actor->GetStaticMeshComponent();
    const bool bWasRegistered = Comp->IsRegistered();
    if (bWasRegistered) Comp->UnregisterComponent();
    Comp->SetMobility(EComponentMobility::Static);
    Comp->SetStaticMesh(Cube);
    if (bWasRegistered) Comp->RegisterComponent();
    Actor->FinishSpawning(Tf);
    return Actor;
}

/// One scan of a deferred-spawned ARayCastLidar (no BeginPlay: it needs a CARLA episode) at SensorCm: drop-off 0.5, fixed
/// seed, 16 channels x 360 points. The counters are switched as asked before the scan; the scan is folded as SendData
/// does. Returns the point cloud; OutCounters / OutLinesAdded tell what the counters saw.
static TArray<float> LwRcScan(UWorld* World, const FVector& SensorCm, bool bCounters, FLidarWorkCounters& OutCounters,
                              int32& OutLinesAdded)
{
    FActorSpawnParameters Params;
    Params.bDeferConstruction = true;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    const FTransform Tf(FRotator::ZeroRotator, SensorCm);
    ARayCastLidar* Lidar = World->SpawnActor<ARayCastLidar>(ARayCastLidar::StaticClass(), Tf, Params);
    if (!Lidar)
    {
        return {};
    }
    Lidar->SetActorTransform(Tf);
    FLidarDescription D;
    D.Channels = 16;
    D.Range = 5000.f;
    D.PointsPerSecond = 16u * 3600u;   // 360 points per channel per 0.1 s
    D.RotationFrequency = 10.f;
    D.UpperFovLimit = 10.f;
    D.LowerFovLimit = -10.f;
    D.HorizontalFov = 360.f;
    D.RandomSeed = 1234;
    D.DropOffGenRate = 0.5f;
    D.NoiseStdDev = 0.f;
    Lidar->Set(D);
    Lidar->SetSavingDataToDisk(true);
    const int32 From = FLidarWorkCounters::LastLines_ForTest().Num();
    Lidar->SetWorkCountersEnabled_ForTest(bCounters);
    Lidar->SimulateLidar(0.1f, /*bLockPhysics=*/true);
    Lidar->FoldWorkCounters();
    OutCounters = Lidar->GetWorkCounters_ForTest();
    OutLinesAdded = FLidarWorkCounters::LastLines_ForTest().Num() - From;
    TArray<float> Cloud = Lidar->GetTestPointCloud();
    Lidar->SetWorkCountersEnabled_ForTest(false);
    Lidar->Destroy();
    return Cloud;
}

// Drop-off 0.5 with a fixed seed: traced + dropped = channels x points, and the counters change no point (they draw no
// random number). Base point: 2 km west, 98 km south, 300 m up (the CarlaRGL scene tests' slot 97, kept for this test).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLidarWorkRayCastCountsAfterDropoffTest, "Carla.LidarWork.RayCastCountsAfterDropoff",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FLidarWorkRayCastCountsAfterDropoffTest::RunTest(const FString& Parameters)
{
    UWorld* World = LwRcGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    const FVector SensorCm(-200000.f, -100000.f * 98.f, 30000.f);
    AStaticMeshActor* Box = LwRcSpawnBox(World, SensorCm);
    if (!TestNotNull(TEXT("box"), Box)) return false;

    FLidarWorkCounters OffCounters, OnCounters;
    int32 OffLines = 0, OnLines = 0;
    const TArray<float> OffCloud = LwRcScan(World, SensorCm, false, OffCounters, OffLines);
    const TArray<float> OnCloud = LwRcScan(World, SensorCm, true, OnCounters, OnLines);
    Box->Destroy();

    TestEqual(TEXT("off: no lidar_work line"), OffLines, 0);
    TestTrue(TEXT("on: the registered line"), OnLines >= 1);
    TestEqual(TEXT("on: one scan"), static_cast<int64>(OnCounters.ScansOk), 1ll);
    const int64 Traced = static_cast<int64>(OnCounters.RaysAttempted);
    const int64 Dropped = static_cast<int64>(OnCounters.RaysDropped);
    AddInfo(FString::Printf(TEXT("traced=%lld dropped=%lld points_off=%d points_on=%d"), Traced, Dropped, OffCloud.Num() / 4,
                            OnCloud.Num() / 4));
    TestEqual(TEXT("traced + dropped = 16 x 360"), Traced + Dropped, 16ll * 360ll);
    TestTrue(TEXT("the drop-off dropped some and kept some"), Traced > 0 && Dropped > 0);
    TestEqual(TEXT("rays_per_scan_last = traced"), static_cast<int64>(OnCounters.RaysPerScanLast), Traced);
    TestTrue(TEXT("the box is hit"), OffCloud.Num() > 0);
    if (TestEqual(TEXT("same number of points on / off"), OnCloud.Num(), OffCloud.Num()))
    {
        int32 Diffs = 0;
        for (int32 i = 0; i < OnCloud.Num(); ++i)
        {
            Diffs += (OnCloud[i] != OffCloud[i]) ? 1 : 0;
        }
        TestEqual(TEXT("same points on / off (coordinates and intensity)"), Diffs, 0);
    }
    return true;
}
}   // namespace LidarWorkRayCastTests
#endif
