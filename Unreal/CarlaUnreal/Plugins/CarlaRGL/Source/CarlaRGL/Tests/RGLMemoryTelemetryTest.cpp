// Copyright (c) 2026 RGL Integration for CARLA.
// Memory telemetry (rgl.Telemetry.Memory / -rgl-memory-telemetry=1): the rgl_memory lines of FRGLSceneManager, on the
// game world of EmptyMap (uploads need the GPU, like the other scene tests). Most tests start from a fresh scene manager
// (DestroyInstance) with the telemetry on, so that every mesh of the scene was uploaded while it was on (its geometry is
// known); values are still compared as differences between two lines around each step.

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/SkeletalMesh.h"
#include "GameFramework/Pawn.h"
#include "Components/StaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "HAL/IConsoleManager.h"
#include "UObject/StrongObjectPtr.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_RGL)
#include "../RGLSceneManager.h"
#include "RGLSceneTestUtil.h"

namespace RGLMemoryTelemetryTests
{
using namespace RGLSceneTestUtil;

static const TCHAR* kMemWalkerSK = TEXT("/Game/Carla/Static/Pedestrian/EuroG02_G2/SK_EuroG02_A_G2.SK_EuroG02_A_G2");

/// The telemetry switch for one test (restored when the test leaves).
struct FMemTelemetryScope
{
    bool bOld;
    explicit FMemTelemetryScope(bool bOn) : bOld(FRGLSceneManager::IsMemoryTelemetryEnabled())
    {
        FRGLSceneManager::SetMemoryTelemetry_ForTest(bOn);
    }
    ~FMemTelemetryScope() { FRGLSceneManager::SetMemoryTelemetry_ForTest(bOld); }
};

/// The value of Key in a key=value line (false = no such key).
static bool MemValue(const FString& Line, const TCHAR* Key, FString& Out)
{
    const FString Needle = FString(Key) + TEXT("=");
    TArray<FString> Tokens;
    Line.ParseIntoArrayWS(Tokens);
    for (const FString& Token : Tokens)
    {
        if (Token.StartsWith(Needle, ESearchCase::CaseSensitive))
        {
            Out = Token.Mid(Needle.Len());
            return true;
        }
    }
    return false;
}

/// The number of Key; a missing key or a value that is not a number is a test error (and -1).
static int64 MemNum(FAutomationTestBase& Test, const FString& Line, const TCHAR* Key)
{
    FString V;
    if (!MemValue(Line, Key, V))
    {
        Test.AddError(FString::Printf(TEXT("key %s missing in: %s"), Key, *Line.Left(200)));
        return -1;
    }
    if (!V.IsNumeric())
    {
        Test.AddError(FString::Printf(TEXT("key %s is not a number: %s"), Key, *V));
        return -1;
    }
    return FCString::Atoi64(*V);
}

static FString MemStr(const FString& Line, const TCHAR* Key)
{
    FString V;
    return MemValue(Line, Key, V) ? V : FString(TEXT("<missing>"));
}

/// The newest rgl_memory line of Phase printed by SM (empty = none).
static FString LastMemLine(const FRGLSceneManager& SM, const TCHAR* Phase)
{
    const FString Prefix = FString::Printf(TEXT("rgl_memory phase=%s "), Phase);
    for (int32 i = SM.MemoryLines_ForTest.Num() - 1; i >= 0; --i)
    {
        if (SM.MemoryLines_ForTest[i].StartsWith(Prefix, ESearchCase::CaseSensitive))
        {
            return SM.MemoryLines_ForTest[i];
        }
    }
    return FString();
}

static int32 CountMemLines(const FRGLSceneManager& SM, const TCHAR* Prefix, int32 From)
{
    int32 N = 0;
    for (int32 i = FMath::Max(0, From); i < SM.MemoryLines_ForTest.Num(); ++i)
    {
        N += SM.MemoryLines_ForTest[i].StartsWith(Prefix, ESearchCase::CaseSensitive) ? 1 : 0;
    }
    return N;
}

/// The sync interval of the memory tests: rgl.Scene.SyncIntervalSeconds' floor (SceneSyncIntervalSeconds clamps anything
/// below 0.1 s up to 0.1 s), and the step SyncAndEmit takes after the fixture's sync, twice the interval so that the
/// time trigger (sim time since the last sync >= interval) holds without depending on float rounding.
static constexpr float kMemSyncIntervalS = 0.1f;
static constexpr double kMemUpdateStepS = 0.2;

/// One UpdateStep (the production path) at T, at least kMemSyncIntervalS after the last sync: its time
/// trigger syncs and UpdateStep itself prints the post_sync line. Checks that exactly one sync ran and exactly one
/// post_sync line was printed by it (without the production emit after the sync, this is RED), and returns the line.
static FString UpdateAndTakePostSync(FAutomationTestBase& Test, FRGLSceneManager& SM, UWorld* World, double T)
{
    SetCVar(TEXT("rgl.Scene.SyncClock"), 1);                        // simulation-time clock (callers guard both CVars)
    SetFloatCVar(TEXT("rgl.Scene.SyncIntervalSeconds"), kMemSyncIntervalS);   // the floor (0.01 was clamped to 0.1)
    const int32 Syncs0 = SM.SyncCount_ForTest;
    const int32 Lines0 = SM.MemoryLines_ForTest.Num();
    SM.Update_ForTest(World, T);
    Test.TestEqual(TEXT("UpdateStep synced once"), SM.SyncCount_ForTest - Syncs0, 1);
    Test.TestEqual(TEXT("UpdateStep printed one post_sync line (the production emit)"),
                   CountMemLines(SM, TEXT("rgl_memory phase=post_sync "), Lines0), 1);
    Test.TestEqual(TEXT("UpdateStep printed no other rgl_memory line"), SM.MemoryLines_ForTest.Num() - Lines0, 1);
    return LastMemLine(SM, TEXT("post_sync"));
}

/// The fixture's sync (every create, the World Partition queue and the ISM re-evaluation drained in full, as the
/// existing scene tests do), then one UpdateStep a step later (UpdateAndTakePostSync): the second sync finds nothing new,
/// so the post_sync line UpdateStep prints is the state after the first. The fixture's CVar guards restore the clock and
/// the interval.
static FString SyncAndEmit(FAutomationTestBase& Test, FAuditFixture& F)
{
    F.Sync();
    F.T += kMemUpdateStepS;
    F.Refresh();
    return UpdateAndTakePostSync(Test, F.SM, F.World, F.T);
}

/// B = 12 V + 12 T of a static mesh recorded by the telemetry (0 = nothing recorded: a test error).
static int64 MeshBytes(FAutomationTestBase& Test, const FRGLSceneManager& SM, const UStaticMesh* Mesh, const TCHAR* What)
{
    int32 V = 0, T = 0;
    if (!Test.TestTrue(FString::Printf(TEXT("%s: geometry recorded"), What), SM.GetStaticMeshGeom_ForTest(Mesh, V, T)))
    {
        return 0;
    }
    Test.TestTrue(FString::Printf(TEXT("%s: V > 0 and T > 0 (%d, %d)"), What, V, T), V > 0 && T > 0);
    return 12ll * V + 12ll * T;
}

/// Key of the line After minus the same key of Before.
static int64 MemDiff(FAutomationTestBase& Test, const FString& Before, const FString& After, const TCHAR* Key)
{
    return MemNum(Test, After, Key) - MemNum(Test, Before, Key);
}

static USkeletalMeshComponent* SpawnMemPawn(UWorld* World, USkeletalMesh* Mesh, const FVector& Loc, APawn*& OutPawn)
{
    OutPawn = World->SpawnActor<APawn>(APawn::StaticClass(), FTransform::Identity);
    USkeletalMeshComponent* Comp = NewObject<USkeletalMeshComponent>(OutPawn);
    OutPawn->SetRootComponent(Comp);
    Comp->SetSkeletalMeshAsset(Mesh);
    Comp->RegisterComponent();
    OutPawn->SetActorLocation(Loc);
    Comp->RefreshBoneTransforms();
    return Comp;
}

// ============================================================================
// Static scene
// ============================================================================

// Two Static entities on one mesh: the unique volume counts the mesh once, the reference-expanded volume twice.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetrySharedMeshCountOnceTest, "CarlaRGL.MemoryTelemetry.SharedMeshCountOnce",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetrySharedMeshCountOnceTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);   // every mesh of this manager is uploaded with the telemetry on
    TStrongObjectPtr<UStaticMesh> Mesh(NewTransientBoxMesh(TEXT("RGLMemShared"), 100.f));
    const FVector Base = BaseFor(85);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0085), Base, 20000.0);
    const FString L0 = SyncAndEmit(*this, F);
    if (!TestFalse(TEXT("a post_sync line before the spawn"), L0.IsEmpty())) return false;

    F.Keep(SpawnMeshActor(World, Mesh.Get(), Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static));
    F.Keep(SpawnMeshActor(World, Mesh.Get(), Base + FVector(-1000.f, 0.f, 0.f), EComponentMobility::Static));
    const FString L1 = SyncAndEmit(*this, F);   // checks one post_sync line per UpdateStep sync
    AddInfo(L1);

    const int64 B = MeshBytes(*this, F.SM, Mesh.Get(), TEXT("shared mesh"));
    TestEqual(TEXT("entities_regular +2"), MemDiff(*this, L0, L1, TEXT("entities_regular")), 2ll);
    TestEqual(TEXT("unique_bytes = B (the mesh once)"), MemDiff(*this, L0, L1, TEXT("unique_bytes")), B);
    TestEqual(TEXT("ref_expanded_bytes = 2 B"), MemDiff(*this, L0, L1, TEXT("ref_expanded_bytes")), 2 * B);
    TestEqual(TEXT("static_exclusive_bytes = B"), MemDiff(*this, L0, L1, TEXT("static_exclusive_bytes")), B);
    TestEqual(TEXT("bytes_complete=1"), MemNum(*this, L1, TEXT("bytes_complete")), 1ll);
    return true;
}

// One ISM component with three instances: three entities of one component, the mesh's bytes once.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryIsmEntitiesNotComponentsTest, "CarlaRGL.MemoryTelemetry.IsmEntitiesNotComponents",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryIsmEntitiesNotComponentsTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    const FVector Base = BaseFor(86);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0086), Base, 20100.0);
    const FString L0 = SyncAndEmit(*this, F);

    AActor* Owner = nullptr;
    UInstancedStaticMeshComponent* Ism = SpawnIsm(World, Cube, Base + FVector(1500.f, 0.f, 0.f),
        { FVector(0.f, 0.f, 0.f), FVector(0.f, 400.f, 0.f), FVector(0.f, -400.f, 0.f) }, Owner);
    F.Keep(Owner);
    if (!TestNotNull(TEXT("ISM"), Ism)) return false;
    const FString L1 = SyncAndEmit(*this, F);
    AddInfo(L1);
    TestEqual(TEXT("the group has 3 entities"), F.SM.GetIsmEntityCount_ForTest(Ism), 3);

    const int64 B = MeshBytes(*this, F.SM, Cube, TEXT("cube"));
    TestEqual(TEXT("ism_components +1"), MemDiff(*this, L0, L1, TEXT("ism_components")), 1ll);
    TestEqual(TEXT("ism_instances +3"), MemDiff(*this, L0, L1, TEXT("ism_instances")), 3ll);
    TestEqual(TEXT("ism_exclusive_bytes = B (once)"), MemDiff(*this, L0, L1, TEXT("ism_exclusive_bytes")), B);
    TestEqual(TEXT("unique_bytes = B (once)"), MemDiff(*this, L0, L1, TEXT("unique_bytes")), B);
    TestEqual(TEXT("ref_expanded_bytes = 3 B"), MemDiff(*this, L0, L1, TEXT("ref_expanded_bytes")), 3 * B);
    return true;
}

// Static and Movable entities on one mesh: the mesh is cross-mobility shared, in neither exclusive bucket. A mesh used
// by a regular entity and an ISM is regular/ISM shared. The two axes are partitions of the same unique volume.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryMixedMobilitySharedMeshTest, "CarlaRGL.MemoryTelemetry.MixedMobilitySharedMesh",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryMixedMobilitySharedMeshTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    TStrongObjectPtr<UStaticMesh> Mixed(NewTransientBoxMesh(TEXT("RGLMemMixed"), 120.f));
    const FVector Base = BaseFor(87);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0087), Base, 20200.0);
    const FString L0 = SyncAndEmit(*this, F);

    F.Keep(SpawnMeshActor(World, Mixed.Get(), Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static));
    F.Keep(SpawnMeshActor(World, Mixed.Get(), Base + FVector(-1000.f, 0.f, 0.f), EComponentMobility::Movable));
    F.Keep(SpawnMeshActor(World, Cube, Base + FVector(0.f, 1000.f, 0.f), EComponentMobility::Static));
    AActor* Owner = nullptr;
    SpawnIsm(World, Cube, Base + FVector(0.f, -1000.f, 0.f), { FVector::ZeroVector }, Owner);
    F.Keep(Owner);
    const FString L1 = SyncAndEmit(*this, F);
    AddInfo(L1);

    const int64 BM = MeshBytes(*this, F.SM, Mixed.Get(), TEXT("mixed mesh"));
    const int64 BC = MeshBytes(*this, F.SM, Cube, TEXT("cube"));
    TestEqual(TEXT("cross_mobility_shared_bytes = B(mixed)"), MemDiff(*this, L0, L1, TEXT("cross_mobility_shared_bytes")), BM);
    TestEqual(TEXT("static_exclusive_bytes = B(cube): the mixed mesh is not in it"),
              MemDiff(*this, L0, L1, TEXT("static_exclusive_bytes")), BC);
    TestEqual(TEXT("nonstatic_exclusive_bytes +0"), MemDiff(*this, L0, L1, TEXT("nonstatic_exclusive_bytes")), 0ll);
    TestEqual(TEXT("regular_ism_shared_bytes = B(cube)"), MemDiff(*this, L0, L1, TEXT("regular_ism_shared_bytes")), BC);
    TestEqual(TEXT("regular_exclusive_bytes = B(mixed)"), MemDiff(*this, L0, L1, TEXT("regular_exclusive_bytes")), BM);
    TestEqual(TEXT("ism_exclusive_bytes +0"), MemDiff(*this, L0, L1, TEXT("ism_exclusive_bytes")), 0ll);
    const int64 Unique = MemDiff(*this, L0, L1, TEXT("unique_bytes"));
    TestEqual(TEXT("unique_bytes = B(mixed) + B(cube)"), Unique, BM + BC);
    TestEqual(TEXT("the mobility axis sums to the unique volume (not added to the other axis)"),
              MemDiff(*this, L0, L1, TEXT("static_exclusive_bytes")) + MemDiff(*this, L0, L1, TEXT("nonstatic_exclusive_bytes")) +
              MemDiff(*this, L0, L1, TEXT("cross_mobility_shared_bytes")), Unique);
    TestEqual(TEXT("the regular / ISM axis sums to the unique volume"),
              MemDiff(*this, L0, L1, TEXT("regular_exclusive_bytes")) + MemDiff(*this, L0, L1, TEXT("ism_exclusive_bytes")) +
              MemDiff(*this, L0, L1, TEXT("regular_ism_shared_bytes")), Unique);
    return true;
}

// rgl.Scene.IdleMeshCacheMax = 1: a mesh whose last entity left is idle (idle_unique_bytes); a second idle mesh pushes it
// out (destroyed: the cumulative destroy counts grow and never go back to 0).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryIdleAndDestroyAccountingTest, "CarlaRGL.MemoryTelemetry.IdleAndDestroyAccounting",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryIdleAndDestroyAccountingTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    TStrongObjectPtr<UStaticMesh> MeshA(NewTransientBoxMesh(TEXT("RGLMemIdleA"), 100.f));
    TStrongObjectPtr<UStaticMesh> MeshB(NewTransientBoxMesh(TEXT("RGLMemIdleB"), 150.f));
    const FVector Base = BaseFor(88);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0088), Base, 20300.0);
    // Declared after the fixture: restored first, so the fixture's last sync trims the idle set again.
    FCVarGuard IdleGuard(TEXT("rgl.Scene.IdleMeshCacheMax"));
    SetCVar(TEXT("rgl.Scene.IdleMeshCacheMax"), 1);

    AStaticMeshActor* A = F.Keep(SpawnMeshActor(World, MeshA.Get(), Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static));
    if (!TestNotNull(TEXT("actor A"), A)) return false;
    const FString L0 = SyncAndEmit(*this, F);
    const int64 BA = MeshBytes(*this, F.SM, MeshA.Get(), TEXT("mesh A"));

    A->Destroy();
    const FString L1 = SyncAndEmit(*this, F);
    AddInfo(L1);
    TestEqual(TEXT("A idle: idle_unique_bytes = B(A)"), MemDiff(*this, L0, L1, TEXT("idle_unique_bytes")), BA);
    TestEqual(TEXT("A idle: meshes_idle +1"), MemDiff(*this, L0, L1, TEXT("meshes_idle")), 1ll);
    TestEqual(TEXT("A idle: nothing destroyed yet"), MemDiff(*this, L0, L1, TEXT("mesh_destroy_ok_total")), 0ll);

    AStaticMeshActor* B = F.Keep(SpawnMeshActor(World, MeshB.Get(), Base + FVector(-1000.f, 0.f, 0.f), EComponentMobility::Static));
    if (!TestNotNull(TEXT("actor B"), B)) return false;
    F.Sync();
    B->Destroy();
    const FString L2 = SyncAndEmit(*this, F);   // B goes idle: the cap 1 pushes A out
    AddInfo(L2);
    TestTrue(TEXT("mesh_destroy_ok_total grew"), MemDiff(*this, L1, L2, TEXT("mesh_destroy_ok_total")) >= 1);
    TestEqual(TEXT("destroyed_bytes_total grew by B(A)"), MemDiff(*this, L1, L2, TEXT("destroyed_bytes_total")), BA);
    TestEqual(TEXT("idle_destroyed_total +1"), MemDiff(*this, L1, L2, TEXT("idle_destroyed_total")), 1ll);
    TestEqual(TEXT("still one idle mesh"), MemNum(*this, L2, TEXT("meshes_idle")), 1ll);

    const FString L3 = SyncAndEmit(*this, F);
    TestEqual(TEXT("totals are cumulative: mesh_destroy_ok_total does not go back"),
              MemDiff(*this, L2, L3, TEXT("mesh_destroy_ok_total")), 0ll);
    TestEqual(TEXT("totals are cumulative: destroyed_bytes_total does not go back"),
              MemDiff(*this, L2, L3, TEXT("destroyed_bytes_total")), 0ll);
    TestEqual(TEXT("totals are cumulative: idle_destroyed_total does not go back"),
              MemDiff(*this, L2, L3, TEXT("idle_destroyed_total")), 0ll);
    return true;
}

// ============================================================================
// Skeletal
// ============================================================================

// Two pawns on one asset, posed: the shared mesh's vertices V once, V x live entities = 2 V, the animation estimate
// 24 B x 2 V = 48 V.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetrySkeletalVerticesTimesEntitiesTest, "CarlaRGL.MemoryTelemetry.SkeletalVerticesTimesEntities",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetrySkeletalVerticesTimesEntitiesTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    USkeletalMesh* Mesh = LoadObject<USkeletalMesh>(nullptr, kMemWalkerSK); if (!TestNotNull(TEXT("walker SK"), Mesh)) return false;
    FCVarGuard G1(TEXT("rgl.SkeletalMesh.Enable")), G2(TEXT("rgl.SkeletalMesh.AlwaysTickPose")), G3(TEXT("rgl.SkeletalMesh.MaxEntities"));
    SetCVar(TEXT("rgl.SkeletalMesh.Enable"), 1); SetCVar(TEXT("rgl.SkeletalMesh.AlwaysTickPose"), 1);
    SetCVar(TEXT("rgl.SkeletalMesh.MaxEntities"), 256);
    FCVarGuard ClockGuard(TEXT("rgl.Scene.SyncClock"));
    FFloatCVarGuard IntervalGuard(TEXT("rgl.Scene.SyncIntervalSeconds"));
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    const void* Sensor = reinterpret_cast<const void*>(0x5A1087);
    const FVector Base = BaseFor(89);
    double T = 20400.0;
    auto Step = [&]() { SM.RegisterSensor(Sensor, Base, 10000.f, T); SM.SyncSkeletalNow_ForTest(World, T); SM.UpdateSkeletalPosesNow_ForTest(T); T += 0.05; };

    APawn* P1 = nullptr; APawn* P2 = nullptr;
    SpawnMemPawn(World, Mesh, Base + FVector(500.f, 0.f, 0.f), P1);
    SpawnMemPawn(World, Mesh, Base + FVector(1000.f, 0.f, 0.f), P2);
    Step();
    // The post_sync line from UpdateStep (the production emit): its sync keeps the two entities.
    SM.RegisterSensor(Sensor, Base, 10000.f, T);
    const FString L = UpdateAndTakePostSync(*this, SM, World, T);
    T += 0.05;
    AddInfo(L);
    TestEqual(TEXT("2 live skeletal entities"), SM.GetSkeletalLiveEntityCount_ForTest(), 2);
    const int64 V = MemNum(*this, L, TEXT("skeletal_unique_vertices"));
    TestTrue(FString::Printf(TEXT("skeletal_unique_vertices V > 0 (%lld)"), V), V > 0);
    TestEqual(TEXT("skeletal_cached_meshes=1"), MemNum(*this, L, TEXT("skeletal_cached_meshes")), 1ll);
    TestEqual(TEXT("skeletal_live_entities=2"), MemNum(*this, L, TEXT("skeletal_live_entities")), 2ll);
    TestEqual(TEXT("skeletal_vertices_x_live_entities = 2 V"), MemNum(*this, L, TEXT("skeletal_vertices_x_live_entities")), 2 * V);
    TestEqual(TEXT("skeletal_anim_bytes_est = 48 V"), MemNum(*this, L, TEXT("skeletal_anim_bytes_est")), 48 * V);
    TestEqual(TEXT("skeletal_bytes_complete=1"), MemNum(*this, L, TEXT("skeletal_bytes_complete")), 1ll);

    P1->Destroy(); P2->Destroy();
    Step();
    SM.UnregisterSensor(Sensor);
    return true;
}

// ============================================================================
// The last unregister
// ============================================================================

// Only the last sensor's unregister prints the pre / post lines (one each); post keeps the static and ISM scene and has
// no skeletal entity. Unregistering on a fresh manager (the old one destroyed) prints the miss line.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryLastUnregisterSnapshotTest, "CarlaRGL.MemoryTelemetry.LastUnregisterSnapshotKeepsStaticScene",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryLastUnregisterSnapshotTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    const void* S1 = reinterpret_cast<const void*>(0x5A0090);
    const void* S2 = reinterpret_cast<const void*>(0x5A1090);
    const FVector Base = BaseFor(90);
    const double T = 20500.0;

    AStaticMeshActor* Box = SpawnMeshActor(World, Cube, Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static);
    AActor* Owner = nullptr;
    SpawnIsm(World, Cube, Base + FVector(-1000.f, 0.f, 0.f), { FVector::ZeroVector, FVector(0.f, 400.f, 0.f) }, Owner);
    SM.RegisterSensor(S1, Base, kRegistrationCm, T);
    SM.RegisterSensor(S2, Base, kRegistrationCm, T);
    SM.SyncStaticNow_ForTest(World, T);

    const int32 From = SM.MemoryLines_ForTest.Num();
    SM.UnregisterSensor(S1);
    TestEqual(TEXT("first unregister: no pre line"), CountMemLines(SM, TEXT("rgl_memory phase=pre_last_unregister "), From), 0);
    TestEqual(TEXT("first unregister: no post line"), CountMemLines(SM, TEXT("rgl_memory phase=post_last_unregister "), From), 0);
    SM.UnregisterSensor(S2);
    TestEqual(TEXT("last unregister: one pre line"), CountMemLines(SM, TEXT("rgl_memory phase=pre_last_unregister "), From), 1);
    TestEqual(TEXT("last unregister: one post line"), CountMemLines(SM, TEXT("rgl_memory phase=post_last_unregister "), From), 1);
    const FString Pre = LastMemLine(SM, TEXT("pre_last_unregister"));
    const FString Post = LastMemLine(SM, TEXT("post_last_unregister"));
    AddInfo(Pre);
    AddInfo(Post);
    if (!Pre.IsEmpty() && !Post.IsEmpty())
    {
        TestTrue(TEXT("the static scene is there (entities_regular > 0)"), MemNum(*this, Pre, TEXT("entities_regular")) > 0);
        TestEqual(TEXT("post keeps entities_regular"), MemNum(*this, Post, TEXT("entities_regular")),
                  MemNum(*this, Pre, TEXT("entities_regular")));
        TestEqual(TEXT("post keeps ism_instances"), MemNum(*this, Post, TEXT("ism_instances")), MemNum(*this, Pre, TEXT("ism_instances")));
        TestEqual(TEXT("post keeps unique_bytes"), MemNum(*this, Post, TEXT("unique_bytes")), MemNum(*this, Pre, TEXT("unique_bytes")));
        TestEqual(TEXT("post: skeletal_registered=0"), MemNum(*this, Post, TEXT("skeletal_registered")), 0ll);
        TestEqual(TEXT("post: sensors=0"), MemNum(*this, Post, TEXT("sensors")), 0ll);
    }

    // The manager goes first: the unregister reaches a fresh, empty manager.
    FRGLSceneManager::DestroyInstance(World);
    FRGLSceneManager& Fresh = FRGLSceneManager::GetInstance(World);
    const int32 FreshFrom = Fresh.MemoryLines_ForTest.Num();
    Fresh.UnregisterSensor(S2);
    TestEqual(TEXT("miss line"), CountMemLines(Fresh, TEXT("rgl_memory_unregister_miss reason=sensor_not_registered "), FreshFrom), 1);
    TestEqual(TEXT("no pre line on a miss"), CountMemLines(Fresh, TEXT("rgl_memory phase=pre_last_unregister "), FreshFrom), 0);

    if (IsValid(Box)) Box->Destroy();
    if (IsValid(Owner)) Owner->Destroy();
    return true;
}

// ============================================================================
// What the line never claims
// ============================================================================

// No CUDA probe: the line says the context is not proven and the device bytes are unknown.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryUnavailableCudaTest, "CarlaRGL.MemoryTelemetry.UnavailableCudaDoesNotCreateContext",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryUnavailableCudaTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    FMemTelemetryScope On(true);
    const FVector Base = BaseFor(91);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0091), Base, 20600.0);
    const int32 Uploads0 = F.SM.MeshUploads_ForTest;
    F.Sync();
    const int32 Uploads1 = F.SM.MeshUploads_ForTest;
    F.SM.EmitMemoryTelemetry(TEXT("post_sync"));
    const FString L = LastMemLine(F.SM, TEXT("post_sync"));
    AddInfo(L);
    TestEqual(TEXT("cuda=unavailable"), MemStr(L, TEXT("cuda")), FString(TEXT("unavailable")));
    TestEqual(TEXT("cuda_reason=context_identity_unproven"), MemStr(L, TEXT("cuda_reason")), FString(TEXT("context_identity_unproven")));
    TestEqual(TEXT("device_resident_bytes=unavailable"), MemStr(L, TEXT("device_resident_bytes")), FString(TEXT("unavailable")));
    TestEqual(TEXT("device_reason=no_rgl_allocator_counter"), MemStr(L, TEXT("device_reason")), FString(TEXT("no_rgl_allocator_counter")));
    TestEqual(TEXT("the emit uploads nothing"), F.SM.MeshUploads_ForTest, Uploads1);
    AddInfo(FString::Printf(TEXT("uploads by the sync=%d"), Uploads1 - Uploads0));
    return true;
}

// Off: no line, the telemetry-only maps stay empty and unallocated, and the scene's lines and counts are what they are
// with it on (time keys removed). On (the control): at least one line.
namespace
{
const TCHAR* const kMemRealTimeSyncKeys[] = {
    TEXT("elapsed_ms"), TEXT("drain_ms"), TEXT("ism_ms"), TEXT("ism_max_ms"), TEXT("scan_ms"), TEXT("reg_ms"), TEXT("remove_ms"),
    TEXT("skel_ms"), TEXT("wait_ms"), TEXT("wp_check_ms"), TEXT("wp_check_max_ms"), TEXT("wp_entity_ms"), TEXT("wp_inrange_ms"),
    TEXT("in_range_ms") };

FString StripMemRealTimeKeys(const FString& Line)
{
    TArray<FString> Tokens;
    Line.ParseIntoArrayWS(Tokens);
    FString Out;
    for (const FString& Token : Tokens)
    {
        bool bDrop = false;
        for (const TCHAR* Key : kMemRealTimeSyncKeys)
        {
            if (Token.StartsWith(FString(Key) + TEXT("="), ESearchCase::CaseSensitive))
            {
                bDrop = true;
                break;
            }
        }
        if (!bDrop)
        {
            Out += Out.IsEmpty() ? Token : TEXT(" ") + Token;
        }
    }
    return Out;
}

struct FMemOnOffRun
{
    FString SyncLine;
    FString ConfigLine;
    FRGLSceneManager::FSceneCounts Counts;
    int32 Uploads = 0;
    int32 MemLines = 0;
    int32 MapNum = 0;
    SIZE_T MapAllocated = 0;
    int32 Syncs = 0;
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryDisabledNoOutputTest, "CarlaRGL.MemoryTelemetry.DisabledNoOutputNoGraphChange",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryDisabledNoOutputTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    TStrongObjectPtr<UStaticMesh> Mesh(NewTransientBoxMesh(TEXT("RGLMemOnOff"), 100.f));
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    const FVector Base = BaseFor(92);
    const void* Sensor = reinterpret_cast<const void*>(0x5A0092);
    const double T = 20700.0;
    // The create budget is wall time (the drain could differ between the two runs): unlimited, as the --det gates run.
    FCVarGuard MaxCreates(TEXT("rgl.Scene.MaxMeshCreatesPerUpdate"));
    FFloatCVarGuard BudgetMs(TEXT("rgl.Scene.CreateBudgetMs"));
    SetCVar(TEXT("rgl.Scene.MaxMeshCreatesPerUpdate"), 0);
    SetFloatCVar(TEXT("rgl.Scene.CreateBudgetMs"), 0.0f);
    AStaticMeshActor* Box = SpawnMeshActor(World, Mesh.Get(), Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static);
    AActor* Owner = nullptr;
    SpawnIsm(World, Cube, Base + FVector(-1000.f, 0.f, 0.f), { FVector::ZeroVector, FVector(0.f, 400.f, 0.f) }, Owner);

    auto RunOnce = [&](bool bOn) -> FMemOnOffRun
    {
        FMemTelemetryScope Switch(bOn);
        FRGLSceneManager::DestroyInstance(World);
        FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
        SM.RegisterSensor(Sensor, Base, kRegistrationCm, T);
        SM.SetSensorAuditRange(Sensor, kRangeCm);
        SM.Update_ForTest(World, T);   // the startup update and the first sync, as a sensor's first tick
        FMemOnOffRun R;
        R.SyncLine = StripMemRealTimeKeys(SM.LastSyncLine_ForTest);
        R.ConfigLine = SM.LastConfigLine_ForTest;
        R.Counts = SM.GetSceneCounts_ForTest();
        R.Uploads = SM.MeshUploads_ForTest;
        R.Syncs = SM.SyncCount_ForTest;
        SM.GetMemoryTelemetryMapSizes_ForTest(R.MapNum, R.MapAllocated);
        SM.UnregisterSensor(Sensor);
        R.MemLines = SM.MemoryLines_ForTest.Num();
        FRGLSceneManager::DestroyInstance(World);
        return R;
    };
    const FMemOnOffRun Off = RunOnce(false);
    const FMemOnOffRun On = RunOnce(true);
    AddInfo(FString::Printf(TEXT("off: %s"), *Off.SyncLine));
    AddInfo(FString::Printf(TEXT("on:  %s"), *On.SyncLine));

    TestEqual(TEXT("off: no rgl_memory line"), Off.MemLines, 0);
    TestEqual(TEXT("off: the telemetry maps hold nothing"), Off.MapNum, 0);
    TestEqual(TEXT("off: the telemetry maps allocated nothing (beyond an empty map)"), static_cast<int64>(Off.MapAllocated), 0ll);
    TestTrue(TEXT("on (control): the telemetry maps allocated (the measurement sees an allocation)"), On.MapAllocated > 0);
    TestTrue(TEXT("on (control): at least one rgl_memory line"), On.MemLines >= 1);
    TestTrue(TEXT("a sync ran in both"), Off.Syncs >= 1 && On.Syncs >= 1);
    TestEqual(TEXT("same rgl_scene_sync line (time keys removed)"), On.SyncLine, Off.SyncLine);
    TestEqual(TEXT("same rgl_scene_config line"), On.ConfigLine, Off.ConfigLine);
    TestEqual(TEXT("same entities"), On.Counts.Entities, Off.Counts.Entities);
    TestEqual(TEXT("same ISM groups"), On.Counts.IsmcGroups, Off.Counts.IsmcGroups);
    TestEqual(TEXT("same cached meshes"), On.Counts.CachedMeshes, Off.Counts.CachedMeshes);
    TestEqual(TEXT("same idle meshes"), On.Counts.IdleMeshes, Off.Counts.IdleMeshes);
    TestEqual(TEXT("same mesh uploads"), On.Uploads, Off.Uploads);

    if (IsValid(Box)) Box->Destroy();
    if (IsValid(Owner)) Owner->Destroy();
    return true;
}

// The emit reads only: the scene's maps, the create queue and the upload count are the same after two emits.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryReadOnlyNoMutationTest, "CarlaRGL.MemoryTelemetry.ReadOnlyNoMutation",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryReadOnlyNoMutationTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    FMemTelemetryScope On(true);
    const FVector Base = BaseFor(93);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x5A0093), Base, 20800.0);
    F.Keep(SpawnMeshActor(World, Cube, Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static));
    AActor* Owner = nullptr;
    SpawnIsm(World, Cube, Base + FVector(-1000.f, 0.f, 0.f), { FVector::ZeroVector }, Owner);
    F.Keep(Owner);
    F.Sync();

    const FRGLSceneManager::FSceneCounts C0 = F.SM.GetSceneCounts_ForTest();
    const int32 Pending0 = F.SM.GetPendingCreateCount_ForTest();
    const int32 Uploads0 = F.SM.MeshUploads_ForTest;
    const int32 Lines0 = F.SM.MemoryLines_ForTest.Num();
    F.SM.EmitMemoryTelemetry(TEXT("post_sync"));
    F.SM.EmitMemoryTelemetry(TEXT("pre_last_unregister"));
    const FRGLSceneManager::FSceneCounts C1 = F.SM.GetSceneCounts_ForTest();
    TestEqual(TEXT("two lines printed (control)"), F.SM.MemoryLines_ForTest.Num() - Lines0, 2);
    TestEqual(TEXT("EntityMap unchanged"), C1.Entities, C0.Entities);
    TestEqual(TEXT("ISM groups unchanged"), C1.IsmcGroups, C0.IsmcGroups);
    TestEqual(TEXT("MeshCache unchanged"), C1.CachedMeshes, C0.CachedMeshes);
    TestEqual(TEXT("IdleMeshLru unchanged"), C1.IdleMeshes, C0.IdleMeshes);
    TestEqual(TEXT("PendingCreates unchanged"), F.SM.GetPendingCreateCount_ForTest(), Pending0);
    TestEqual(TEXT("MeshUploads unchanged"), F.SM.MeshUploads_ForTest, Uploads0);
    return true;
}

// Unknown is printed as unknown: an idle entry without geometry (meshes_geom_unknown, bytes_complete=0), the ranking
// outside a sync (not_a_sync), the out-of-rank count from a given ranking (100 new, cap 10: 90), a cutout's geometry gone
// with its component after a garbage collection, and an entity whose upload serial does not match its mesh's.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMemTelemetryUnknownBucketsTest, "CarlaRGL.MemoryTelemetry.UnknownBucketsNotZeroFilled",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FMemTelemetryUnknownBucketsTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    USkeletalMesh* WalkerSK = LoadObject<USkeletalMesh>(nullptr, kMemWalkerSK); if (!TestNotNull(TEXT("walker SK"), WalkerSK)) return false;
    FCVarGuard G1(TEXT("rgl.SkeletalMesh.Enable")), G2(TEXT("rgl.SkeletalMesh.MaxEntities"));
    FCVarGuard IdleGuard(TEXT("rgl.Scene.IdleMeshCacheMax"));
    SetCVar(TEXT("rgl.Scene.IdleMeshCacheMax"), 4);
    FMemTelemetryScope On(true);
    FRGLSceneManager::DestroyInstance(World);
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    const void* Sensor = reinterpret_cast<const void*>(0x5A0094);
    const FVector Base = BaseFor(94);
    double T = 20900.0;
    SM.RegisterSensor(Sensor, Base, kRegistrationCm, T);
    SM.SyncStaticNow_ForTest(World, T);

    // (1) An idle entry with no geometry recorded.
    {
        TStrongObjectPtr<UStaticMesh> NoGeom(NewNamedTransientMesh(TEXT("RGLMemNoGeom")));
        SM.AddIdleMeshEntry_ForTest(NoGeom.Get());
        SM.EmitMemoryTelemetry(TEXT("post_sync"));
        const FString L = LastMemLine(SM, TEXT("post_sync"));
        AddInfo(L);
        TestEqual(TEXT("meshes_geom_unknown=1"), MemNum(*this, L, TEXT("meshes_geom_unknown")), 1ll);
        TestEqual(TEXT("bytes_complete=0"), MemNum(*this, L, TEXT("bytes_complete")), 0ll);
        SetCVar(TEXT("rgl.Scene.IdleMeshCacheMax"), 0);   // the next sync empties the idle set
        T += 0.05;
        SM.RegisterSensor(Sensor, Base, kRegistrationCm, T);
        SM.SyncStaticNow_ForTest(World, T);
    }

    // (2) An unregister phase is not a sync: no ranking.
    SM.EmitMemoryTelemetry(TEXT("pre_last_unregister"));
    {
        const FString L = LastMemLine(SM, TEXT("pre_last_unregister"));
        TestEqual(TEXT("skeletal_out_of_rank=unavailable"), MemStr(L, TEXT("skeletal_out_of_rank")), FString(TEXT("unavailable")));
        TestEqual(TEXT("skeletal_rank_reason=not_a_sync"), MemStr(L, TEXT("skeletal_rank_reason")), FString(TEXT("not_a_sync")));
    }

    // (3) A ranking of this sync: 100 new eligible, cap 10, none registered before: 90 out of rank.
    SM.RecordSkeletalRank_ForTest(/*Eligible=*/100, /*Retained=*/0, /*Ranked=*/100, /*Cap=*/10, /*EvictedOverBudget=*/0);
    SM.EmitMemoryTelemetry(TEXT("post_sync"));
    {
        const FString L = LastMemLine(SM, TEXT("post_sync"));
        TestEqual(TEXT("skeletal_out_of_rank=90"), MemNum(*this, L, TEXT("skeletal_out_of_rank")), 90ll);
        TestEqual(TEXT("skeletal_cap=10 (the ranking's)"), MemNum(*this, L, TEXT("skeletal_cap")), 10ll);
    }

    // (4) An entity whose recorded upload serial is not its mesh's.
    {
        TStrongObjectPtr<UStaticMesh> Mesh(NewTransientBoxMesh(TEXT("RGLMemSerial"), 100.f));
        AStaticMeshActor* A = SpawnMeshActor(World, Mesh.Get(), Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Static);
        if (!TestNotNull(TEXT("actor"), A)) return false;
        T += 0.05;
        SM.RegisterSensor(Sensor, Base, kRegistrationCm, T);
        SM.SyncStaticNow_ForTest(World, T);
        TestTrue(TEXT("entity registered"), SM.IsEntityRegistered_ForTest(A->GetStaticMeshComponent()));
        SM.EmitMemoryTelemetry(TEXT("post_sync"));
        const FString L0 = LastMemLine(SM, TEXT("post_sync"));
        TestEqual(TEXT("before: entity_serial_mismatch=0"), MemNum(*this, L0, TEXT("entity_serial_mismatch")), 0ll);
        SM.CorruptEntityUploadSerial_ForTest(A->GetStaticMeshComponent());
        SM.EmitMemoryTelemetry(TEXT("post_sync"));
        const FString L1 = LastMemLine(SM, TEXT("post_sync"));
        AddInfo(L1);
        TestEqual(TEXT("entity_serial_mismatch=1"), MemNum(*this, L1, TEXT("entity_serial_mismatch")), 1ll);
        TestEqual(TEXT("bytes_complete=0"), MemNum(*this, L1, TEXT("bytes_complete")), 0ll);
        // The lower bound never takes the current mesh for an entity built on another upload: the mesh (one entity)
        // leaves ref_expanded_bytes, and nothing is added in its place.
        const int64 BS = MeshBytes(*this, SM, Mesh.Get(), TEXT("serial mesh"));
        TestEqual(TEXT("mismatch: ref_expanded_bytes drops by B (not counted with the current mesh)"),
                  MemDiff(*this, L0, L1, TEXT("ref_expanded_bytes")), -BS);
        A->Destroy();
        T += 0.05;
        SM.RegisterSensor(Sensor, Base, kRegistrationCm, T);
        SM.SyncStaticNow_ForTest(World, T);
    }

    // (5) A cutout: its geometry is recorded by the mesh handle and goes with the entity once the component is
    // destroyed and collected (no object key left to look it up by).
    SetCVar(TEXT("rgl.SkeletalMesh.Enable"), 1); SetCVar(TEXT("rgl.SkeletalMesh.MaxEntities"), 256);
    {
        APawn* Walker = nullptr;
        SpawnMemPawn(World, WalkerSK, Base + FVector(600.f, 0.f, 0.f), Walker);
        if (!TestNotNull(TEXT("walker"), Walker)) return false;
        const FTransform SensorTf(FQuat::Identity, Base + FVector(630.f, 0.f, 0.f));
        T += 0.05;
        SM.RegisterSensor(Sensor, SensorTf.GetLocation(), 10000.f, T);
        SM.SetSensorSelfCutout(Sensor, Walker, 30.f, SensorTf, -15.f, 15.f);
        SM.SyncSkeletalNow_ForTest(World, T);
        SM.UpdateSkeletalPosesNow_ForTest(T);
        TestEqual(TEXT("one cutout geometry recorded"), SM.GetCutoutGeomCount_ForTest(), 1);
        Walker->Destroy();
        Walker = nullptr;
        CollectGarbage(GARBAGE_COLLECTION_KEEPFLAGS);
        T += 0.05;
        SM.RegisterSensor(Sensor, SensorTf.GetLocation(), 10000.f, T);
        SM.SyncSkeletalNow_ForTest(World, T);
        SM.UpdateSkeletalPosesNow_ForTest(T);
        TestEqual(TEXT("cutout geometry gone after destroy + GC + sync"), SM.GetCutoutGeomCount_ForTest(), 0);
    }
    SM.UnregisterSensor(Sensor);
    return true;
}
}   // namespace RGLMemoryTelemetryTests
#endif
