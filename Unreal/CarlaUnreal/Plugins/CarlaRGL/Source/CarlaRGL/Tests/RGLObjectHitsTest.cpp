// Copyright (c) 2026 RGL Integration for CARLA.
// tier4: object-level returns (IRGLBackend::SetObjectHitCounting / GetObjectHits / GetActorCoverage /
// GetSceneDiagnostics / RequestSceneSync) and the visibility-only lidar's ray subset.
//   CarlaRGL.ObjectHits.Sampling   pure: the subset of RGLVisibilitySampling (stride, lattice shift, realized ratio,
//                                   determinism, coverage of steps and rings)
//   CarlaRGL.ObjectHits.Count      pure: RGLObjectHits::Count and the dump line
//   CarlaRGL.ObjectHits.EntityIds  GPU: object ids on static, ISM and late-registered entities, counted on a minimal graph
//   CarlaRGL.ObjectHits.Skeletal   GPU: skeletal ids across a recreated entity, coverage, the budget raise
//   CarlaRGL.ObjectHits.Sessions   GPU: full-resolution counting vs the emitted cloud, visibility-only sessions
//   CarlaRGL.ObjectHits.RequestSync     the requested sync and the scene diagnostics
// The GPU tests run on the game world of EmptyMap like the other scene tests (RGLSceneTestUtil.h), at slots 85-88.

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
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <util/ue-header-guard-end.h>

#if WITH_DEV_AUTOMATION_TESTS && defined(WITH_RGL)
#include "../RGLSceneManager.h"
#include "../RGLBackendImpl.h"
#include "../RGLCoordinateUtils.h"
#include "../RGLDynLoader.h"
#include "../RGLObjectHits.h"
#include "../RGLVisibilitySampling.h"
#include "RGLSceneTestUtil.h"
#include <rgl/api/core.h>

#include <set>
#include <unistd.h>

namespace RGLObjectHitsTests
{
using namespace RGLSceneTestUtil;
namespace VS = RGLVisibilitySampling;

// ============================================================================
// Pure: the ray subset
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsSamplingTest, "CarlaRGL.ObjectHits.Sampling",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsSamplingTest::RunTest(const FString& Parameters)
{
    TestEqual(TEXT("ratio 0.1 -> K 10"), VS::StrideForRatio(0.1), 10);
    TestEqual(TEXT("ratio 0.05 -> K 20"), VS::StrideForRatio(0.05), 20);
    TestEqual(TEXT("ratio 0.2 -> K 5"), VS::StrideForRatio(0.2), 5);
    TestEqual(TEXT("ratio 1 -> K 1"), VS::StrideForRatio(1.0), 1);
    TestEqual(TEXT("ratio 0.3 -> K 3"), VS::StrideForRatio(0.3), 3);
    TestEqual(TEXT("ratio 0 is invalid"), VS::StrideForRatio(0.0), 0);
    TestEqual(TEXT("ratio 1.5 is invalid"), VS::StrideForRatio(1.5), 0);
    TestEqual(TEXT("NaN is invalid"), VS::StrideForRatio(std::nan("")), 0);
    VS::Strategy S = VS::Strategy::Azimuth;
    TestTrue(TEXT("lattice parses"), VS::ParseStrategy("lattice", S) && S == VS::Strategy::Lattice);
    TestTrue(TEXT("channel parses"), VS::ParseStrategy("channel", S) && S == VS::Strategy::Channel);
    TestFalse(TEXT("Lattice (capital) does not"), VS::ParseStrategy("Lattice", S));

    // Lattice shift: OT128-like grid (0.2 deg steps, 0.125 deg ring gap). For K = 10 the shifts 3 and 7 give the
    // longest shortest vector (0.425 deg) vs 0.236 deg for 1 and 9; ties go to the smallest.
    TestEqual(TEXT("K 10 shift"), VS::ChooseLatticeShift(10, 0.2, 0.125), 3);
    TestEqual(TEXT("K 1 shift"), VS::ChooseLatticeShift(1, 0.2, 0.125), 0);
    TestEqual(TEXT("K 2 shift"), VS::ChooseLatticeShift(2, 0.2, 0.125), 1);
    for (const int32 K : {3, 5, 10, 20})
    {
        const int32 A = VS::ChooseLatticeShift(K, 0.2, 0.125);
        TestEqual(FString::Printf(TEXT("K %d: shift coprime"), K), VS::Gcd(A, K), 1);
        for (int32 Other = 1; Other < K; ++Other)
        {
            if (VS::Gcd(Other, K) != 1) continue;
            TestTrue(FString::Printf(TEXT("K %d: shift %d is at least as spread as %d"), K, A, Other),
                VS::ShortestLatticeVectorSq(K, A, 0.2, 0.125) + 1e-12 >= VS::ShortestLatticeVectorSq(K, Other, 0.2, 0.125));
        }
    }

    // Elevation ranks: sorted by elevation, then horizontal offset, then index.
    {
        const std::vector<int32_t> R = VS::ElevationRanks({1.0f, -1.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -0.5f});
        TestTrue(TEXT("ranks"), R == std::vector<int32_t>({3, 0, 2, 1}));
    }

    // Realized counts and coverage on an OT128-sized pattern (1800 steps x 128 channels, ranks reversed).
    const int32 Steps = 1800, Channels = 128;
    std::vector<int32_t> Rank(Channels);
    for (int32 c = 0; c < Channels; ++c) Rank[c] = Channels - 1 - c;
    const int32 Full = Steps * Channels;
    struct FCase { VS::Strategy S; int32 K; int32 Expected; };
    const FCase Cases[] = {
        {VS::Strategy::Lattice, 10, Full / 10},
        {VS::Strategy::Lattice, 20, Full / 20},
        {VS::Strategy::Lattice, 5, Full / 5},
        {VS::Strategy::Azimuth, 10, (Steps / 10) * Channels},
        {VS::Strategy::Channel, 10, 13 * Steps},   // ranks 0, 10, ..., 120
        {VS::Strategy::Lattice, 1, Full},
    };
    for (const FCase& C : Cases)
    {
        const int32 A = C.S == VS::Strategy::Lattice ? VS::ChooseLatticeShift(C.K, 0.2, 0.125) : 0;
        const std::vector<int32_t> Kept = VS::SelectRays(Steps, Channels, Rank, C.S, C.K, A);
        const FString What = FString::Printf(TEXT("%s K=%d"), UTF8_TO_TCHAR(VS::StrategyName(C.S)), C.K);
        TestEqual(What + TEXT(": kept rays"), static_cast<int32>(Kept.size()), C.Expected);
        TestTrue(What + TEXT(": deterministic"), Kept == VS::SelectRays(Steps, Channels, Rank, C.S, C.K, A));
        TestTrue(What + TEXT(": ascending and unique"), std::adjacent_find(Kept.begin(), Kept.end(),
            [](int32_t L, int32_t R) { return L >= R; }) == Kept.end());
        if (C.S != VS::Strategy::Lattice || C.K <= 1) continue;
        // Lattice coverage: every step keeps Channels/K or Channels/K + 1 rays, every ring keeps exactly one step in
        // every K consecutive steps.
        std::vector<int32_t> PerStep(Steps, 0);
        std::vector<std::vector<int32_t>> StepsOfRank(Channels);
        for (const int32_t Idx : Kept)
        {
            ++PerStep[Idx / Channels];
            StepsOfRank[Rank[Idx % Channels]].push_back(Idx / Channels);
        }
        bool bStepsOk = true, bRingsOk = true;
        for (const int32_t N : PerStep) bStepsOk &= (N == Channels / C.K || N == Channels / C.K + 1);
        for (const auto& V : StepsOfRank)
        {
            bRingsOk &= static_cast<int32>(V.size()) == Steps / C.K;
            for (size_t i = 1; i < V.size(); ++i) bRingsOk &= (V[i] - V[i - 1] == C.K);
        }
        TestTrue(What + TEXT(": every step sampled evenly"), bStepsOk);
        TestTrue(What + TEXT(": every ring sampled every K-th step"), bRingsOk);
    }
    // QT128C2X-sized pattern: 450 steps x 192 entries, K = 10 -> 8640 exactly.
    {
        std::vector<int32_t> R(192);
        for (int32 c = 0; c < 192; ++c) R[c] = c;
        TestEqual(TEXT("QT128 lattice K 10"),
            static_cast<int32>(VS::SelectRays(450, 192, R, VS::Strategy::Lattice, 10, 3).size()), 8640);
    }
    return true;
}

// ============================================================================
// Pure: counting
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsCountTest, "CarlaRGL.ObjectHits.Count",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsCountTest::RunTest(const FString& Parameters)
{
    // Object ids 1..3 -> CARLA actors 42, 7, 0 (no actor).
    const uint32_t Table[] = {0u, 42u, 7u, 0u};
    const int32_t Ids[] = {1, 1, 2, RGL_DEFAULT_ENTITY_ID, 1, 0, 3, 99, 2, 1};
    std::vector<uint32_t> Scratch;
    RGLObjectHits::Counts C;
    RGLObjectHits::Count(Ids, 10, Table, 4, Scratch, C);
    TestEqual(TEXT("total"), static_cast<int32>(C.Total), 10);
    TestEqual(TEXT("unattributed: default, 0, no-actor id, out of table"), static_cast<int32>(C.Unattributed), 4);
    if (TestEqual(TEXT("two actors"), static_cast<int32>(C.ByActor.size()), 2))
    {
        TestTrue(TEXT("actor 7: 2"), C.ByActor[0].first == 7u && C.ByActor[0].second == 2u);
        TestTrue(TEXT("actor 42: 4"), C.ByActor[1].first == 42u && C.ByActor[1].second == 4u);
    }
    bool bZero = true;
    for (const uint32_t V : Scratch) bZero &= (V == 0u);
    TestTrue(TEXT("scratch left zeroed"), bZero);
    RGLObjectHits::Count(Ids, 0, Table, 4, Scratch, C);
    TestTrue(TEXT("empty capture"), C.Total == 0 && C.Unattributed == 0 && C.ByActor.empty());
    RGLObjectHits::Count(Ids, 3, Table, 4, Scratch, C);
    const std::string Line = RGLObjectHits::JsonLine("RGL\"Lidar", "full_resolution", 12, 1.5, 100, 1000, C, 3);
    TestEqual(TEXT("json line"), FString(UTF8_TO_TCHAR(Line.c_str())),
        FString(TEXT("{\"sensor\":\"RGL\\\"Lidar\",\"source\":\"full_resolution\",\"frame\":12,\"scene_time\":1.500000,"
                     "\"rays_cast\":100,\"rays_full\":1000,\"total\":3,\"unattributed\":0,\"emitted\":3,"
                     "\"hits\":{\"7\":1,\"42\":2}}")));
    return true;
}

// ============================================================================
// GPU helpers
// ============================================================================

/// Rays from a grid in the plane y = Origin.Y (cm), x in [X0, X1], z in [Z0, Z1] (cm), StepCm apart, all along +Y.
static TArray<rgl_mat3x4f> GridRaysAlongY(const FVector& Origin, float X0, float X1, float Z0, float Z1, float StepCm)
{
    TArray<rgl_mat3x4f> Rays;
    for (float X = X0; X <= X1 + 0.01f; X += StepCm)
    {
        for (float Z = Z0; Z <= Z1 + 0.01f; Z += StepCm)
        {
            rgl_mat3x4f R = RGLCoord::ToRGL(FTransform(Origin + FVector(X, 0.f, Z)));
            // local Z (the ray direction) -> world +Y; local Y -> world +Z
            R.value[0][0] = 1.f; R.value[0][1] = 0.f; R.value[0][2] = 0.f;
            R.value[1][0] = 0.f; R.value[1][1] = 0.f; R.value[1][2] = 1.f;
            R.value[2][0] = 0.f; R.value[2][1] = 1.f; R.value[2][2] = 0.f;
            Rays.Add(R);
        }
    }
    return Rays;
}

/// rays -> raytrace (default scene) -> compact(IS_HIT) -> yield{XYZ, ENTITY_ID}.
static bool TraceIds(const TArray<rgl_mat3x4f>& Rays, TArray<FVector>& OutXyzM, TArray<int32>& OutIds, FString& Err)
{
    rgl_node_t RaysN = nullptr, RtN = nullptr, CompactN = nullptr, YieldN = nullptr;
    bool bRt = false, bCompact = false, bYield = false;
    const rgl_field_t Fields[] = {RGL_FIELD_XYZ_VEC3_F32, RGL_FIELD_ENTITY_ID_I32};
    auto Fail = [&](const TCHAR* Api) {
        const char* E = nullptr; rgl_get_last_error_string(&E);
        Err = FString::Printf(TEXT("%s: %s"), Api, E ? *FString(UTF8_TO_TCHAR(E)) : TEXT("?"));
        if (YieldN && !bYield) rgl_graph_destroy(YieldN);
        if (CompactN && !bCompact) rgl_graph_destroy(CompactN);
        if (RtN && !bRt) rgl_graph_destroy(RtN);
        if (RaysN) rgl_graph_destroy(RaysN);
        return false;
    };
    if (rgl_node_rays_from_mat3x4f(&RaysN, Rays.GetData(), Rays.Num()) != RGL_SUCCESS) return Fail(TEXT("rays"));
    if (rgl_node_raytrace(&RtN, nullptr) != RGL_SUCCESS) return Fail(TEXT("raytrace"));
    if (rgl_node_points_compact_by_field(&CompactN, RGL_FIELD_IS_HIT_I32) != RGL_SUCCESS) return Fail(TEXT("compact"));
    if (rgl_node_points_yield(&YieldN, Fields, 2) != RGL_SUCCESS) return Fail(TEXT("yield"));
    if (rgl_graph_node_add_child(RaysN, RtN) != RGL_SUCCESS) return Fail(TEXT("add rt")); bRt = true;
    if (rgl_graph_node_add_child(RtN, CompactN) != RGL_SUCCESS) return Fail(TEXT("add compact")); bCompact = true;
    if (rgl_graph_node_add_child(CompactN, YieldN) != RGL_SUCCESS) return Fail(TEXT("add yield")); bYield = true;
    if (rgl_graph_run(RaysN) != RGL_SUCCESS) return Fail(TEXT("run"));
    int32_t Count = 0, Size = 0;
    if (rgl_graph_get_result_size(YieldN, RGL_FIELD_XYZ_VEC3_F32, &Count, &Size) != RGL_SUCCESS) return Fail(TEXT("size"));
    TArray<rgl_vec3f> Pts; Pts.SetNumUninitialized(Count);
    OutIds.SetNumUninitialized(Count);
    if (Count > 0 &&
        (rgl_graph_get_result_data(YieldN, RGL_FIELD_XYZ_VEC3_F32, Pts.GetData()) != RGL_SUCCESS ||
         rgl_graph_get_result_data(YieldN, RGL_FIELD_ENTITY_ID_I32, OutIds.GetData()) != RGL_SUCCESS))
        return Fail(TEXT("data"));
    rgl_graph_destroy(RaysN);
    OutXyzM.Reset(Count);
    for (const rgl_vec3f& P : Pts) OutXyzM.Add(FVector(P.value[0], P.value[1], P.value[2]));
    return true;
}

static FBox BoxM(const UPrimitiveComponent* Comp, double ExpandM = 0.05)
{
    const FBox B = Comp->Bounds.GetBox();
    return FBox(B.Min * RGLCoord::UE_TO_RGL, B.Max * RGLCoord::UE_TO_RGL).ExpandBy(ExpandM);
}

/// The scene manager's actor lookup replaced for one test (the spawned test actors are not in the CARLA registry).
struct FResolverScope
{
    FRGLSceneManager& SM;
    TMap<const AActor*, uint32> Ids;
    explicit FResolverScope(FRGLSceneManager& InSM) : SM(InSM)
    {
        SM.ActorIdResolver_ForTest = [this](const AActor* A, uint32& Out) {
            if (const uint32* Id = Ids.Find(A)) { Out = *Id; return true; }
            return false;
        };
    }
    ~FResolverScope() { SM.ActorIdResolver_ForTest = nullptr; }
};

static uint32 HitsOf(const RGLObjectHits::Counts& C, uint32 ActorId)
{
    for (const auto& P : C.ByActor) if (P.first == ActorId) return P.second;
    return 0;
}

// ============================================================================
// GPU: entity ids on static and ISM entities, counted on a minimal graph
// ============================================================================

// Three 2 m boxes and one ISM instance 15 m in front of a ray grid: actors A (CARLA id 101), B (202) and the ISM's owner
// (404) get object ids, C is no CARLA actor (unattributed). Every hit inside a box carries that box's object id, and the
// counts per actor equal the hits inside each box. C's actor is then registered (303) and a refresh tags it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsEntityIdsTest, "CarlaRGL.ObjectHits.EntityIds",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsEntityIdsTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("rgl_entity_set_id loaded"), RGLDynLoader::IsEntityIdApiAvailable())) return false;
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    const FVector Base = BaseFor(85);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x0B1EC7), Base, 15000.0);
    FResolverScope Resolver(F.SM);

    AStaticMeshActor* A = F.Keep(SpawnMeshActor(World, Cube, Base + FVector(-400.f, 1500.f, 0.f), EComponentMobility::Movable, NAME_None, FVector(2.f)));
    AStaticMeshActor* B = F.Keep(SpawnMeshActor(World, Cube, Base + FVector(400.f, 1500.f, 0.f), EComponentMobility::Movable, NAME_None, FVector(2.f)));
    AStaticMeshActor* C = F.Keep(SpawnMeshActor(World, Cube, Base + FVector(0.f, 1500.f, 0.f), EComponentMobility::Movable, NAME_None, FVector(1.f)));
    AActor* IsmOwner = nullptr;
    UInstancedStaticMeshComponent* Ism = SpawnIsm(World, Cube, Base + FVector(800.f, 1500.f, 0.f), {FVector::ZeroVector}, IsmOwner, EComponentMobility::Movable);
    F.Keep(IsmOwner);
    if (!TestTrue(TEXT("actors"), A && B && C && Ism)) return false;
    Resolver.Ids.Add(A, 101u);
    Resolver.Ids.Add(B, 202u);
    Resolver.Ids.Add(IsmOwner, 404u);
    F.Sync();

    const int32 IdA = F.SM.GetObjectIdOfComponent_ForTest(A->GetStaticMeshComponent());
    const int32 IdB = F.SM.GetObjectIdOfComponent_ForTest(B->GetStaticMeshComponent());
    const int32 IdC = F.SM.GetObjectIdOfComponent_ForTest(C->GetStaticMeshComponent());
    const int32 IdD = F.SM.GetObjectIdOfComponent_ForTest(Ism);
    AddInfo(FString::Printf(TEXT("object ids A=%d B=%d C=%d ISM=%d"), IdA, IdB, IdC, IdD));
    TestTrue(TEXT("A, B and the ISM have distinct object ids"), IdA > 0 && IdB > 0 && IdD > 0 && IdA != IdB && IdA != IdD && IdB != IdD);
    TestEqual(TEXT("C is registered without an object id"), IdC, 0);
    const TArray<uint32>& Table = F.SM.GetObjectIdTable();
    TestTrue(TEXT("table maps the ids to the CARLA ids"), IdA > 0 && IdB > 0 && IdD > 0 && Table.Num() > FMath::Max3(IdA, IdB, IdD) &&
        Table[IdA] == 101u && Table[IdB] == 202u && Table[IdD] == 404u);

    const TArray<rgl_mat3x4f> Rays = GridRaysAlongY(Base, -600.f, 1000.f, -150.f, 150.f, 5.f);
    auto Check = [&](const TCHAR* Phase, uint32 ExpectedCId) {
        TArray<FVector> Xyz; TArray<int32> Ids; FString Err;
        if (!TestTrue(FString::Printf(TEXT("%s: trace %s"), Phase, *Err), TraceIds(Rays, Xyz, Ids, Err))) return;
        const FBox BA = BoxM(A->GetStaticMeshComponent()), BB = BoxM(B->GetStaticMeshComponent()),
                   BC = BoxM(C->GetStaticMeshComponent()), BD = BoxM(Ism);
        int32 InA = 0, InB = 0, InC = 0, InD = 0, Wrong = 0;
        const int32 CId = F.SM.GetObjectIdOfComponent_ForTest(C->GetStaticMeshComponent());
        for (int32 i = 0; i < Xyz.Num(); ++i)
        {
            const int32 Id = Ids[i];
            if (BA.IsInside(Xyz[i])) { ++InA; Wrong += Id != IdA; }
            else if (BB.IsInside(Xyz[i])) { ++InB; Wrong += Id != IdB; }
            else if (BC.IsInside(Xyz[i])) { ++InC; Wrong += (CId > 0 ? Id != CId : Id != RGL_DEFAULT_ENTITY_ID); }
            else if (BD.IsInside(Xyz[i])) { ++InD; Wrong += Id != IdD; }
        }
        std::vector<uint32_t> Scratch; RGLObjectHits::Counts Counts;
        const TArray<uint32>& T = F.SM.GetObjectIdTable();
        RGLObjectHits::Count(Ids.GetData(), Ids.Num(), T.GetData(), T.Num(), Scratch, Counts);
        AddInfo(FString::Printf(TEXT("%s: hits=%d A=%d B=%d C=%d ISM=%d wrong_ids=%d counted A=%u B=%u C=%u ISM=%u unattributed=%u"),
            Phase, Xyz.Num(), InA, InB, InC, InD, Wrong, HitsOf(Counts, 101), HitsOf(Counts, 202), HitsOf(Counts, ExpectedCId),
            HitsOf(Counts, 404), Counts.Unattributed));
        TestTrue(FString::Printf(TEXT("%s: >= 1000 hits on A and B, >= 300 on C and the ISM"), Phase), InA >= 1000 && InB >= 1000 && InC >= 300 && InD >= 300);
        TestEqual(FString::Printf(TEXT("%s: every hit carries its box's id"), Phase), Wrong, 0);
        TestEqual(FString::Printf(TEXT("%s: counted A"), Phase), static_cast<int32>(HitsOf(Counts, 101)), InA);
        TestEqual(FString::Printf(TEXT("%s: counted B"), Phase), static_cast<int32>(HitsOf(Counts, 202)), InB);
        TestEqual(FString::Printf(TEXT("%s: counted ISM"), Phase), static_cast<int32>(HitsOf(Counts, 404)), InD);
        if (ExpectedCId) TestEqual(FString::Printf(TEXT("%s: counted C"), Phase), static_cast<int32>(HitsOf(Counts, ExpectedCId)), InC);
        TestEqual(FString::Printf(TEXT("%s: total"), Phase), static_cast<int32>(Counts.Total), Xyz.Num());
        TestEqual(FString::Printf(TEXT("%s: unattributed = the rest"), Phase), static_cast<int32>(Counts.Unattributed),
            Xyz.Num() - InA - InB - InD - (ExpectedCId ? InC : 0));
    };
    Check(TEXT("before"), 0);

    // C's actor is registered later: a refresh tags its existing entity once (no new entity).
    Resolver.Ids.Add(C, 303u);
    F.SM.RefreshObjectIds_ForTest();
    const int32 IdC2 = F.SM.GetObjectIdOfComponent_ForTest(C->GetStaticMeshComponent());
    TestTrue(TEXT("C tagged after its registration"), IdC2 > 0 && F.SM.GetObjectIdTable().IsValidIndex(IdC2) &&
        F.SM.GetObjectIdTable()[IdC2] == 303u);
    Check(TEXT("after refresh"), 303u);
    TestEqual(TEXT("A keeps its id"), F.SM.GetObjectIdOfComponent_ForTest(A->GetStaticMeshComponent()), IdA);

    // Coverage: entity counts per CARLA actor.
    TMap<uint32, FRGLActorCoverage> Coverage;
    F.SM.GetActorCoverage(Coverage);
    TestTrue(TEXT("coverage A: 1 entity, no skeletal"), Coverage.Contains(101u) && Coverage[101u].Entities == 1 && !Coverage[101u].bSkeletalExpected);
    TestTrue(TEXT("coverage ISM owner: 1 entity"), Coverage.Contains(404u) && Coverage[404u].Entities == 1);
    TestTrue(TEXT("coverage C after refresh"), Coverage.Contains(303u) && Coverage[303u].Entities == 1);
    return true;
}

// ============================================================================
// GPU: skeletal ids, coverage and the budget raise
// ============================================================================

static const TCHAR* kWalkerSK = TEXT("/Game/Carla/Static/Pedestrian/AfroF01_G2/SK_AfroF01_A_G2.SK_AfroF01_A_G2");

// A walker pawn (CARLA id 55) 20 m in front of a ray grid: its skeletal entity carries the object id, also after the
// entity is destroyed by a failed pose and created again. Coverage reports the skeletal component expected and complete,
// incomplete while the pose fails or the budget (MaxEntities 0) leaves it out; a counting sensor raises the budget back.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsSkeletalTest, "CarlaRGL.ObjectHits.Skeletal",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsSkeletalTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("rgl_entity_set_id loaded"), RGLDynLoader::IsEntityIdApiAvailable())) return false;
    USkeletalMesh* Mesh = LoadObject<USkeletalMesh>(nullptr, kWalkerSK); if (!TestNotNull(TEXT("walker SK"), Mesh)) return false;
    FCVarGuard EnableGuard(TEXT("rgl.SkeletalMesh.Enable"));
    FCVarGuard MaxGuard(TEXT("rgl.SkeletalMesh.MaxEntities"));
    FCVarGuard CapGuard(TEXT("rgl.SkeletalMesh.MaxEntitiesWhenCounting"));
    FCVarGuard FailGuard(TEXT("rgl.SkeletalMesh.Debug.ForcePoseFailure"));
    SetCVar(TEXT("rgl.SkeletalMesh.Enable"), 1);
    SetCVar(TEXT("rgl.SkeletalMesh.MaxEntities"), 64);

    const FVector Base = BaseFor(86);
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    FResolverScope Resolver(SM);
    APawn* P = World->SpawnActor<APawn>(APawn::StaticClass(), FTransform::Identity);
    USkeletalMeshComponent* Comp = NewObject<USkeletalMeshComponent>(P);
    P->SetRootComponent(Comp); Comp->SetSkeletalMeshAsset(Mesh); Comp->RegisterComponent();
    P->SetActorLocation(Base + FVector(0.f, 2000.f, 0.f)); Comp->RefreshBoneTransforms();
    Resolver.Ids.Add(P, 55u);

    const void* Sensor = reinterpret_cast<const void*>(0x0B1EC8);
    double T = 16000.0;
    SM.RegisterSensor(Sensor, Base, 10000.f, T);
    SM.SetSensorAuditRange(Sensor, 8000.f);
    auto Step = [&]() { T += 0.05; SM.RegisterSensor(Sensor, Base, 10000.f, T); SM.SyncSkeletalNow_ForTest(World, T); SM.UpdateSkeletalPosesNow_ForTest(T); };
    Step();
    const int32 Id = SM.GetObjectIdOfComponent_ForTest(Comp);
    TestTrue(TEXT("walker registered with an object id"), Id > 0 && SM.GetObjectIdTable().IsValidIndex(Id) && SM.GetObjectIdTable()[Id] == 55u);

    const TArray<rgl_mat3x4f> Rays = GridRaysAlongY(Base, -100.f, 100.f, -100.f, 120.f, 2.f);
    auto CountWalker = [&](const TCHAR* Phase, int32& OutHits, int32& OutWalker) {
        TArray<FVector> Xyz; TArray<int32> Ids; FString Err;
        OutHits = OutWalker = 0;
        if (!TestTrue(FString::Printf(TEXT("%s: trace %s"), Phase, *Err), TraceIds(Rays, Xyz, Ids, Err))) return;
        std::vector<uint32_t> Scratch; RGLObjectHits::Counts Counts;
        const TArray<uint32>& Table = SM.GetObjectIdTable();
        RGLObjectHits::Count(Ids.GetData(), Ids.Num(), Table.GetData(), Table.Num(), Scratch, Counts);
        OutHits = Xyz.Num();
        OutWalker = static_cast<int32>(HitsOf(Counts, 55u));
        AddInfo(FString::Printf(TEXT("%s: hits=%d walker=%d unattributed=%u"), Phase, OutHits, OutWalker, Counts.Unattributed));
    };
    auto Coverage55 = [&]() { TMap<uint32, FRGLActorCoverage> C; SM.GetActorCoverage(C); return C.FindRef(55u); };

    int32 Hits = 0, Walker = 0;
    CountWalker(TEXT("posed"), Hits, Walker);
    TestTrue(TEXT("posed: >= 100 hits, all on the walker"), Hits >= 100 && Walker == Hits);
    FRGLActorCoverage Cov = Coverage55();
    TestTrue(TEXT("posed: coverage expected and complete"), Cov.Entities == 1 && Cov.bSkeletalExpected && Cov.bSkeletalComplete);

    SetCVar(TEXT("rgl.SkeletalMesh.Debug.ForcePoseFailure"), 1);
    Step();
    Cov = Coverage55();
    TestTrue(TEXT("pose failed: entity gone, coverage incomplete"), SM.GetSkeletalLiveEntityCount_ForTest() == 0 ||
        (Cov.Entities == 0 && Cov.bSkeletalExpected && !Cov.bSkeletalComplete));
    TestTrue(TEXT("pose failed: expected, incomplete"), Cov.bSkeletalExpected && !Cov.bSkeletalComplete);
    SetCVar(TEXT("rgl.SkeletalMesh.Debug.ForcePoseFailure"), 0);
    Step();
    CountWalker(TEXT("recreated"), Hits, Walker);
    TestTrue(TEXT("recreated entity keeps the object id"), Hits >= 100 && Walker == Hits);

    // Budget 0: the walker leaves the scene; coverage says expected but incomplete.
    SetCVar(TEXT("rgl.SkeletalMesh.MaxEntities"), 0);
    SetCVar(TEXT("rgl.SkeletalMesh.MaxEntitiesWhenCounting"), 8);
    Step();
    Cov = Coverage55();
    TestTrue(TEXT("over budget: not registered, coverage incomplete"), !SM.IsSkeletalRegistered_ForTest(Comp) && Cov.bSkeletalExpected && !Cov.bSkeletalComplete);
    FRGLSceneDiagnostics Diag;
    SM.GetSceneDiagnostics(Diag);
    TestTrue(FString::Printf(TEXT("diagnostics: budget %d, candidates %d"), Diag.SkeletalBudget, Diag.SkeletalCandidates),
        Diag.SkeletalBudget == 0 && Diag.SkeletalCandidates >= 1);

    // A counting sensor whose range holds the walker raises the budget (cap 8).
    SM.SetSensorCountsObjects(Sensor, true);
    Step();
    Cov = Coverage55();
    TestTrue(FString::Printf(TEXT("counting: raised budget %d registers the walker"), SM.GetEffectiveSkeletalBudget_ForTest()),
        SM.IsSkeletalRegistered_ForTest(Comp) && SM.GetEffectiveSkeletalBudget_ForTest() >= 1 && SM.GetEffectiveSkeletalBudget_ForTest() <= 8 &&
        Cov.bSkeletalComplete);
    // Out of every counting sensor's range (80 m) the raise does not cover it.
    SM.SetSensorAuditRange(Sensor, 1000.f);
    Step();
    TestFalse(TEXT("counting, walker beyond the range: not raised for it"), SM.IsSkeletalRegistered_ForTest(Comp));

    P->Destroy();
    SM.UnregisterSensor(Sensor);
    return true;
}

// ============================================================================
// GPU: sessions (full resolution counting, visibility-only)
// ============================================================================

static FRGLSessionConfig LidarConfig(bool bVisibility, float Ratio = 0.1f, const TCHAR* Sampling = TEXT("lattice"))
{
    FRGLSessionConfig Config;
    Config.LidarDesc.Channels = 32;
    Config.LidarDesc.Range = 5000.f;              // 50 m (cm)
    Config.LidarDesc.PointsPerSecond = 115200;    // 360 steps of 1 degree per 0.1 s
    Config.LidarDesc.RotationFrequency = 10.f;
    Config.LidarDesc.UpperFovLimit = 10.f;
    Config.LidarDesc.LowerFovLimit = -10.f;
    Config.LidarDesc.HorizontalFov = 360.f;
    Config.SensorName = FString::Printf(TEXT("TestLidar_%s_%s_%.2f"), bVisibility ? TEXT("vis") : TEXT("full"), Sampling, Ratio);
    Config.bVisibilityOnly = bVisibility;
    Config.VisibilityRayRatio = Ratio;
    Config.VisibilitySampling = Sampling;
    return Config;
}

static bool SameHits(const FRGLObjectHits& A, const FRGLObjectHits& B)
{
    if (A.TotalHits != B.TotalHits || A.UnattributedHits != B.UnattributedHits || A.HitsByActorId.Num() != B.HitsByActorId.Num()) return false;
    for (const auto& Pair : A.HitsByActorId) if (B.HitsByActorId.FindRef(Pair.Key) != Pair.Value) return false;
    return true;
}

// One sensor 300 m up with four boxes around it (CARLA ids 1001-1003, one box no actor). A full-resolution session counts
// after SetObjectHitCounting: its total equals the points it emits, the boxes' counts are those of a visibility-only
// session that traces every ray (ratio 1), and the subsets trace exactly the rays their sampling selects. All sessions
// of the frame report the same frame and scene time. Counting off: no new capture.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsSessionsTest, "CarlaRGL.ObjectHits.Sessions",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsSessionsTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    if (!TestTrue(TEXT("rgl_entity_set_id loaded"), RGLDynLoader::IsEntityIdApiAvailable())) return false;
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    // The two rejected sessions of each case log an error each (ratio 0, unknown sampling).
    AddExpectedError(TEXT("visibility-only session rejected"), EAutomationExpectedErrorFlags::Contains, 2);
    const FString Dir = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("Automation"), TEXT("RGLObjectHits")));
    IFileManager::Get().DeleteDirectory(*Dir, false, true);
    FStringCVarGuard DumpGuard(TEXT("rgl.Debug.ObjectHitsDumpDir"));
    IConsoleManager::Get().FindConsoleVariable(TEXT("rgl.Debug.ObjectHitsDumpDir"))->Set(*Dir, ECVF_SetByCode);

    const FVector SensorCm = BaseFor(87);
    FRGLSceneManager& SM = FRGLSceneManager::GetInstance(World);
    FResolverScope Resolver(SM);
    TArray<AActor*> Spawned;
    const FVector Offsets[] = {FVector(1500.f, 0.f, 0.f), FVector(-1200.f, 300.f, 0.f), FVector(0.f, 2000.f, 100.f), FVector(0.f, -900.f, -50.f)};
    for (int32 i = 0; i < 4; ++i)
    {
        AStaticMeshActor* Box = SpawnMeshActor(World, Cube, SensorCm + Offsets[i], EComponentMobility::Movable, NAME_None, FVector(2.f + i));
        Spawned.Add(Box);
        if (Box && i < 3) Resolver.Ids.Add(Box, 1001u + i);
    }
    const double T = 17000.0;
    const FTransform SensorTf(FRotator::ZeroRotator, SensorCm);

    auto RunCase = [&](const TCHAR* Timing) {
        FRGLBackendImpl Backend;
        Backend.SetSimulationTime(T);
        FRGLSessionHandle Full = Backend.CreateSession(LidarConfig(false, 1.f, TEXT("lattice")), World);
        FRGLSessionHandle Off = Backend.CreateSession(LidarConfig(false, 1.f, TEXT("lattice")), World);
        FRGLSessionHandle VisAll = Backend.CreateSession(LidarConfig(true, 1.f, TEXT("lattice")), World);
        FRGLSessionHandle VisLat = Backend.CreateSession(LidarConfig(true, 0.1f, TEXT("lattice")), World);
        FRGLSessionHandle VisAz = Backend.CreateSession(LidarConfig(true, 0.1f, TEXT("azimuth")), World);
        FRGLSessionHandle VisCh = Backend.CreateSession(LidarConfig(true, 0.1f, TEXT("channel")), World);
        FRGLSessionHandle Bad = Backend.CreateSession(LidarConfig(true, 0.f, TEXT("lattice")), World);
        FRGLSessionHandle BadS = Backend.CreateSession(LidarConfig(true, 0.1f, TEXT("random")), World);
        TestNull(FString::Printf(TEXT("%s: ratio 0 rejected"), Timing), Bad);
        TestNull(FString::Printf(TEXT("%s: unknown sampling rejected"), Timing), BadS);
        if (!TestTrue(FString::Printf(TEXT("%s: sessions"), Timing), Full && Off && VisAll && VisLat && VisAz && VisCh)) return;
        Backend.SetObjectHitCounting(Full, true);

        // The boxes in the scene whatever Update()'s once-per-frame guard decides inside Tick().
        SM.RegisterSensor(Full, SensorCm, 7000.f, T);
        SM.SyncStaticNow_ForTest(World, T);
        SM.AllowUpdateThisFrame_ForTest();

        float Angle[6] = {};
        const FRGLSessionHandle All[] = {Full, Off, VisAll, VisLat, VisAz, VisCh};
        FRGLTickResult FullResult;
        for (int32 i = 0; i < 6; ++i)
        {
            FRGLTickResult R = Backend.Tick(All[i], SensorTf, 0.1f, Angle[i], /*bNeedResults=*/i < 2, false);
            if (i == 0) FullResult = R;
        }
        FRGLObjectHits HFull, HOff, HAll, HLat, HAz, HCh;
        TestFalse(FString::Printf(TEXT("%s: counting off: no object hits"), Timing), Backend.GetObjectHits(Off, HOff));
        if (!TestTrue(FString::Printf(TEXT("%s: object hits"), Timing), Backend.GetObjectHits(Full, HFull) && Backend.GetObjectHits(VisAll, HAll) &&
            Backend.GetObjectHits(VisLat, HLat) && Backend.GetObjectHits(VisAz, HAz) && Backend.GetObjectHits(VisCh, HCh))) return;
        AddInfo(FString::Printf(TEXT("%s: full total=%u emitted=%d unattributed=%u actors=%d; vis(1.0) total=%u; lattice %u/%d, azimuth %u/%d, channel %u/%d rays"),
            Timing, HFull.TotalHits, FullResult.TotalHits, HFull.UnattributedHits, HFull.HitsByActorId.Num(), HAll.TotalHits,
            HLat.TotalHits, HLat.RaysCast, HAz.TotalHits, HAz.RaysCast, HCh.TotalHits, HCh.RaysCast));
        TestTrue(FString::Printf(TEXT("%s: sources"), Timing), HFull.Source == ERGLObjectHitSource::FullResolution && HLat.Source == ERGLObjectHitSource::Lightweight);
        TestEqual(FString::Printf(TEXT("%s: counted total = emitted points"), Timing), static_cast<int32>(HFull.TotalHits), FullResult.TotalHits);
        TestTrue(FString::Printf(TEXT("%s: three boxes counted"), Timing), HFull.HitsByActorId.Num() == 3 &&
            HFull.HitsByActorId.FindRef(1001u) > 0 && HFull.HitsByActorId.FindRef(1002u) > 0 && HFull.HitsByActorId.FindRef(1003u) > 0);
        TestTrue(FString::Printf(TEXT("%s: the box of no actor is unattributed"), Timing), HFull.UnattributedHits > 0);
        TestTrue(FString::Printf(TEXT("%s: visibility ratio 1 = full resolution"), Timing), SameHits(HFull, HAll));
        TestEqual(FString::Printf(TEXT("%s: full rays"), Timing), HFull.RaysCast, 360 * 32);
        TestTrue(FString::Printf(TEXT("%s: rays of the pattern"), Timing), HFull.RaysFullPattern == 360 * 32 && HAll.RaysCast == 360 * 32 &&
            HLat.RaysFullPattern == 360 * 32);
        TestEqual(FString::Printf(TEXT("%s: lattice rays"), Timing), HLat.RaysCast, 1152);
        TestEqual(FString::Printf(TEXT("%s: azimuth rays"), Timing), HAz.RaysCast, 1152);
        TestEqual(FString::Printf(TEXT("%s: channel rays (4 of 32 rings)"), Timing), HCh.RaysCast, 1440);
        TestTrue(FString::Printf(TEXT("%s: subsets see fewer returns"), Timing), HLat.TotalHits < HFull.TotalHits && HAz.TotalHits < HFull.TotalHits &&
            HCh.TotalHits < HFull.TotalHits && HLat.TotalHits > 0);
        // The lattice subset's count per actor stays within 50% of full / 10 for these large boxes.
        for (const auto& Pair : HFull.HitsByActorId)
        {
            const double Est = 10.0 * HLat.HitsByActorId.FindRef(Pair.Key);
            TestTrue(FString::Printf(TEXT("%s: lattice estimate of %u: %.0f vs %u"), Timing, Pair.Key, Est, Pair.Value),
                FMath::Abs(Est - Pair.Value) <= 0.5 * Pair.Value);
        }
        bool bSameFrame = true;
        for (const FRGLObjectHits* H : {&HAll, &HLat, &HAz, &HCh}) bSameFrame &= H->Frame == HFull.Frame && H->SceneTimeSeconds == HFull.SceneTimeSeconds;
        TestTrue(FString::Printf(TEXT("%s: one frame, one scene time"), Timing), bSameFrame && FMath::IsNearlyEqual(HFull.SceneTimeSeconds, T));

        // Counting off: the latest capture stays, a new tick adds none.
        Backend.SetObjectHitCounting(Full, false);
        SM.AllowUpdateThisFrame_ForTest();
        Backend.Tick(Full, SensorTf, 0.1f, Angle[0], false, false);
        FRGLObjectHits After;
        TestTrue(FString::Printf(TEXT("%s: off keeps the latest"), Timing), Backend.GetObjectHits(Full, After) && SameHits(After, HFull) && After.Frame == HFull.Frame);
        for (FRGLSessionHandle H : All) Backend.DestroySession(H);
    };
    RunCase(TEXT("firing"));

    // The dump: one line per counted capture; emitted equals total for full-resolution lines.
    TArray<FString> Lines;
    const FString Path = FPaths::Combine(Dir, FString::Printf(TEXT("object_hits_%d.jsonl"), static_cast<int>(getpid())));
    TestTrue(TEXT("dump written"), FFileHelper::LoadFileToStringArray(Lines, *Path));
    int32 FullLines = 0, LightLines = 0, Mismatch = 0;
    for (const FString& L : Lines)
    {
        if (!L.Contains(TEXT("TestLidar_"))) continue;
        if (L.Contains(TEXT("\"source\":\"full_resolution\"")))
        {
            ++FullLines;
            FString Total, Emitted;
            L.Split(TEXT("\"total\":"), nullptr, &Total); L.Split(TEXT("\"emitted\":"), nullptr, &Emitted);
            Mismatch += FCString::Atoi(*Total) != FCString::Atoi(*Emitted);
        }
        else if (L.Contains(TEXT("\"source\":\"lightweight\""))) ++LightLines;
    }
    AddInfo(FString::Printf(TEXT("dump: %s full=%d lightweight=%d"), *Path, FullLines, LightLines));
    TestEqual(TEXT("dump: one full-resolution line"), FullLines, 1);
    TestEqual(TEXT("dump: four lightweight lines"), LightLines, 4);
    TestEqual(TEXT("dump: emitted = total"), Mismatch, 0);

    for (AActor* A : Spawned) if (IsValid(A)) A->Destroy();
    SM.SyncStaticNow_ForTest(World, T + 1.0);
    return true;
}

// ============================================================================
// RequestSync and the scene diagnostics
// ============================================================================

// A box spawned after a sync stays out of the scene until the next periodic sync; RequestSync makes the next Update scan
// at once (trigger=request), once.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FObjectHitsRequestSyncTest, "CarlaRGL.ObjectHits.RequestSync",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)
bool FObjectHitsRequestSyncTest::RunTest(const FString& Parameters)
{
    UWorld* World = GetGameWorld(); if (!TestNotNull(TEXT("game world"), World)) return false;
    UStaticMesh* Cube = LoadMeshReady(kCube); if (!TestNotNull(TEXT("cube"), Cube)) return false;
    FCVarGuard ClockGuard(TEXT("rgl.Scene.SyncClock"));
    FFloatCVarGuard IntervalGuard(TEXT("rgl.Scene.SyncIntervalSeconds"));
    SetCVar(TEXT("rgl.Scene.SyncClock"), 1);
    SetFloatCVar(TEXT("rgl.Scene.SyncIntervalSeconds"), 1.0f);
    const FVector Base = BaseFor(88);
    FAuditFixture F(World, reinterpret_cast<const void*>(0x0B1EC9), Base, 18000.0);
    F.SM.Update_ForTest(World, F.T);   // first Update with this sensor: init sync
    const int32 Syncs0 = F.SM.SyncCount_ForTest;
    FRGLSceneDiagnostics Diag;
    F.SM.GetSceneDiagnostics(Diag);
    TestTrue(FString::Printf(TEXT("diagnostics valid, last sync %.3f"), Diag.LastFullSyncSceneTime), Diag.bValid && FMath::IsNearlyEqual(Diag.LastFullSyncSceneTime, F.T));

    AStaticMeshActor* Box = F.Keep(SpawnMeshActor(World, Cube, Base + FVector(1000.f, 0.f, 0.f), EComponentMobility::Movable));
    F.T += 0.05; F.Refresh(); F.SM.Update_ForTest(World, F.T);
    TestEqual(TEXT("no sync due: not registered"), F.SM.IsEntityRegistered_ForTest(Box->GetStaticMeshComponent()), false);
    F.SM.RequestSync();
    F.SM.RequestSync();   // two requests, one scan
    F.T += 0.05; F.Refresh(); F.SM.Update_ForTest(World, F.T);
    TestTrue(TEXT("requested sync registered it"), F.SM.IsEntityRegistered_ForTest(Box->GetStaticMeshComponent()));
    TestEqual(TEXT("trigger=request"), F.SM.LastSyncTrigger_ForTest, FString(TEXT("request")));
    TestEqual(TEXT("one sync"), F.SM.SyncCount_ForTest, Syncs0 + 1);
    AddInfo(F.SM.LastSyncLine_ForTest);
    F.T += 0.05; F.Refresh(); F.SM.Update_ForTest(World, F.T);
    TestEqual(TEXT("the request is consumed"), F.SM.SyncCount_ForTest, Syncs0 + 1);
    F.SM.GetSceneDiagnostics(Diag);
    TestTrue(TEXT("last sync time"), FMath::IsNearlyEqual(Diag.LastFullSyncSceneTime, F.T - 0.05));
    return true;
}
}   // namespace RGLObjectHitsTests
#endif
