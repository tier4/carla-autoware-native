// In-process UDP rig. Included only by RGLLidar.cpp on Linux.
#pragma once
#include "Misc/Paths.h"
#include "Async/Async.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include <type_traits>
#include <cstdlib>
#include "EngineUtils.h"
#include "GameFramework/WorldSettings.h"
#include "Carla/Game/Tagger.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Chaos/TriangleMeshImplicitObject.h"
#include "StaticMeshResources.h"

#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "Rendering/SkeletalMeshRenderData.h"
#include "Rendering/SkinWeightVertexBuffer.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "Carla/Sensor/IMUSubstepCallback.h"
#include "taiga_lidar.hpp"
#include <dlfcn.h>
namespace TglRig
{
static bool Enabled()
{
  static const bool Selected = FParse::Param(FCommandLine::Get(), TEXT("tgl"));
  return Selected;
}
static FString Root()
{
  return FPaths::ConvertRelativePathToFull(FPaths::ProjectPluginsDir() / TEXT("Carla/ThirdParty/TGL"));
}
using Vertices = TArray<FVector3f>;
static_assert(sizeof(FVector3f) == 12);
static const float *Raw(const Vertices &V) { return V.Num() ? &V[0].X : nullptr; }

// Use the solved rigid-body pose at each physics substep, independently of
// whether the vehicle has an IMU. No actor or SDK calls on the physics thread.
struct PoseOutput : Chaos::FSimCallbackOutput
{
  TArray<FTransform> Poses;
  bool Valid = true;
  void Reset()
  {
    Poses.Reset();
    Valid = true;
  }
};
class PoseCallback final : public Chaos::TSimCallbackObject<FIMUSubstepInput, PoseOutput,
                                                            Chaos::ESimCallbackOptions::Presimulate |
                                                                Chaos::ESimCallbackOptions::PostSolve>
{
public:
  FName GetFNameForStatId() const override
  {
    static const FLazyName Name("TglPoseCallback");
    return Name;
  }

private:
  // Presimulate is required for solver registration. The default hook asserts.
  void OnPreSimulate_Internal() override {}
  void OnPostSolve_Internal() override
  {
    const auto *In = GetConsumerInput_Internal();
    if (!In || !In->Proxy || !In->Proxy->GetPhysicsThreadAPI())
      return;
    auto *Particle = In->Proxy->GetHandle_LowLevel();
    auto *Rigid = Particle ? Particle->CastToRigidParticle() : nullptr;
    if (!Rigid)
      return;
    auto &Out = GetProducerOutputData_Internal();
    Out.Valid &= FMath::IsNearlyEqual(float(GetDeltaTime_Internal()), .00025f, 1.e-8f);
    Out.Poses.Emplace(FQuat(Rigid->GetQ()), FVector(Rigid->GetP()));
  }
};

struct Entry
{
  Vertices V;
  FVector Center;
  uint64 Id = 0;
  int32 Triangles = 0;
  FQuat Rotation;
  FVector Scale;
  TWeakObjectPtr<UObject> Asset;
};
struct Session
{
  TaigaLidar *Handle = nullptr;
  decltype(&taiga_lidar_create_continuous) Create;
  decltype(&taiga_lidar_destroy) Destroy;
  decltype(&taiga_lidar_last_error) Error;
  decltype(&taiga_lidar_set_scene) Static;
  decltype(&taiga_lidar_set_skinned_instances) Dynamic;
  bool Table = FParse::Param(FCommandLine::Get(), TEXT("tgl-reflectivity"));
  decltype(&taiga_lidar_set_reflectivity) Calibrate;
  decltype(&taiga_lidar_step_motion) Step;
  TWeakObjectPtr<AActor> Owner;
  TWeakObjectPtr<AActor> Ego;
  TMap<TWeakObjectPtr<UMeshComponent>, Entry> Last;
  TArray<TaigaLidarInstance> Instances;
  TArray<TaigaLidarSkin> Bindings;
  TArray<uint8> MovingLabels;
  TArray<FMatrix44f> Matrices;
  uint64 NextID = 1;
  PoseCallback *Callback = nullptr;
  TWeakObjectPtr<UWorld> PhysicsWorld;
  TArray<FTransform> Frame;
  bool SubmitBody()
  {
    if (!Ego.IsValid())
      return false;
    auto *Component = Cast<UPrimitiveComponent>(Ego->GetRootComponent());
    auto *Body = Component ? Component->GetBodyInstance() : nullptr;
    if (!Body || !Body->IsValidBodyInstance() || !Body->IsInstanceSimulatingPhysics())
      return false;
    auto *Input = Callback->GetProducerInputData_External();
    if (!Input)
      return false;
    Input->Proxy = static_cast<Chaos::FSingleParticlePhysicsProxy *>(Body->GetPhysicsActorHandle());
    return Input->Proxy != nullptr;
  }
  FVector Origin;
  // Rebase in double precision, then convert UE centimetres to right-handed metres.
  FVector3f Convert(const FVector &V) const
  {
    auto D = V - Origin;
    return FVector3f(D.X * .01, -D.Y * .01, D.Z * .01);
  }
  FString Config;
  FVector3f BaseOffset = FVector3f::ZeroVector;
  uint8 EgoClass = 0;
  TArray<FVector3f> Pos;
  TArray<FQuat4f> Rot;
  // Temporal samples per millisecond window, independent of rig size.
  static constexpr int32 Knots = 8;
  TArray<TaigaLidarPose> Window;
  TArray<TaigaLidarPose> History, Scan;
  TFuture<bool> Pending;

  bool Drain()
  {
    return !Pending.IsValid() || Pending.Consume();
  }

  bool Trace(const TArray<TaigaLidarPose> &Samples, int32 At, int64 Ms)
  {
    for (int i = 0; i < Pos.Num(); ++i)
      for (int j = 0; j < Knots; ++j)
        Window[Knots * i + j] = Samples[(At + j) * Pos.Num() + i];
    return Check(Step(Handle, Ms, 250000, Window.GetData(), Pos.Num()));
  }

  static bool ReadNumbers(const FString &Line, float *Values, int32 Count, bool Named)
  {
    TArray<FString> Fields;
    Line.ParseIntoArrayWS(Fields);
    if (Fields.Num() != Count + int32(Named))
      return false;
    for (int32 i = 0; i < Count; ++i)
    {
      FTCHARToUTF8 Field(*Fields[i]);
      char *Tail = nullptr;
      Values[i] = std::strtof(Field.Get(), &Tail);
      if (Tail == Field.Get() || *Tail || !FMath::IsFinite(Values[i]))
        return false;
    }
    return true;
  }

  bool LoadProfile()
  {
    if (!FParse::Value(FCommandLine::Get(), TEXT("tgl-config="), Config) || Config.IsEmpty())
      return false;
    Config = FPaths::ConvertRelativePathToFull(Config);
    TArray<FString> Lines, Files;
    IFileManager::Get().FindFiles(Files, *(Config / TEXT("cfg/*.yaml")), true, false);
    if (Files.IsEmpty() ||
        !FFileHelper::LoadFileToStringArray(Lines, *(Config / TEXT("mounts.txt"))) ||
        Lines.Num() != Files.Num())
      return false;
    for (const FString &Line : Lines)
    {
      float V[6];
      if (!ReadNumbers(Line, V, 6, true))
        return false;
      Pos.Emplace(V[0], V[1], V[2]);
      Rot.Add(FQuat4f(FVector3f(0, 0, 1), V[5]) * FQuat4f(FVector3f(0, 1, 0), V[4]) *
              FQuat4f(FVector3f(1, 0, 0), V[3]));
    }
    Window.SetNumUninitialized(Knots * Pos.Num());
    if (Table)
    {
      FString Line;
      float V[4];
      if (!FFileHelper::LoadFileToString(Line, *(Config / TEXT("calibration.txt"))) ||
          !ReadNumbers(Line, V, 4, false) || V[3] < 0 || V[3] >= 12 || V[3] != int32(V[3]))
        return false;
      BaseOffset = FVector3f(V[0], V[1], V[2]);
      EgoClass = uint8(V[3]);
    }
    return true;
  }

  int64 Next = 0, LastEnd = 0;
  int32 Frames = 0;
  TMap<TWeakObjectPtr<USkinnedMeshComponent>, EVisibilityBasedAnimTickOption> OriginalTicks;
  struct SkinCache
  {
    TWeakObjectPtr<USkeletalMesh> Mesh;
    const FSkinWeightVertexBuffer *Weights = nullptr;
    TArray<uint32> Packed;
    uint32 Stride = 0;
    TArray<uint32> Indices;
    TArray<FMatrix44f> Pose;
  };
  TMap<TWeakObjectPtr<USkinnedMeshComponent>, SkinCache> Skins;


  bool Check(int Status)
  {
    if (Status)
      UE_LOG(LogCarla, Error, TEXT("TGL SDK: %s"), UTF8_TO_TCHAR(Error()));
    return Status == 0;
  }
  bool Initialize(AActor *Sensor)
  {
    Owner = Sensor;
    for (auto *A = Sensor->GetAttachParentActor(); A; A = A->GetAttachParentActor())
      if (A->IsA<APawn>())
        Ego = A;
    if (!Ego.IsValid())
    {
      UE_LOG(LogCarla, Error, TEXT("Attach the TGL rig to a vehicle"));
      return false;
    }
    Origin = Ego->GetActorLocation();
    PhysicsWorld = Sensor->GetWorld();
    auto *Scene = PhysicsWorld->GetPhysicsScene();
    if (!Scene || !Scene->GetSolver())
      return false;
    Callback = Scene->GetSolver()->CreateAndRegisterSimCallbackObject_External<PoseCallback>();
    if (!Callback || !SubmitBody())
    {
      UE_LOG(LogCarla, Error, TEXT("TGL requires a physics-enabled vehicle"));
      return false;
    }
    // Keep CUDA code resident across episodes. Only sessions own streams.
    static void *Lib = dlopen(TCHAR_TO_UTF8(*(Root() / TEXT("libtaiga_lidar.so"))), RTLD_NOW | RTLD_LOCAL);
    if (!Lib)
    {
      UE_LOG(LogCarla, Error, TEXT("TGL dlopen: %s"), UTF8_TO_TCHAR(dlerror()));
      return false;
    }
    bool Valid = true;
    auto Load = [&](auto &Fn, const char *Name)
    {
      Fn = reinterpret_cast<std::remove_reference_t<decltype(Fn)>>(dlsym(Lib, Name));
      if (!Fn)
      {
        UE_LOG(LogCarla, Error, TEXT("Missing TGL export %s"), UTF8_TO_TCHAR(Name));
        Valid = false;
      }
    };
    Load(Create, FParse::Param(FCommandLine::Get(), TEXT("tgl-unpaced"))
                     ? "taiga_lidar_create_unpaced" : "taiga_lidar_create_continuous");
    Load(Destroy, "taiga_lidar_destroy");
    Load(Error, "taiga_lidar_last_error");
    Load(Static, "taiga_lidar_set_scene");
    Load(Dynamic, "taiga_lidar_set_skinned_instances");
    if (Table)
    {
      Load(Calibrate, "taiga_lidar_set_reflectivity");
    }
    Load(Step, "taiga_lidar_step_motion");
    if (!Valid)
      return false;
    if (!LoadProfile())
    {
      UE_LOG(LogCarla, Error, TEXT("Missing or invalid external TGL profile (-tgl-config=...)"));
      return false;
    }
    Handle = Create(TCHAR_TO_UTF8(*(Config / TEXT("cfg"))));
    if (!Check(!Handle))
      return false;
    UE_LOG(LogCarla, Log, TEXT("TGL rig started (reflectivity=%d)"), int(Table));
    return true;
  }
  ~Session()
  {
    Drain();
    if (Callback && PhysicsWorld.IsValid())
    {
      auto *Scene = PhysicsWorld->GetPhysicsScene();
      if (Scene && Scene->GetSolver())
        Scene->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Callback);
    }
    for (auto &Pair : OriginalTicks)
      if (auto *C = Pair.Key.Get())
        C->VisibilityBasedAnimTickOption = Pair.Value;
    if (Handle)
      Destroy(Handle);
  }

  static uint8 MaterialClass(const FString &N, uint8 Fallback)
  {
    if (N.Contains(TEXT("Barrier")) || N.Contains(TEXT("Fence")) || N.Contains(TEXT("Lamp")) ||
        N.Contains(TEXT("Sign")) || N.Contains(TEXT("Bollard")))
      return 2;
    if (N.Contains(TEXT("Grass")) || N.Contains(TEXT("TreeAB")) || N.Contains(TEXT("Shrub")))
      return 11;
    if (N.Contains(TEXT("Pedestrian")) || N.Contains(TEXT("Pavin")) || N.Contains(TEXT("SideWalk")) ||
        N.Contains(TEXT("Curb")) || N.Contains(TEXT("paths_steps")))
      return 7;
    if (N.Contains(TEXT("Asphalt")) || N.Contains(TEXT("roads_")) || N.Contains(TEXT("TrafficLine")) ||
        N.Contains(TEXT("SecondRoad")) || N.Contains(TEXT("Road_Stripes")))
      return 1;
    if (N.Contains(TEXT("Soil")) || N.Contains(TEXT("Bicycle_Path")) || N.Contains(TEXT("paths_cycleway")) ||
        N == TEXT("Parking") || N == TEXT("Parking_001"))
      return 4;
    return Fallback;
  }
  void MeshVertices(UStaticMeshComponent *Comp, Vertices &V, bool Local = false,
                    TArray<uint8> *Labels = nullptr)
  {
    UStaticMesh *Mesh = Comp->GetStaticMesh();
    if (!Mesh || Mesh->GetName().Contains(TEXT("Sky")))
      return;
    TArray<uint8, TInlineAllocator<16>> Materials;
    uint8 Fallback = 2;
    if (Labels)
    {
      Fallback = Category(Comp, Comp->GetOwner(), false);
      for (int32 i = 0; i < Comp->GetNumMaterials(); ++i)
        Materials.Add(MaterialClass(GetNameSafe(Comp->GetMaterial(i)), Fallback));
    }
    auto *ISM = Cast<UInstancedStaticMeshComponent>(Comp);
    int32 InstanceCount = ISM ? ISM->GetInstanceCount() : 1;
    for (int32 j = 0; j < InstanceCount; ++j)
    {
      FTransform T = Local ? FTransform::Identity : Comp->GetComponentTransform();
      if (ISM && !ISM->GetInstanceTransform(j, T, !Local))
        continue;
      int32 Before = V.Num();
      auto emit = [&](const FVector &A, const FVector &B, const FVector &C)
      {
        V.Add(Local ? FVector3f(T.TransformPosition(A)) : Convert(T.TransformPosition(A)));
        V.Add(Local ? FVector3f(T.TransformPosition(B)) : Convert(T.TransformPosition(B)));
        V.Add(Local ? FVector3f(T.TransformPosition(C)) : Convert(T.TransformPosition(C)));
      };
      UBodySetup *Body = Mesh->GetBodySetup();
      if (Body)
        for (const auto &Tri : Body->TriMeshGeometries)
        {
          if (!Tri.IsValid())
            continue;
          const auto &P = Tri->Particles();
          const auto &E = Tri->Elements();
          auto copy = [&](const auto &Indices)
          {
            for (int32 i = 0; i < E.GetNumTriangles(); ++i)
            {
              if (Labels)
              {
                int32 Slot = Tri->GetMaterialIndex(i);
                Labels->Add(Materials.IsValidIndex(Slot) ? Materials[Slot] : Fallback);
              }
              const auto &I = Indices[i];
              emit(FVector(P.GetX(I[0])), FVector(P.GetX(I[1])), FVector(P.GetX(I[2])));
            }
          };
          if (E.RequiresLargeIndices())
            copy(E.GetLargeIndexBuffer());
          else
            copy(E.GetSmallIndexBuffer());
        }
      const auto *Data = Mesh->GetRenderData();
      if (V.Num() == Before && Data && Data->LODResources.Num())
      {
        const auto &Lod = Data->LODResources[0];
        const auto &B = Lod.VertexBuffers.PositionVertexBuffer;
        if (B.GetNumVertices() && B.GetStride() && (Mesh->bAllowCPUAccess || B.GetAllowCPUAccess()))
        {
          auto I = Lod.IndexBuffer.GetArrayView();
          if (Labels)
          {
            int32 At = Labels->AddUninitialized(I.Num() / 3);
            FMemory::Memset(Labels->GetData() + At, Fallback, I.Num() / 3);
            for (const auto &Section : Lod.Sections)
            {
              int32 Slot = Section.MaterialIndex;
              if (Materials.IsValidIndex(Slot) &&
                  Section.FirstIndex / 3 + Section.NumTriangles <= uint32(I.Num() / 3))
                FMemory::Memset(Labels->GetData() + At + Section.FirstIndex / 3, Materials[Slot],
                                Section.NumTriangles);
            }
          }
          for (int32 i = 0; i + 2 < I.Num(); i += 3)
            emit(FVector(B.VertexPosition(I[i])), FVector(B.VertexPosition(I[i + 1])),
                 FVector(B.VertexPosition(I[i + 2])));
        }
      }
    }
  }
  void Skin(USkinnedMeshComponent *Comp, TaigaLidarInstance &Item, TaigaLidarSkin &Binding)
  {
    auto *Mesh = Cast<USkeletalMesh>(Comp->GetSkinnedAsset());
    const auto *RD = Mesh ? Mesh->GetResourceForRendering() : nullptr;
    if (!RD || !RD->LODRenderData.Num() || !Comp->GetNumBones())
      return;
    const auto &LOD = RD->LODRenderData[0];
    auto *SW = LOD.GetSkinWeightVertexBuffer();
    if (!SW || !SW->GetDataVertexBuffer() || !SW->GetDataVertexBuffer()->GetWeightData() ||
        (SW->GetVariableBonesPerVertex() &&
         (!SW->GetLookupVertexBuffer() || !SW->GetLookupVertexBuffer()->GetLookupData())) ||
        !LOD.StaticVertexBuffers.PositionVertexBuffer.GetAllowCPUAccess() ||
        !LOD.MultiSizeIndexContainer.IsIndexBufferValid())
      return;
    const auto *I = LOD.MultiSizeIndexContainer.GetIndexBuffer();
    if (!I || !I->GetResourceDataSize() || SW->GetNumVertices() != LOD.GetNumVertices())
      return;
    Matrices.Reset();
    if (Comp->GetComponentSpaceTransforms().Num() < Mesh->GetRefBasesInvMatrix().Num())
      return;
    Comp->CacheRefToLocalMatrices(Matrices);
    if (Matrices.Num() < Mesh->GetRefSkeleton().GetRawBoneNum())
      return;
    auto &Cache = Skins.FindOrAdd(Comp);
    const auto &Positions = LOD.StaticVertexBuffers.PositionVertexBuffer;
    if (!Matrices.Num() || !Positions.GetNumVertices() || Positions.GetNumVertices() != LOD.GetNumVertices() ||
        Positions.GetStride() != sizeof(FVector3f))
      return;
    if (Cache.Mesh.Get() != Mesh || Cache.Weights != SW || Cache.Pose.Num() != Matrices.Num())
    {
      Item.reset = 1;
      Cache = SkinCache{};
      Cache.Mesh = Mesh;
      Cache.Weights = SW;
      const uint32 MaxWeights = SW->GetMaxBoneInfluences();
      // Compact rigid sections to one word per vertex. Keep the complete
      // influence order for blended vertices, including variable-weight LODs.
      for (const auto &S : LOD.RenderSections)
        if (!S.bDisabled)
          Cache.Stride = FMath::Max(Cache.Stride, uint32(S.MaxBoneInfluences));
      if (!Cache.Stride || Cache.Stride > MaxWeights ||
          uint64(Cache.Stride) * LOD.GetNumVertices() > MAX_int32)
      {
        Skins.Remove(Comp);
        return;
      }
      Cache.Packed.SetNumZeroed(Cache.Stride * LOD.GetNumVertices());
      Cache.Indices.Reserve(I->Num());
      for (const auto &S : LOD.RenderSections)
      {
        if (S.bDisabled)
          continue;
        if (uint64(S.BaseIndex) + 3ull * S.NumTriangles > uint64(I->Num()))
        {
          Skins.Remove(Comp);
          return;
        }
        const uint32 Base = S.GetVertexBufferIndex();
        if (uint64(Base) + S.NumVertices > LOD.GetNumVertices())
        {
          Skins.Remove(Comp);
          return;
        }
        for (uint32 v = Base; v < Base + S.NumVertices; ++v)
        {
          for (uint32 j = 0; j < uint32(S.MaxBoneInfluences); ++j)
          {
            const uint32 Weight = SW->GetBoneWeight(v, j);
            if (!Weight)
              continue;
            const int32 Bone = SW->GetBoneIndex(v, j);
            if (!S.BoneMap.IsValidIndex(Bone) || !Matrices.IsValidIndex(S.BoneMap[Bone]))
            {
              Skins.Remove(Comp);
              return;
            }
            Cache.Packed[v * Cache.Stride + j] = (Weight << 16) | S.BoneMap[Bone];
          }
        }
        for (uint32 j = 0; j < 3 * S.NumTriangles; ++j)
        {
          uint32 Idx = I->Get(S.BaseIndex + j);
          if (Idx >= LOD.GetNumVertices())
          {
            Skins.Remove(Comp);
            return;
          }
          Cache.Indices.Add(Idx);
        }
      }
    }
    static_assert(sizeof(FMatrix44f) == 16 * sizeof(float));
    if (Item.reset || FMemory::Memcmp(Cache.Pose.GetData(), Matrices.GetData(), sizeof(FMatrix44f) * Matrices.Num()))
    {
      Swap(Cache.Pose, Matrices);
      Binding.matrices = &Cache.Pose[0].M[0][0];
      Binding.bones = Cache.Pose.Num();
    }
    Item.vertex_count = LOD.GetNumVertices();
    Item.triangle_count = Cache.Indices.Num() / 3;
    if (Item.reset)
    {
      Item.xyz = &Positions.VertexPosition(0).X;
      Item.indices = Cache.Indices.GetData();
      Binding.influences = Cache.Packed.GetData();
      Binding.stride = Cache.Stride;
    }
  }

  void SetMatrix(TaigaLidarInstance &Item, const FTransform &T)
  {
    // UE uses row vectors and centimetres. Rebase in double before conversion.
    auto M = T.ToMatrixWithScale();
    M.SetOrigin(T.GetLocation() - Origin);
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 4; ++j)
        Item.transform[i * 4 + j] = float(M.M[j][i] * (i == 1 ? -.01 : .01));
  }

  uint8 Category(UMeshComponent *C, AActor *A, bool Self)
  {
    using L = crp::CityObjectLabel;
    if (Self)
      return EgoClass;
    if (A->IsA<APawn>())
    {
      FString Kind = A->GetClass()->GetName();
      if (Kind.Contains(TEXT("Walker")) || Kind.Contains(TEXT("Pedestrian")))
        return 6;
      if (Kind.Contains(TEXT("Truck")) || Kind.Contains(TEXT("Bus")))
        return 9;
    }
    switch (ATagger::GetTagOfTaggedComponent(*C))
    {
    case L::Car:
      return 0;
    case L::Roads:
    case L::RoadLines:
      return 1;
    case L::Sidewalks:
      return 7;
    case L::Vegetation:
      return 11;
    case L::Terrain:
    case L::Ground:
      return 4;
    case L::Pedestrians:
    case L::Rider:
      return 6;
    case L::Truck:
    case L::Bus:
      return 9;
    case L::Bicycle:
    case L::Motorcycle:
      return 10;
    default:
      break;
    }
    FString N = A->GetClass()->GetName();
    if (auto *S = Cast<UStaticMeshComponent>(C))
      N += GetNameSafe(S->GetStaticMesh());
    if (N.Contains(TEXT("Cone")))
      return 8;
    if (N.Contains(TEXT("Sidewalk")))
      return 7;
    if (N.Contains(TEXT("Road")) || N.Contains(TEXT("Asphalt")))
      return 1;
    if (N.Contains(TEXT("Tree")) || N.Contains(TEXT("Grass")) || N.Contains(TEXT("Bush")))
      return 11;
    if (A->IsA<APawn>())
      return 0;
    return 2;
  }
  bool Configure(const TArray<uint8> &Labels)
  {
    TArray<float> Model;
    Model.SetNumUninitialized(taiga_reflectivity_size);
    FILE *In = fopen(TCHAR_TO_UTF8(*(Config / TEXT("reflectivity.bin"))), "rb");
    if (!In ||
        fread(Model.GetData(), sizeof(float), taiga_reflectivity_size, In) != taiga_reflectivity_size ||
        fgetc(In) != EOF)
    {
      if (In)
        fclose(In);
      UE_LOG(LogCarla, Error, TEXT("Invalid reflectivity table"));
      return false;
    }
    fclose(In);
    TArray<float> Mounts;
    Mounts.SetNumUninitialized(Pos.Num() * 12);
    for (int i = 0; i < Pos.Num(); ++i)
    {
      for (int j = 0; j < 3; ++j)
      {
        FVector3f Axis = FVector3f::ZeroVector;
        Axis[j] = 1.f;
        FVector3f Dir = Rot[i].RotateVector(Axis);
        for (int k = 0; k < 3; ++k)
          Mounts[12 * i + 4 * k + j] = Dir[k];
      }
      Mounts[12 * i + 3] = Pos[i].X + BaseOffset.X;
      Mounts[12 * i + 7] = Pos[i].Y + BaseOffset.Y;
      Mounts[12 * i + 11] = Pos[i].Z + BaseOffset.Z;
    }
    return Check(Calibrate(Handle, Model.GetData(), Model.Num(), Labels.GetData(), Labels.Num(), Mounts.GetData(), Pos.Num()));
  }

  bool Gather(UWorld *World)
  {
    Vertices Map;
    TArray<uint8> Labels;
    MovingLabels.Reset();
    Instances.Reset();
    Bindings.Reset();
    TMap<TWeakObjectPtr<UMeshComponent>, Entry> Now;
    // Bound initial static map memory for large worlds.
    const FBox Area = FBox::BuildAABB(Origin, FVector(80000.));
    const auto SensorPosition = Owner->GetActorLocation();
    auto GatherActor = [&](AActor *Actor)
    {
      if (!IsValid(Actor) || Actor->IsHidden())
        return;
      // Recheck mobility and component count every tick.
      auto *RootComponent = Actor->GetRootComponent();
      if (Frames && RootComponent && RootComponent->Mobility == EComponentMobility::Static &&
          RootComponent->IsA<UStaticMeshComponent>() && Actor->GetComponents().Num() == 1 &&
          !RootComponent->GetAttachParent() && !Actor->IsA<APawn>())
        return;
      const bool Pawn = Actor->IsA<APawn>();
      const bool IsSelf = Actor == Ego.Get() || (Ego.IsValid() && Actor->IsAttachedTo(Ego.Get()));

      TInlineComponentArray<UMeshComponent *> Comps(Actor);
      for (auto *Comp : Comps)
      {
        if (!IsValid(Comp) || !Comp->IsRegistered() || !Comp->IsVisible() || Comp->bHiddenInGame)
          continue;
        auto *SM = Cast<UStaticMeshComponent>(Comp);
        auto *SK = Cast<USkinnedMeshComponent>(Comp);
        if (!SM && !SK)
          continue;
        if (!Pawn && !SK && !IsSelf && Comp->Mobility != EComponentMobility::Movable)
        {
          if (!Frames && Area.Intersect(Comp->Bounds.GetBox()) && !Actor->GetName().Contains(TEXT("Sky")))
          {
            MeshVertices(SM, Map, false, Table ? &Labels : nullptr);
          }
          continue;
        }
        if (Comp->Bounds.GetBox().ComputeSquaredDistanceToPoint(SensorPosition) >
            FMath::Square(26500.))
          continue;
        const auto &T = Comp->GetComponentTransform();
        if (T.GetScale3D().GetAbsMin() < .001)
          continue;
        auto &Data = Now.Add(Comp);
        Data.Center = T.GetLocation();
        Data.Rotation = T.GetRotation();
        Data.Scale = T.GetScale3D();
        auto *Old = Last.Find(Comp);
        Data.Id = Old ? Old->Id : NextID++;
        if (SK)
          Data.Asset = SK->GetSkinnedAsset();
        else
          Data.Asset = SM->GetStaticMesh();
        TaigaLidarInstance Item{};
        TaigaLidarSkin Binding{};
        Item.id = Data.Id;
        Item.ego = IsSelf ? 1 : 0;
        Item.reset = !Old || !Old->Triangles || Old->Asset != Data.Asset ||
                     FVector::DistSquared(Data.Center, Old->Center) >= FMath::Square(400.) ||
                     FMath::Abs(Data.Rotation | Old->Rotation) < .9 || !Data.Scale.Equals(Old->Scale);
        SetMatrix(Item, T);
        if (SK)
        {
          if (!OriginalTicks.Contains(SK))
            OriginalTicks.Add(SK, SK->VisibilityBasedAnimTickOption);
          SK->VisibilityBasedAnimTickOption = EVisibilityBasedAnimTickOption::AlwaysTickPoseAndRefreshBones;
          Skin(SK, Item, Binding);
        }
        else
        {
          // Instance transforms can change independently of the component.
          if (SM->IsA<UInstancedStaticMeshComponent>())
            Item.reset = 1;
          if (Item.reset)
          {
            MeshVertices(SM, Data.V, true);
            Item.xyz = Raw(Data.V);
            Item.triangle_count = Data.V.Num() / 3;
          }
          else
            Item.triangle_count = Old->Triangles;
          Item.vertex_count = 3 * Item.triangle_count;
        }
        Data.Triangles = Item.triangle_count;
        if (!Data.Triangles)
          continue;
        Instances.Add(Item);
        Bindings.Add(Binding);
        if (Table)
        {
          MovingLabels.Add(Category(Comp, Actor, IsSelf));
        }
      }
    };
    // Iterate in the same persistent/streaming order as UE 5.8. Avoid
    // building a temporary list of every world actor on each scan.
    const auto *ActiveCollection = World->GetActiveLevelCollection();
    auto GatherLevel = [&](ULevel *Level)
    {
      if (!Level || !((Level->bIsVisible && !Level->bIsBeingRemoved) ||
                      Level->bIsAssociatingLevel || Level->bIsDisassociatingLevel))
        return;
      const auto *Collection = Level->GetCachedLevelCollection();
      if (Collection && ActiveCollection && Collection != ActiveCollection &&
          Collection->GetType() != ELevelCollectionType::StaticLevels)
        return;
      const bool Persistent = Level == World->PersistentLevel;
      for (AActor *Actor : Level->Actors)
        if (Persistent || (IsValid(Actor) && !Actor->IsA<AWorldSettings>()))
          GatherActor(Actor);
    };
    GatherLevel(World->PersistentLevel);
    for (ULevel *Level : World->GetLevels())
      if (Level != World->PersistentLevel)
        GatherLevel(Level);
    for (auto I = OriginalTicks.CreateIterator(); I; ++I)
    {
      auto *C = I.Key().Get();
      if (!C || !Now.Contains(C))
      {
        if (C)
          C->VisibilityBasedAnimTickOption = I.Value();
        Skins.Remove(I.Key());
        I.RemoveCurrent();
      }
    }
    Last = MoveTemp(Now);
    if (!Frames)
    {
      UE_LOG(LogCarla, Log, TEXT("TGL map triangles=%d"), Map.Num() / 3);
      if (!Check(Static(Handle, Raw(Map), Map.Num() / 3)))
        return false;
      if (Table && !Configure(Labels))
        return false;
    }
    return true;
  }

  bool UpdateScene(int64 Begin, int64 End)
  {
    return Check(Dynamic(Handle, Instances.GetData(), Instances.Num(), Begin, End,
                         Table ? MovingLabels.GetData() : nullptr, Bindings.GetData()));
  }

  // Each millisecond needs eight consecutive 250 us poses, including
  // lookahead in the next physics frame.
  bool Tick(UWorld *World, int64 End)
  {
    if (!SubmitBody())
      return false;
    Frame.Reset();
    bool Valid = true;
    while (Chaos::TSimCallbackOutputHandle<PoseOutput> Out = Callback->PopFutureOutputData_External())
    {
      Valid &= Out->Valid;
      Frame.Append(Out->Poses);
    }
    if (!Frames && Frame.IsEmpty())
    {
      LastEnd = End;
      return true;
    }
    const int64 Begin = LastEnd;
    if (!Valid || Frame.Num() != 4 * (End - Begin))
    {
      UE_LOG(LogCarla, Error, TEXT("TGL requires 4000 Hz physics, got %d samples in %lld ms"), Frame.Num(),
             (long long)(End - Begin));
      return false;
    }
    if (!Frames)
      UE_LOG(LogCarla, Log, TEXT("TGL 4000 Hz: %d poses per tick"), Frame.Num());
    for (const auto &Sample : Frame)
    {
      const int32 First = History.AddUninitialized(Pos.Num());
      auto X = Convert(Sample.GetLocation());
      auto Q = Sample.GetRotation().GetNormalized();
      FQuat4f Body(-Q.X, Q.Y, -Q.Z, Q.W);
      for (int i = 0; i < Pos.Num(); ++i)
      {
        auto P = X + Body.RotateVector(Pos[i]);
        auto R = Body * Rot[i];
        History[First + i] = {P.X, P.Y, P.Z, R.X, R.Y, R.Z, R.W};
      }
    }

    if (!Frames)
      Next = Begin + 1;
    int32 At = Frames ? 0 : 2;
    // Only one scan may own the SDK. Complete the previous interval
    // (including its lookahead slice) before replacing the motion keys.
    if (!Drain())
      return false;
    const int32 Samples = History.Num() / Pos.Num();
    while (Next < Begin && At + Knots <= Samples)
    {
      if (!Trace(History, At, Next++))
        return false;
      At += 4;
    }
    if (At + Knots <= Samples)
    {
      if (!Gather(World))
        return false;
      // Bind uploads borrow UE vertex memory. Finish those while the
      // component is alive on the game thread. Other frames refer only to
      // session-owned matrices and transforms, valid until the next Drain.
      const bool Upload = Instances.ContainsByPredicate([](const TaigaLidarInstance &I) { return I.reset != 0; });
      if (Upload && !UpdateScene(Begin, End))
        return false;
      const int32 Count = 1 + (Samples - At - Knots) / 4;
      const int64 FirstMs = Next;
      Next += Count;
      // Swap ownership instead of copying the entire frame. Only the few
      // overlapping samples must be retained for next tick's lookahead.
      Swap(Scan, History);
      History.Reset();
      const int32 Offset = (At + Count * 4) * Pos.Num();
      History.Append(Scan.GetData() + Offset, Scan.Num() - Offset);
      Pending = Async(EAsyncExecution::ThreadPool, [this, At, Count, FirstMs, Begin, End, Upload]()
      {
        if (!Upload && !UpdateScene(Begin, End))
          return false;
        for (int32 i = 0; i < Count; ++i)
          if (!Trace(Scan, At + i * 4, FirstMs + i))
            return false;
        return true;
      });
    }
    else
      History.RemoveAt(0, At * Pos.Num(), EAllowShrinking::No);
    LastEnd = End;
    ++Frames;
    return true;
  }
};
// The SDK binds one set of UDP and control ports for the entire rig.
static TUniquePtr<Session> Active;
static TWeakObjectPtr<AActor> FailedOwner;
static void Stop(AActor *Sensor)
{
  if (FailedOwner.Get(true) == Sensor)
    FailedOwner.Reset();
  if (Active && Active->Owner.Get(true) == Sensor)
    Active.Reset();
}
static void Publish(AActor *Sensor, UWorld *World, double End)
{
  const int64 Ms = FMath::RoundToInt64(End * 1000.);
  if (Active && !Active->Owner.IsValid())
    Active.Reset();
  if (Active && Active->Owner.Get() != Sensor)
    return;
  if (FailedOwner.Get() == Sensor)
    return;
  if (Active && (Ms < Active->LastEnd || Ms - Active->LastEnd > 100))
    Active.Reset();
  if (!Active)
  {
    Active = MakeUnique<Session>();
    if (!Active->Initialize(Sensor))
    {
      FailedOwner = Sensor;
      Active.Reset();
      return;
    }
    Active->LastEnd = Ms;
    return;
  }
  if (Ms - Active->LastEnd >= 3 && !Active->Tick(World, Ms))
  {
    FailedOwner = Sensor;
    Active.Reset();
  }
}
} // namespace TglRig
