#ifdef WITH_RGL
#include "RGLReflectance.h"
#include "CarlaRGLModule.h"

#include <util/ue-header-guard-begin.h>
#include "Dom/JsonObject.h"
#include "Engine/Texture2D.h"
#include "HAL/FileManager.h"
#include "ImageCore.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Templates/UniquePtr.h"
#include <util/ue-header-guard-end.h>

namespace
{
    struct FMappings
    {
        bool bLoaded = false;
        TMap<FString, FSoftObjectPath> ByMaterial;       // material path -> texture
        TMap<FString, FSoftObjectPath> ByMeshMaterial;   // mesh path + "|" + material path -> texture
        // Texels per texture path, read once. Stored behind a pointer so that adding entries never moves the texels
        // a caller holds; keyed by path, so a texture collected and loaded again is not read twice.
        TMap<FSoftObjectPath, TUniquePtr<RGLReflectance::FTexels>> Texels;
    };

    FMappings& Mappings()
    {
        static FMappings M;
        if (M.bLoaded)
        {
            return M;
        }
        M.bLoaded = true;
        const FString Dir = FPaths::ProjectContentDir() / TEXT("Carla/Config/LidarReflectance");
        TArray<FString> Files;
        IFileManager::Get().FindFiles(Files, *(Dir / TEXT("*.json")), true, false);
        Files.Sort();
        for (const FString& Name : Files)
        {
            FString Text;
            TSharedPtr<FJsonObject> Root;
            if (!FFileHelper::LoadFileToString(Text, *(Dir / Name)) ||
                !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
            {
                UE_LOG(LogCarlaRGL, Error, TEXT("RGL reflectance: cannot parse %s"), *(Dir / Name));
                continue;
            }
            const TArray<TSharedPtr<FJsonValue>>* Entries = nullptr;
            if (!Root->TryGetArrayField(TEXT("entries"), Entries))
            {
                UE_LOG(LogCarlaRGL, Error, TEXT("RGL reflectance: %s has no \"entries\" array"), *(Dir / Name));
                continue;
            }
            int32 Added = 0;
            for (const TSharedPtr<FJsonValue>& V : *Entries)
            {
                const TSharedPtr<FJsonObject> E = V.IsValid() ? V->AsObject() : nullptr;
                FString Material, Texture, Mesh;
                if (!E.IsValid() || !E->TryGetStringField(TEXT("material"), Material) ||
                    !E->TryGetStringField(TEXT("texture"), Texture))
                {
                    UE_LOG(LogCarlaRGL, Error, TEXT("RGL reflectance: %s: an entry lacks \"material\" or \"texture\""), *Name);
                    continue;
                }
                const FSoftObjectPath TexturePath(Texture);
                if (E->TryGetStringField(TEXT("mesh"), Mesh))
                {
                    M.ByMeshMaterial.Add(Mesh + TEXT("|") + Material, TexturePath);
                }
                else
                {
                    M.ByMaterial.Add(Material, TexturePath);
                }
                ++Added;
            }
            UE_LOG(LogCarlaRGL, Log, TEXT("RGL reflectance: %d entries from %s"), Added, *Name);
        }
        return M;
    }
}

namespace RGLReflectance
{

bool HasMappings()
{
    const FMappings& M = Mappings();
    return M.ByMaterial.Num() + M.ByMeshMaterial.Num() > 0;
}

int32 NumMappings()
{
    const FMappings& M = Mappings();
    return M.ByMaterial.Num() + M.ByMeshMaterial.Num();
}

const FSoftObjectPath* FindTexturePath(const UObject* Mesh, const UMaterialInterface* Material)
{
    FMappings& M = Mappings();
    const FString MeshPrefix = Mesh ? Mesh->GetPathName() + TEXT("|") : FString();
    // A material instance made at run time (e.g. a vehicle's paint colour) is looked up as the material it was made
    // from: walk up its parents while they are dynamic instances.
    for (const UMaterialInterface* Current = Material; Current; )
    {
        const FString MaterialPath = Current->GetPathName();
        const FSoftObjectPath* Path = Mesh ? M.ByMeshMaterial.Find(MeshPrefix + MaterialPath) : nullptr;
        if (!Path)
        {
            Path = M.ByMaterial.Find(MaterialPath);
        }
        if (Path)
        {
            return Path;
        }
        const UMaterialInstanceDynamic* Dynamic = Cast<UMaterialInstanceDynamic>(Current);
        Current = Dynamic ? Dynamic->Parent.Get() : nullptr;
    }
    return nullptr;
}

bool ReadTexels(UTexture2D* Texture, FTexels& Out, FString& OutReason)
{
    Out = FTexels();
    if (!Texture)
    {
        OutReason = TEXT("no texture");
        return false;
    }
    FImage Gray;
    const FSharedImageConstRef Image = Texture->GetCPUCopy();   // cooked data (Availability = CPU)
    if (Image.IsValid())
    {
        Image->CopyTo(Gray, ERawImageFormat::G8, EGammaSpace::Linear);
    }
#if WITH_EDITORONLY_DATA
    else if (Texture->Source.IsValid())
    {
        // Editor builds (uncooked content): the CPU copy is made when cooking, so read the source image instead.
        FImage SourceImage;
        if (Texture->Source.GetMipImage(SourceImage, 0))
        {
            SourceImage.CopyTo(Gray, ERawImageFormat::G8, EGammaSpace::Linear);
        }
    }
#endif
    if (Gray.RawData.Num() == 0)
    {
        OutReason = FString::Printf(TEXT("%s has no CPU copy (Availability must be CPU)"), *Texture->GetPathName());
        return false;
    }
    if (Gray.SizeX <= 0 || Gray.SizeY <= 0 || Gray.NumSlices != 1)
    {
        OutReason = FString::Printf(TEXT("%s: unsupported image %dx%dx%d"), *Texture->GetPathName(), Gray.SizeX, Gray.SizeY, Gray.NumSlices);
        return false;
    }
    Out.Width = Gray.SizeX;
    Out.Height = Gray.SizeY;
    Out.Data = TArray<uint8>(Gray.RawData.GetData(), static_cast<int32>(int64(Gray.SizeX) * Gray.SizeY));
    Out.bConstant = true;
    for (int32 i = 1; i < Out.Data.Num(); ++i)
    {
        if (Out.Data[i] != Out.Data[0])
        {
            Out.bConstant = false;
            break;
        }
    }
    return true;
}

const FTexels* GetTexels(const FSoftObjectPath& Path)
{
    FMappings& M = Mappings();
    if (const TUniquePtr<FTexels>* Found = M.Texels.Find(Path))
    {
        return (*Found)->Data.Num() ? Found->Get() : nullptr;
    }
    TUniquePtr<FTexels> T = MakeUnique<FTexels>();
    FString Reason;
    UTexture2D* Texture = Cast<UTexture2D>(Path.TryLoad());
    if (!Texture)
    {
        UE_LOG(LogCarlaRGL, Warning, TEXT("RGL reflectance: texture %s not found"), *Path.ToString());
    }
    else if (!ReadTexels(Texture, *T, Reason))
    {
        UE_LOG(LogCarlaRGL, Warning, TEXT("RGL reflectance: %s"), *Reason);
    }
    const FTexels* Stored = M.Texels.Add(Path, MoveTemp(T)).Get();   // a failure is remembered too (empty texels)
    return Stored->Data.Num() ? Stored : nullptr;
}

bool AnyMapped(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials)
{
    for (const UMaterialInterface* Material : SlotMaterials)
    {
        if (FindTexturePath(Mesh, Material))
        {
            return true;
        }
    }
    return false;
}

bool AnyVarying(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials)
{
    for (const UMaterialInterface* Material : SlotMaterials)
    {
        const FSoftObjectPath* Path = FindTexturePath(Mesh, Material);
        const FTexels* T = Path ? GetTexels(*Path) : nullptr;
        if (T && !T->bConstant)
        {
            return true;
        }
    }
    return false;
}

void BuildCombined(const TArray<const FTexels*>& Slots, TArray<uint8>& OutTexels, int32& OutWidth, int32& OutHeight)
{
    const int32 N = FMath::Max(1, Slots.Num());
    int32 W = 1, H = 1;
    for (const FTexels* S : Slots)
    {
        if (S && !S->bConstant)
        {
            W = FMath::Max(W, S->Width);
            H = FMath::Max(H, S->Height);
        }
    }
    // Keep the combined texture within MaxCombinedSize: narrower strips (nearest resampling) for many slots.
    W = FMath::Clamp(W, 1, FMath::Max(1, MaxCombinedSize / N));
    H = FMath::Clamp(H, 1, MaxCombinedSize);
    OutWidth = W * N;
    OutHeight = H;
    OutTexels.Reset();
    OutTexels.SetNumZeroed(static_cast<int32>(int64(OutWidth) * OutHeight));   // unmapped slots stay 0
    for (int32 k = 0; k < Slots.Num(); ++k)
    {
        const FTexels* S = Slots[k];
        if (!S || S->Data.Num() == 0)
        {
            continue;
        }
        for (int32 y = 0; y < H; ++y)
        {
            const int32 SY = S->bConstant ? 0 : static_cast<int32>(FMath::Min<int64>(S->Height - 1, (int64(y) * S->Height) / H));
            for (int32 x = 0; x < W; ++x)
            {
                const int32 SX = S->bConstant ? 0 : static_cast<int32>(FMath::Min<int64>(S->Width - 1, (int64(x) * S->Width) / W));
                OutTexels[int64(y) * OutWidth + int64(k) * W + x] = S->Data[int64(SY) * S->Width + SX];
            }
        }
    }
}

rgl_vec2f RemapUV(const FVector2f& UV, int32 Slot, int32 NumSlots, bool& bOutClamped)
{
    const float N = static_cast<float>(FMath::Max(1, NumSlots));
    // Keep the coordinate inside the strip: [0, 1 - eps] so that the nearest texel never comes from the next strip.
    constexpr float MaxInside = 0.99999f;
    const float U = FMath::Clamp(UV.X, 0.0f, MaxInside);
    const float V = FMath::Clamp(UV.Y, 0.0f, MaxInside);
    bOutClamped = (U != UV.X) || (V != UV.Y);
    return rgl_vec2f{ { (Slot + U) / N, V } };
}

rgl_vec2f StripCentre(int32 Slot, int32 NumSlots)
{
    return rgl_vec2f{ { (Slot + 0.5f) / static_cast<float>(FMath::Max(1, NumSlots)), 0.5f } };
}

bool EntityKey(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials, FString& OutKey)
{
    OutKey = FString::Printf(TEXT("%s|%d"), Mesh ? *Mesh->GetPathName() : TEXT(""), SlotMaterials.Num());
    bool bAny = false;
    for (const UMaterialInterface* Material : SlotMaterials)
    {
        const FSoftObjectPath* Path = FindTexturePath(Mesh, Material);
        bAny |= (Path != nullptr);
        OutKey += TEXT("|") + (Path ? Path->ToString() : FString());
    }
    return bAny;
}

bool MakeEntityTexels(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials, TArray<uint8>& OutTexels,
                      int32& OutWidth, int32& OutHeight)
{
    // Resolve every slot first (GetTexels keeps what it returns at stable addresses), then combine.
    TArray<const FTexels*> Slots;
    bool bAny = false;
    for (const UMaterialInterface* Material : SlotMaterials)
    {
        const FSoftObjectPath* Path = FindTexturePath(Mesh, Material);
        const FTexels* T = Path ? GetTexels(*Path) : nullptr;
        Slots.Add(T);
        bAny |= (T != nullptr);
    }
    if (!bAny)
    {
        return false;
    }
    BuildCombined(Slots, OutTexels, OutWidth, OutHeight);
    return true;
}

} // namespace RGLReflectance
#endif // WITH_RGL
