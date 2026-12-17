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
#include "UObject/ObjectKey.h"
#include "UObject/SoftObjectPath.h"
#include <util/ue-header-guard-end.h>

namespace
{
    struct FMappings
    {
        bool bLoaded = false;
        TMap<FString, FSoftObjectPath> ByMaterial;             // material path -> texture
        TMap<FString, FSoftObjectPath> ByMeshMaterial;         // mesh path + "|" + material path -> texture
        TMap<FSoftObjectPath, TWeakObjectPtr<UTexture2D>> Loaded;
        TMap<FObjectKey, RGLReflectance::FTexels> Texels;   // read once per texture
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

    UTexture2D* LoadTexture(FMappings& M, const FSoftObjectPath& Path)
    {
        if (TWeakObjectPtr<UTexture2D>* Found = M.Loaded.Find(Path))
        {
            if (Found->IsValid())
            {
                return Found->Get();
            }
        }
        UTexture2D* Texture = Cast<UTexture2D>(Path.TryLoad());
        if (!Texture)
        {
            UE_LOG(LogCarlaRGL, Warning, TEXT("RGL reflectance: texture %s not found"), *Path.ToString());
        }
        M.Loaded.Add(Path, Texture);
        return Texture;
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

UTexture2D* FindTexture(const UObject* Mesh, const UMaterialInterface* Material)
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
            return LoadTexture(M, *Path);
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
    Out.Data = TArray<uint8>(Gray.RawData.GetData(), Gray.SizeX * Gray.SizeY);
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

void BuildCombined(const TArray<const FTexels*>& Sections, TArray<uint8>& OutTexels, int32& OutWidth, int32& OutHeight)
{
    const int32 N = FMath::Max(1, Sections.Num());
    int32 W = 1, H = 1;
    for (const FTexels* S : Sections)
    {
        if (S && !S->bConstant)
        {
            W = FMath::Max(W, S->Width);
            H = FMath::Max(H, S->Height);
        }
    }
    OutWidth = W * N;
    OutHeight = H;
    OutTexels.Reset();
    OutTexels.SetNumZeroed(OutWidth * OutHeight);   // unmapped sections stay 0
    for (int32 k = 0; k < Sections.Num(); ++k)
    {
        const FTexels* S = Sections[k];
        if (!S || S->Data.Num() == 0)
        {
            continue;   // unmapped: 0
        }
        for (int32 y = 0; y < H; ++y)
        {
            const int32 SY = S->bConstant ? 0 : FMath::Min(S->Height - 1, (y * S->Height) / H);
            for (int32 x = 0; x < W; ++x)
            {
                const int32 SX = S->bConstant ? 0 : FMath::Min(S->Width - 1, (x * S->Width) / W);
                OutTexels[y * OutWidth + k * W + x] = S->Data[SY * S->Width + SX];
            }
        }
    }
}

rgl_vec2f RemapUV(const FVector2f& UV, int32 Section, int32 NumSections, bool bConstant, bool& bOutClamped)
{
    const float N = static_cast<float>(FMath::Max(1, NumSections));
    if (bConstant)
    {
        return rgl_vec2f{ { (Section + 0.5f) / N, 0.5f } };
    }
    // Keep the coordinate inside the strip: [0, 1 - eps] so that the nearest texel never comes from the next strip.
    constexpr float MaxInside = 0.99999f;
    const float U = FMath::Clamp(UV.X, 0.0f, MaxInside);
    const float V = FMath::Clamp(UV.Y, 0.0f, MaxInside);
    bOutClamped = (U != UV.X) || (V != UV.Y);
    return rgl_vec2f{ { (Section + U) / N, V } };
}

static const FTexels* CachedTexels(UTexture2D* Texture)
{
    if (!Texture)
    {
        return nullptr;
    }
    FMappings& M = Mappings();
    const FObjectKey Key(Texture);
    if (const FTexels* Found = M.Texels.Find(Key))
    {
        return Found->Data.Num() ? Found : nullptr;
    }
    FTexels T;
    FString Reason;
    if (!ReadTexels(Texture, T, Reason))
    {
        UE_LOG(LogCarlaRGL, Warning, TEXT("RGL reflectance: %s"), *Reason);
    }
    const FTexels& Stored = M.Texels.Add(Key, MoveTemp(T));
    return Stored.Data.Num() ? &Stored : nullptr;
}

bool MakeLayout(const UObject* Mesh, const TArray<int32>& MaterialIndex, const TArray<UMaterialInterface*>& SectionMaterials,
                FLayout& Out)
{
    Out = FLayout();
    bool bAny = false;
    for (int32 k = 0; k < SectionMaterials.Num(); ++k)
    {
        const FTexels* T = CachedTexels(FindTexture(Mesh, SectionMaterials[k]));
        bAny |= (T != nullptr);
        Out.MaterialIndex.Add(MaterialIndex.IsValidIndex(k) ? MaterialIndex[k] : k);
        Out.bConstant.Add(!T || T->bConstant);
    }
    if (!bAny)
    {
        Out = FLayout();
    }
    return bAny;
}

bool MakeEntityTexels(const UObject* Mesh, const TArray<UMaterialInterface*>& SectionMaterials, TArray<uint8>& OutTexels,
                      int32& OutWidth, int32& OutHeight, FString& OutKey)
{
    TArray<const FTexels*> Sections;
    OutKey = Mesh ? Mesh->GetPathName() : FString();
    bool bAny = false;
    for (UMaterialInterface* Material : SectionMaterials)
    {
        const FTexels* T = CachedTexels(FindTexture(Mesh, Material));
        Sections.Add(T);
        bAny |= (T != nullptr);
        OutKey += TEXT("|") + (Material ? Material->GetPathName() : FString());
    }
    if (!bAny)
    {
        return false;
    }
    BuildCombined(Sections, OutTexels, OutWidth, OutHeight);
    return true;
}

} // namespace RGLReflectance
#endif // WITH_RGL
