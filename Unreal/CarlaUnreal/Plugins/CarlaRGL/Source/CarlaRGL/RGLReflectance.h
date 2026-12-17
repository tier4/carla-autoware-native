#pragma once
// Lidar reflectance textures: per-material intensity textures for RGL (rgl_entity_set_intensity_texture).
//
// Content declares them in JSON files under Content/Carla/Config/LidarReflectance/ (any number of files, read once):
//   { "entries": [ { "material": "/Game/A/M_X.M_X", "texture": "/Game/B/LR_X.LR_X" },
//                  { "material": "/Game/A/M_X.M_X", "mesh": "/Game/C/SM_Y.SM_Y", "texture": "/Game/B/LR_Y.LR_Y" } ] }
// An entry with "mesh" applies to that mesh only and wins over the material-only entry. A material instance made at
// run time is looked up as the material it was made from.
// A texture is a Texture2D with Availability = CPU (its CPU copy is read; it is never rendered), one channel of
// 8-bit values: the texel is the intensity RGL returns at normal incidence (RGL multiplies it by the cosine of the
// incidence angle). Texels are sampled with UV channel 0 of the mesh, nearest texel.
//
// RGL takes one texture per entity, so an entity gets one combined texture: the textures of the mesh's material
// slots side by side, slot k in u = [k/N, (k+1)/N), N = number of slots. The UV0 of a triangle is remapped into the
// strip of its slot, clamped to [0, 1). When the UVs of a mesh are not available, every triangle samples its strip's
// centre (right for constant textures). A slot without a mapping returns 0, the intensity of a hit without texture.
#ifdef WITH_RGL
#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "UObject/SoftObjectPath.h"
#include <util/ue-header-guard-end.h>
#include <rgl/api/core.h>

class UMaterialInterface;
class UObject;
class UTexture2D;

namespace RGLReflectance
{
    // True when at least one mapping entry was loaded (the JSON files are read on the first call).
    bool HasMappings();
    int32 NumMappings();

    // The texture mapped to Material on Mesh (mesh-specific entry first, then the material entry), or nullptr.
    const FSoftObjectPath* FindTexturePath(const UObject* Mesh, const UMaterialInterface* Material);

    // A texture as 8-bit texels. bConstant is set when every texel has the same value.
    struct FTexels
    {
        TArray<uint8> Data;
        int32 Width = 0;
        int32 Height = 0;
        bool bConstant = false;
    };
    bool ReadTexels(UTexture2D* Texture, FTexels& Out, FString& OutReason);

    // The texels of a mapped texture, read once per texture path and kept at a stable address (nullptr when the
    // texture cannot be loaded or read).
    const FTexels* GetTexels(const FSoftObjectPath& Path);

    // Whether any slot material maps to a texture, and whether any mapped texture varies (needs real UVs).
    bool AnyMapped(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials);
    bool AnyVarying(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials);

    // Largest width and height of a combined texture.
    constexpr int32 MaxCombinedSize = 8192;

    // The combined texture of N slots (Slots[k] == nullptr: unmapped, value 0). Each strip is the largest varying
    // slot texture resampled (nearest), limited so that the combined texture stays within MaxCombinedSize; constant
    // slots need only 1x1, so a mesh of constant slots gets an N x 1 texture.
    void BuildCombined(const TArray<const FTexels*>& Slots, TArray<uint8>& OutTexels, int32& OutWidth, int32& OutHeight);

    // UV0 of a vertex of slot k remapped into the combined texture, clamped to [0, 1) (bOutClamped when it was out).
    rgl_vec2f RemapUV(const FVector2f& UV, int32 Slot, int32 NumSlots, bool& bOutClamped);
    // The centre of slot k's strip (for meshes without UVs).
    rgl_vec2f StripCentre(int32 Slot, int32 NumSlots);

    // The combined texture of an entity whose material slots use SlotMaterials. OutKey names it by mesh, slot count
    // and the resolved texture paths, so entities that resolve to the same textures share one RGL texture whatever
    // their runtime material instances are. False when no slot is mapped.
    bool EntityKey(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials, FString& OutKey);
    bool MakeEntityTexels(const UObject* Mesh, const TArray<UMaterialInterface*>& SlotMaterials, TArray<uint8>& OutTexels,
                          int32& OutWidth, int32& OutHeight);

    // How a mesh was prepared: the number of material slots its UVs were remapped for (0: not prepared).
    struct FLayout
    {
        int32 NumSlots = 0;
        bool IsSet() const { return NumSlots > 0; }
    };
}
#endif // WITH_RGL
