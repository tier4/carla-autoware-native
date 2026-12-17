#pragma once
// Lidar reflectance textures: per-material intensity textures for RGL (rgl_entity_set_intensity_texture).
//
// Content declares them in JSON files under Content/Carla/Config/LidarReflectance/ (any number of files, read once):
//   { "entries": [ { "material": "/Game/A/M_X.M_X", "texture": "/Game/B/LR_X.LR_X" },
//                  { "material": "/Game/A/M_X.M_X", "mesh": "/Game/C/SM_Y.SM_Y", "texture": "/Game/B/LR_Y.LR_Y" } ] }
// An entry with "mesh" applies to that mesh only and wins over the material-only entry.
// A texture is a Texture2D with Availability = CPU (its CPU copy is read; it is never rendered), one channel of
// 8-bit values: the texel is the intensity RGL returns at normal incidence (RGL multiplies it by the cosine of the
// incidence angle). Texels are sampled with UV channel 0 of the mesh, nearest texel, wrapped.
//
// RGL takes one texture per entity, so a mesh whose sections use different materials gets one combined texture: the
// textures of its sections side by side, section k in u = [k/N, (k+1)/N). Its UV0 coordinates are remapped into that
// strip (a section with a constant texture samples the strip's centre). A section without a mapping returns 0, the
// intensity of a lidar hit without any texture. Meshes with no mapped section are not touched.
#ifdef WITH_RGL
#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include <util/ue-header-guard-end.h>
#include <rgl/api/core.h>

class UMaterialInterface;
class UObject;
class UTexture2D;

namespace RGLReflectance
{
    // True when at least one mapping entry was loaded (the JSON files are read on the first call).
    bool HasMappings();

    // The texture mapped to Material on Mesh (mesh-specific entry first, then the material entry), or nullptr.
    UTexture2D* FindTexture(const UObject* Mesh, const UMaterialInterface* Material);

    // A section's texture as 8-bit texels. bConstant is set when every texel has the same value.
    struct FTexels
    {
        TArray<uint8> Data;
        int32 Width = 0;
        int32 Height = 0;
        bool bConstant = false;
    };
    bool ReadTexels(UTexture2D* Texture, FTexels& Out, FString& OutReason);

    // The combined texture of N sections (Textures[k] == nullptr: unmapped, value 0). Every section is resampled
    // (nearest) to the largest section size; constant sections need only 1x1, so a mesh of constant sections gets an
    // N x 1 texture.
    void BuildCombined(const TArray<const FTexels*>& Sections, TArray<uint8>& OutTexels, int32& OutWidth, int32& OutHeight);

    // UV0 of a vertex of section k remapped into the combined texture. bConstant: the section's texture is constant
    // (or unmapped), so the strip's centre is used. Other sections are clamped to [0, 1) (their texture is an atlas);
    // bOutClamped reports a coordinate outside it.
    rgl_vec2f RemapUV(const FVector2f& UV, int32 Section, int32 NumSections, bool bConstant, bool& bOutClamped);

    // Number of mapping entries loaded (for logs and tests).
    int32 NumMappings();

    // How the UV0 of a mesh is remapped: the material slot of each section and whether the section samples a
    // constant texture. Empty when no section of the mesh is mapped (the mesh is left as it is).
    struct FLayout
    {
        TArray<int32> MaterialIndex;   // per section
        TArray<bool>  bConstant;       // per section
        bool IsSet() const { return MaterialIndex.Num() > 0; }
    };
    // SectionMaterials[k] = the material of section k (MaterialIndex[k] its slot). False when none is mapped.
    bool MakeLayout(const UObject* Mesh, const TArray<int32>& MaterialIndex, const TArray<UMaterialInterface*>& SectionMaterials,
                    FLayout& Out);

    // The combined texture of an entity whose sections use SectionMaterials (the component's materials). OutKey names
    // the texture (mesh and materials) so that entities with the same materials share one RGL texture.
    bool MakeEntityTexels(const UObject* Mesh, const TArray<UMaterialInterface*>& SectionMaterials, TArray<uint8>& OutTexels,
                          int32& OutWidth, int32& OutHeight, FString& OutKey);
}
#endif // WITH_RGL
