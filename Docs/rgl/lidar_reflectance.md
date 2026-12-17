# LiDAR reflectance textures

RGL lidars return an intensity for every hit. Without a texture every hit returns the default intensity (0). With a
reflectance texture, a hit returns the texture's value at the hit point, multiplied by RGL by the cosine of the
incidence angle. The value is what a lidar driver receives as the reflectivity byte (for example the Hesai
reflectivity of a UDP packet).

## Declaring textures

Content declares reflectance textures in JSON files under `Content/Carla/Config/LidarReflectance/`. Every `*.json` file
there is read once, when the first RGL scene is built (`Carla/Config` is staged as UFS, so packaged builds read them
too).

```json
{
  "entries": [
    { "material": "/Game/MyMap/Materials/M_Asphalt.M_Asphalt", "texture": "/Game/MyMap/Reflectance/LR_Asphalt.LR_Asphalt" },
    { "material": "/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial",
      "mesh": "/Game/MyProps/SM_Bench.SM_Bench",
      "texture": "/Game/MyProps/Reflectance/LR_Bench.LR_Bench" }
  ]
}
```

- `material`: the material a mesh section uses. A material instance created at run time (for example a vehicle's
  paint colour) is looked up as the material it was created from.
- `mesh` (optional): the entry applies to this static or skeletal mesh only and wins over an entry without `mesh`.
  Use it when the same material needs different values on different meshes.
- `texture`: a `Texture2D` asset.

## Texture assets

- Availability: CPU. The CPU copy is read; the texture is never sent to the GPU and does not affect rendering.
  Editor builds read the source image instead.
- Compression: Grayscale (8-bit), sRGB off, no mipmaps. The texel is the intensity at normal incidence (0-255).
- Sampled with UV channel 0 of the mesh, nearest texel. A texture whose texels are all equal can be tiny (for example
  4x4).

## How it is applied

- RGL takes one intensity texture per entity. A mesh whose sections use different materials gets one combined
  texture: the textures of its sections side by side, section k in u = [k/N, (k+1)/N). UV0 is remapped into that
  strip (a section with a constant texture samples the strip's centre; other sections are clamped to [0, 1)).
  A section without an entry returns 0.
- A static mesh with at least one mapped section is uploaded from its render LOD0 (positions, UV0, sections), read
  from the CPU copy when present (for example with `-nullrhi`) and otherwise from the GPU buffers. If neither can be
  read the mesh keeps the default intensity and the usual geometry. Meshes without mapped sections are not touched.
- Skeletal meshes use the UV0 of the LOD they are uploaded with, when that LOD keeps a CPU copy of its UVs.
- The textures need the RGL texture API (`rgl_texture_create`, `rgl_mesh_set_texture_coords`,
  `rgl_entity_set_intensity_texture`); with an older library the lidars keep the default intensity.
