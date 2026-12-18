# LiDAR reflectance textures

By default RGL multiplies the texture value (or fallback intensity, normally zero) by the cosine
of the incidence angle. Start the server with `-RGLDirectIntensity` to use those values directly
for all RGL lidars. This can be useful when the texture encodes observed return values.
A constant texture still produces a single intensity before downstream processing.

Direct requires a build of libRobotecGPULidar.so exporting
`rgl_node_raytrace_configure_direct_intensity`. Check with
`nm -D libRobotecGPULidar.so | grep rgl_node_raytrace_configure_direct_intensity`.
Older builds still work in the default mode. If Direct is requested but unavailable,
RGL session creation fails with a diagnostic instead of silently using cosine weighting.
A successful request logs `RGL: Direct intensity enabled`.

This setting leaves CARLA's atmospheric attenuation on the Python stream and the
UDP encoder's quantization in place. Set `atmosphere_attenuation_rate` to zero when
comparing Python intensity to the value before UDP quantization.
For multiple returns, changing intensity may also change the strongest return.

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

- RGL takes one intensity texture per entity. An entity gets one combined texture: the textures of its mesh's
  material slots side by side, slot k in u = [k/N, (k+1)/N) (N = number of slots). A slot without an entry returns 0.
  The combined texture stays within 8192 x 8192 texels (strips are resampled when there are many slots).
- The geometry is the one the scene uses anyway (for static meshes the collision triangle mesh first): reflectance
  only adds the material slot of each triangle (the collision mesh's face material index, or the render section)
  and a UV per corner; vertices shared by different slots are duplicated at the same position.
- UV0 is read from render LOD0 only when one of the mesh's own mapped textures varies; it is matched to the collision
  triangles by position (one batched readback when the render data has no CPU copy). Otherwise every triangle samples
  its strip's centre, which is exact for constant textures. UVs outside [0, 1) are clamped into the strip.
- The component's materials decide the texture, so material overrides and run-time material instances work
  (a varying texture coming only from an override samples strip centres unless the mesh's own materials needed UVs).
- Skeletal meshes use the UV0 of the LOD they are uploaded with (when that LOD keeps a CPU copy of its UVs), also on
  the self-cutout path (`rgl_self_cutout_radius`): the kept part keeps the UVs of the vertices it was copied from.
- Textures are shared by entities whose mesh, slot count and resolved texture paths are equal, and released when the
  mesh leaves the scene's mesh cache. The texels of each texture asset are read once per process.
- The textures need the RGL texture API (`rgl_texture_create`, `rgl_mesh_set_texture_coords`,
  `rgl_entity_set_intensity_texture`); with an older library the lidars keep the default intensity.
- The intensity a lidar returns through `listen()` in Python is attenuated by `atmosphere_attenuation_rate`
  (`exp(-rate * distance)`, as for every RGL lidar); packets sent with the UDP output carry the unattenuated value.
