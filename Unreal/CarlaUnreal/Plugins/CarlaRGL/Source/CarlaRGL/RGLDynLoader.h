#pragma once

#include <cstdint>
#include <functional>

struct Node;

// Dynamic loader for libRobotecGPULidar.so
// Removes link-time dependency so the module can load even when the library is unavailable.
namespace RGLDynLoader
{
    // Try to load libRobotecGPULidar.so from the given path.
    // Returns true if the library was loaded and all function pointers resolved.
    bool Load(const char* LibPath);

    // Unload the library.
    void Unload();

    // Check if the library is loaded.
    bool IsLoaded();

    // True when all three skeleton-animation entry points resolved. Core RGL API
    // (not an extension); the skeletal scene path auto-disables when false.
    bool IsSkeletalApiAvailable();

    // True when the four intensity-texture entry points (rgl_mesh_set_texture_coords, rgl_texture_create,
    // rgl_texture_destroy, rgl_entity_set_intensity_texture) resolved. Core RGL API; lidar reflectance textures
    // (RGLReflectance.h) are applied only when true.
    bool IsTextureApiAvailable();

    // Optional API. Return false if the loaded RGL lacks Direct mode or rejects it.
    bool EnableDirectIntensity(Node* Raytrace);

    // True when the optional rgl_node_points_udp_publish_set_time_offset (per-capture
    // packet time offset of the UDP extension) resolved. Older libraries lack it.
    bool IsUdpTimeOffsetAvailable();

    // True when the optional rgl_node_points_udp_publish_get_sequence_range and
    // rgl_node_points_udp_publish_set_next_sequence (UDP sequence numbers of the packets of each capture) both
    // resolved. Older libraries lack them.
    bool IsUdpSequenceRangeAvailable();

    // Hooks run right before every wrapped call that synchronizes all RGL graphs (rgl_scene_set_time and the
    // mesh and entity calls): the wall stamp mode settles its UDP captures there, before such a call could take
    // the error of a UDP node away. One hook per owner; a hook's own RGL calls do not run the hooks again.
    void AddBeforeSyncAll(const void* Owner, std::function<void()> Hook);
    void RemoveBeforeSyncAll(const void* Owner);

    // Test seam: called with the value of every rgl_scene_set_time (nullptr clears it).
    void SetSceneTimeTraceForTest(std::function<void(uint64_t)> Trace);

    // Test seam: resolves the UDP extension's entry points rgl_get_extension_info,
    // rgl_node_points_udp_publish_set_time_offset, rgl_node_points_udp_publish_get_sequence_range and
    // rgl_node_points_udp_publish_set_next_sequence from the shared object LibPath instead of the loaded library
    // (as an older library would leave them); nullptr resolves them from the loaded library again. False if
    // LibPath cannot be opened.
    bool UseUdpSymbolsFromForTest(const char* LibPath);
}

// Dynamic loader for libRclcppBridge.so
// Initializes rclcpp before CARLA's DDS so RGL's Ros2InitGuard reuses the existing context.
namespace RclcppBridge
{
    bool Load(const char* LibPath);
    bool Init();
    void Shutdown();
    void Unload();
    bool IsLoaded();
}
