#pragma once
#include <stdint.h>

struct TaigaLidar;
struct TaigaLidarPose {
    float x, y, z;          // metres in world coordinates
    float qx, qy, qz, qw;   // unit quaternion rotating sensor vectors into world
};

// Cumulative counters for one sensor, through its last completed packet group.
struct TaigaLidarPacketStats {
    uint64_t sent, expired, send_errors, max_consecutive_losses, completed_ms;
};

// Stable ID. First submission supplies local XYZ and optional triangle indices.
// Subsequent frames supply only a transform or new XYZ with identical topology.
struct TaigaLidarInstance {
    uint64_t id;
    const float* xyz;
    const uint32_t* indices;
    uint32_t vertex_count, triangle_count;
    float transform[12]; // row-major 3x4, local coordinates to world metres
    uint32_t ego;         // 1 for the platform carrying the sensor
    uint32_t reset;       // teleport, spawn, or topology replacement
};

// Parallel to instances. Zero initialize for ordinary or unchanged geometry.
// On spawn/reset xyz is the bind position. Supply stride packed words per vertex
// (low 16 bits: global bone, high 16: UNORM weight), then only the palette
// on deformation. Matrices are row-major 4x4, row-vector convention.
struct TaigaLidarSkin {
    const uint32_t* influences;
    const float* matrices;
    uint32_t stride, bones;
};

// Reflectivity quantiles [12 classes][7 bins][101], 12 correlation weights, then
// 2^20 normal lattice values. Distances use XY in the supplied base frame.
constexpr uint32_t taiga_reflectivity_size = 12*7*101+12+(1u<<20);
extern "C" {
int taiga_lidar_set_skinned_instances(TaigaLidar*, const TaigaLidarInstance*, uint32_t count,
    int64_t begin_ms, int64_t end_ms, const uint8_t* classes, const TaigaLidarSkin* skins) noexcept;
// Call after set_scene with one class per triangle. One row-major sensor-to-base
// 3x4 transform per device (metres). All buffers are copied. Default is off.
int taiga_lidar_set_reflectivity(TaigaLidar*, const float* model, uint32_t floats,
    const uint8_t* classes, uint32_t triangles, const float* mounts, uint32_t sensors) noexcept;
int taiga_lidar_set_labeled_instances(TaigaLidar*, const TaigaLidarInstance*, uint32_t count,
    int64_t begin_ms, int64_t end_ms, const uint8_t* classes) noexcept;
// Full list per interval. Missing IDs are retired. Pointers borrowed for this call only.
int taiga_lidar_set_instances(TaigaLidar*, const TaigaLidarInstance*, uint32_t count,
                              int64_t begin_ms, int64_t end_ms) noexcept;
TaigaLidar* taiga_lidar_create(const char* config_path, int64_t epoch_ms) noexcept;
// Wall-clock streaming. Drive step() continuously on a dedicated worker.
TaigaLidar* taiga_lidar_create_continuous(const char* config_path) noexcept;
// Offline replay. Same simulation timestamps, no wall-clock UDP pacing.
TaigaLidar* taiga_lidar_create_unpaced(const char* config_path) noexcept;
// Live UTC motion only. Missing the specified microsecond discards the packet.
TaigaLidar* taiga_lidar_create_deadline(const char* config_path, uint32_t delay_us) noexcept;
// Immutable static scene on the caller's current device and one distinct
// CUDA ordinal. 1..10000 us selects deadline mode, 0 selects unpaced replay.
TaigaLidar* taiga_lidar_create_paired_motion(const char* config_path, uint32_t delay_us,
    const float* xyz, uint32_t triangles, int32_t alternate_device) noexcept;
// One continuous UTC/sequence stream. Choose the resident copy per millisecond:
// 0 for the original GPU, 1 for the alternate. Serialize calls on the handle.
int taiga_lidar_step_motion_on(TaigaLidar*, int64_t utc_ms, uint32_t offset_ns,
    const TaigaLidarPose* poses, uint32_t sensor_count, uint32_t copy) noexcept;
int taiga_lidar_get_packet_stats(TaigaLidar*, uint32_t sensor, TaigaLidarPacketStats* out) noexcept;
int taiga_lidar_set_scene(TaigaLidar*, const float* xyz, uint32_t triangle_count) noexcept;
// Two matching triangle soups in world metres. Clamps firing times to [begin_ms,end_ms].
// Serialized with step calls. count=0 clears only the dynamic layer.
int taiga_lidar_set_dynamic_scene(TaigaLidar*, const float* previous, const float* current,
                                  uint32_t count, int64_t begin_ms, int64_t end_ms) noexcept;
int taiga_lidar_set_pose(TaigaLidar*, uint32_t sensor, float x, float y, float z,
                         float roll, float pitch, float yaw) noexcept;
// One millisecond, eight 250 us knots per sensor, sensor-major order.
// offset_ns is slice start minus first knot time, in [250000, 500000).
int taiga_lidar_step_motion(TaigaLidar*, int64_t utc_ms, uint32_t offset_ns,
                             const TaigaLidarPose* poses, uint32_t sensor_count) noexcept;
int taiga_lidar_step(TaigaLidar*, uint32_t duration_ms) noexcept;
const char* taiga_lidar_last_error() noexcept;
void taiga_lidar_destroy(TaigaLidar*) noexcept;
}
