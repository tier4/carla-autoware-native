// SPDX-License-Identifier: MIT
//
// Forward declarations for the optional RGL UDP extension.
//
// The lidar-model and udp-options enums and the rgl_node_points_udp_publish
// function are defined in the private RobotecAI/RGL-extension-udp repository,
// which is NOT vendored in the CARLA RGL fork. The values mirror AWSIM's
// RGLNativeTypes.cs so that the CarlaRGL plugin can build (and link via
// dlsym graceful fallback) regardless of whether the runtime
// libRobotecGPULidar.so contains the extension.
//
// Out of scope for this shim (already declared in the public RGL headers):
//   * rgl_status_t, rgl_node_t, rgl_extension_t  — from <rgl/api/core.h>
//   * rgl_get_extension_info                     — declared in core.h:544
//
// At runtime, callers must gate use of rgl_node_points_udp_publish on
// rgl_get_extension_info(RGL_EXTENSION_UDP, ...) returning available=1.

#pragma once

#include <cstdint>

#include <util/disable-ue4-macros.h>
#include <rgl/api/core.h>
#include <util/enable-ue4-macros.h>

// Enum underlying types match AWSIM RGLNativeTypes.cs exactly so the bit
// patterns on the C-ABI boundary line up with the real symbols in
// libRobotecGPULidar.so when the UDP extension is present.
//   * rgl_lidar_model_t : Int32 in AWSIM
//   * rgl_udp_options_t : UInt32 in AWSIM (bit-flag, needs unsigned for safe
//                                          static_cast<rgl_udp_options_t>(uint32_t))

typedef enum : int32_t
{
    RGL_VELODYNE_VLP16      = 1,
    RGL_VELODYNE_VLP32C     = 2,
    RGL_VELODYNE_VLS128     = 3,
    RGL_HESAI_PANDAR_40P    = 4,
    RGL_HESAI_PANDAR_QT64   = 5,
    RGL_HESAI_QT128C2X      = 6,
    RGL_HESAI_PANDAR_128E4X = 7,
    RGL_HESAI_PANDAR_XT32   = 8,
} rgl_lidar_model_t;

typedef enum : uint32_t
{
    RGL_UDP_NO_ADDITIONAL_OPTIONS           = 0,
    RGL_UDP_ENABLE_HESAI_UDP_SEQUENCE       = 1u << 0,
    // RGL_UDP_HIGH_RESOLUTION_MODE doubles Pandar128E4X azimuth density
    // (0.2 -> 0.1 deg) via a two-firing-sequence packet layout. Wired up for
    // the HesaiPandar128E4XHighRes preset in RGLBackendImpl.cpp.
    RGL_UDP_HIGH_RESOLUTION_MODE            = 1u << 1,
    RGL_UDP_UP_CLOSE_BLOCKAGE_DETECTION     = 1u << 2,
    RGL_UDP_FIT_QT64_TO_HESAI_PANDAR_DRIVER = 1u << 3,
} rgl_udp_options_t;

#ifdef __cplusplus
extern "C" {
#endif

// Forward declaration: actual symbol lives in libRobotecGPULidar.so when the
// UDP extension was compiled in (RGL_BUILD_UDP_EXTENSION=ON). When absent,
// the dlsym lookup in RGLDynLoader.cpp returns null and the wrapper returns
// RGL_INVALID_STATE without ever invoking this function.
rgl_status_t rgl_node_points_udp_publish(
    rgl_node_t* node,
    rgl_lidar_model_t lidar_model,
    rgl_udp_options_t udp_options,
    const char* device_ip,
    const char* dest_ip,
    int32_t dest_port);

// Optional (newer UDP extensions only): sets the time offset added to the
// scene time in the packet timestamps of the next graph runs. Looked up with
// dlsym without warning; when absent the wrapper returns RGL_INVALID_STATE
// without calling anything (see RGLDynLoader::IsUdpTimeOffsetAvailable).
rgl_status_t rgl_node_points_udp_publish_set_time_offset(
    rgl_node_t node,
    uint64_t capture_id,
    int64_t offset_ns);

// Optional (newer UDP extensions only): waits for a running graph, then reports
// the capture_id, the UDP sequence number of the first packet and the number of
// packets sent by the node's last execution (packet_count 0 when it did not
// send them all). Looked up like the time offset; absent -> RGL_INVALID_STATE
// (see RGLDynLoader::IsUdpSequenceRangeAvailable).
// Optional (newer UDP extensions only, with get_sequence_range): sets the UDP
// sequence number of the first packet of the next execution; later ones
// continue from it. Absent -> RGL_INVALID_STATE.
rgl_status_t rgl_node_points_udp_publish_set_next_sequence(
    rgl_node_t node,
    uint32_t next_sequence);

rgl_status_t rgl_node_points_udp_publish_get_sequence_range(
    rgl_node_t node,
    uint64_t* out_capture_id,
    uint32_t* out_first_sequence,
    uint32_t* out_packet_count);

#ifdef __cplusplus
}
#endif
