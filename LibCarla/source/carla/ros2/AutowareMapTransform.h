// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/ros2/AutowareLocalizationConfig.h"

#include <cmath>

namespace carla {
namespace ros2 {

/// tier4: a pose in the Autoware map frame (meters, radians, right-handed).
struct AutowareMapPose {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

/// tier4: CARLA world -> Autoware map, with the anchor/scale/yaw corrections of
/// AutowareLocalizationConfig (sensor.other.vehicle_status `reference_*` and
/// `map_to_carla_*` attributes, tier4 5cf27b660): offset from the CARLA anchor,
/// rotate by -map_to_carla_xy_yaw, unscale, then reflect Y (CARLA is
/// left-handed) around the map anchor. `x`, `y`, `z` in meters (CARLA world),
/// `yaw_degrees` the CARLA yaw. The `enabled` flag of the config is ignored.
/// With the default config this is the plain left->right-handed conversion
/// (x, -y, z, -yaw).
inline AutowareMapPose CarlaToAutowareMap(
    const AutowareLocalizationConfig &config,
    double x, double y, double z, double yaw_degrees) {
  constexpr double kPi = 3.1415926535897932384626433832795;
  const double scale =
      std::abs(config.map_to_carla_scale) > 1.0e-9 ? config.map_to_carla_scale : 1.0;
  const double d_carla_x = x - config.reference_carla_base_x;
  const double d_carla_y = y - config.reference_carla_base_y;
  const double c = std::cos(-config.map_to_carla_xy_yaw);
  const double s = std::sin(-config.map_to_carla_xy_yaw);
  const double d_reflected_map_x = (c * d_carla_x - s * d_carla_y) / scale;
  const double d_reflected_map_y = (s * d_carla_x + c * d_carla_y) / scale;
  AutowareMapPose pose;
  pose.x = config.reference_map_x + d_reflected_map_x;
  pose.y = config.reference_map_y - d_reflected_map_y;
  pose.z = config.reference_map_z + (z - config.reference_carla_base_z);
  const double yaw = config.map_to_carla_yaw - yaw_degrees * kPi / 180.0;
  pose.yaw = std::atan2(std::sin(yaw), std::cos(yaw));
  return pose;
}

/// tier4: a CARLA world vector (any unit) expressed in the Autoware map frame:
/// the rotation and reflection part of CarlaToAutowareMap, without the offsets
/// and with the scale.
inline void CarlaToAutowareMapVector(
    const AutowareLocalizationConfig &config,
    double vx, double vy, double vz,
    double &out_x, double &out_y, double &out_z) {
  const double scale =
      std::abs(config.map_to_carla_scale) > 1.0e-9 ? config.map_to_carla_scale : 1.0;
  const double c = std::cos(-config.map_to_carla_xy_yaw);
  const double s = std::sin(-config.map_to_carla_xy_yaw);
  out_x = (c * vx - s * vy) / scale;
  out_y = -(s * vx + c * vy) / scale;
  out_z = vz;
}

} // namespace ros2
} // namespace carla
