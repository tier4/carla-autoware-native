// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Stamp arithmetic of the native ROS 2 outputs, kept free of the middleware
// and of the game engine so that it can be unit tested.
//
// Two paths exist and are never mixed:
//   - sim (default): the frame stamp is the simulation time in double seconds,
//     converted exactly as ROS2::SetTimestamp always did (SimStampFromSeconds),
//     and an IMU sample is that stamp minus its lag, computed in double and
//     clamped at 0 (SimImuStamp). Bit for bit what was published before.
//   - wall (-ros2-stamp-clock=wall): every stamp is an int64 ns value from the
//     StampClock map P(s), split into seconds and nanoseconds only at the end
//     (SplitStampNs). Negative simulation times are not clamped.

#pragma once

#include "carla/ros2/StampClock.h"

#include <cmath>
#include <cstdint>
#include <limits>

namespace carla {
namespace ros2 {

struct RosStamp {
  int32_t seconds{0};
  uint32_t nanoseconds{0};
};

// --- sim path (unchanged arithmetic) ----------------------------------------

/// Frame stamp of the sim path; the conversion ROS2::SetTimestamp(double)
/// has always used (truncating, not rounding).
inline RosStamp SimStampFromSeconds(double timestamp) {
  double integral;
  const double fractional = std::modf(timestamp, &integral);
  const double multiplier = 1000000000.0;
  return RosStamp{
      static_cast<int32_t>(integral),
      static_cast<uint32_t>(fractional * multiplier)};
}

/// IMU sample stamp of the sim path: `time_offset_seconds` before the frame
/// stamp, in double seconds, clamped at 0.
inline RosStamp SimImuStamp(RosStamp frame, double time_offset_seconds) {
  double t = static_cast<double>(frame.seconds) + 1e-9 * static_cast<double>(frame.nanoseconds)
      - time_offset_seconds;
  if (t < 0.0) {
    t = 0.0;
  }
  RosStamp stamp;
  stamp.seconds = static_cast<int32_t>(t);
  stamp.nanoseconds = static_cast<uint32_t>((t - static_cast<double>(stamp.seconds)) * 1e9);
  return stamp;
}

// --- wall path (int64 ns) ---------------------------------------------------

/// Simulation time in int64 ns: s_ns = llround(seconds * 1e9).
inline int64_t SimTimeNs(double seconds) {
  return static_cast<int64_t>(std::llround(seconds * 1e9));
}

/// Splits a stamp in ns into ROS seconds and nanoseconds (floor division, so
/// the nanoseconds are always in [0, 1e9)). False if the seconds do not fit
/// in int32 (ROS builtin_interfaces/Time); *out is then unchanged.
inline bool SplitStampNs(int64_t stamp_ns, RosStamp *out) {
  constexpr int64_t kNs = 1'000'000'000;
  int64_t sec = stamp_ns / kNs;
  int64_t rem = stamp_ns % kNs;
  if (rem < 0) {
    rem += kNs;
    --sec;
  }
  if (sec < std::numeric_limits<int32_t>::min() || sec > std::numeric_limits<int32_t>::max()) {
    return false;
  }
  out->seconds = static_cast<int32_t>(sec);
  out->nanoseconds = static_cast<uint32_t>(rem);
  return true;
}

/// Wall path IMU stamp: P(s_k - lag) by a lookup in the StampClock (the
/// interval that covers the sample's own simulation time, not the frame's).
/// Negative s_k - lag is kept (interval 0 covers it). Never called in the sim
/// path (clock == nullptr there).
inline int64_t ImuSampleStampNs(StampClock *clock, int64_t s_k_ns, int64_t lag_ns) {
  const int64_t s_eff = stamp_clock_detail::Sat(static_cast<__int128>(s_k_ns) - lag_ns);
  return clock->Lookup(s_eff).stamp_ns;
}

// --- back_ns ----------------------------------------------------------------

/// Largest span an output may point before s_k (L_back):
/// max(IMU lag max, LiDAR capture shift max + max(0, -min(d+f))).
inline int64_t StampBackNs(int64_t imu_lag_max_ns, int64_t lidar_shift_max_ns,
                           int64_t lidar_min_d_plus_f_ns) {
  const int64_t lidar = lidar_shift_max_ns + (lidar_min_d_plus_f_ns < 0 ? -lidar_min_d_plus_f_ns : 0);
  return imu_lag_max_ns > lidar ? imu_lag_max_ns : lidar;
}

/// Inputs of the default back_ns (decided at start, printed in the start line).
///
/// The longest tick (simulation time step, s_k - s_{k-1}, or s_0 for the
/// first tick of an episode) wall mode supports: 100 ms (10 Hz) plus 1 us.
/// The engine adds a float delta to a double: a 0.1 s step lands as
/// 100'000'002 ns, so a nominal 10 Hz tick must pass; 1 us covers the float
/// rounding of any step up to 0.1 s by far while staying far below a real
/// longer step. Samples of a frame lie within one tick before s_k (lag <
/// delta), so the same value bounds the IMU lag. A longer tick is a fatal
/// error (StampClockRuntime::OnTick).
constexpr int64_t kStampMaxTickNs = 100'001'000;
constexpr int64_t kStampImuLagMaxNs = kStampMaxTickNs;
/// LiDAR capture shift: the velocity distortion mode moves the scene time one
/// rotation back, floor(1e9 / 10 Hz) = 100'000'000 ns; the firing and instant
/// modes do not shift (0). The largest one is used.
constexpr int64_t kStampLidarShiftMaxNs = 100'000'000;
/// min(d + f) (packet time offset d plus per-point firing offset f) over the
/// UDP packet models and return modes of the supported configuration; the
/// smallest value of the table is 9'600 ns. Positive, so it adds nothing to
/// back_ns.
constexpr int64_t kStampLidarMinDPlusFNs = 9'600;

inline int64_t DefaultStampBackNs() {
  return StampBackNs(kStampImuLagMaxNs, kStampLidarShiftMaxNs, kStampLidarMinDPlusFNs);
}

}  // namespace ros2
}  // namespace carla
