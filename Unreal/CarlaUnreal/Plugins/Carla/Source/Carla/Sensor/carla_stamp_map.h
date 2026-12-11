/*
 * Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
 * de Barcelona (UAB).
 *
 * This work is licensed under the terms of the MIT license.
 * For a copy, see <https://opensource.org/licenses/MIT>.
 */

/*
 * One interval of the simulator's stamp map, handed by value to the optional
 * set_time_map functions of raw sink libraries (for example
 * carla_imu_raw_sink_set_time_map_v1). Plain C types only.
 *
 * The interval covers the simulation times (s_lo_ns, s_hi_ns]. Inside it the
 * stamp offset moves linearly from o_lo_ns to o_hi_ns:
 *   P(s) = s + o_lo + floor_div((o_hi - o_lo) * (s - s_lo), s_hi - s_lo)
 * When lo_unbounded is not 0 the interval is the first of an episode,
 * (-inf, s_hi_ns] with o_lo_ns == o_hi_ns, and s_lo_ns is not used.
 * All times are int64 nanoseconds.
 *
 * The simulator and every sink library each carry a copy of this file. Keep
 * the copies identical.
 */

#ifndef CARLA_STAMP_MAP_H
#define CARLA_STAMP_MAP_H

#include <stddef.h>
#include <stdint.h>

typedef struct carla_stamp_interval_v1 {
  uint32_t episode;
  uint64_t k;           /* interval number, increasing within an episode */
  int64_t s_lo_ns;
  int64_t s_hi_ns;
  int64_t o_lo_ns;
  int64_t o_hi_ns;
  uint8_t lo_unbounded;
} carla_stamp_interval_v1;

#endif /* CARLA_STAMP_MAP_H */
