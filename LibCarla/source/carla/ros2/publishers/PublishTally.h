// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

namespace carla {
namespace ros2 {

  /// Outcome of a publisher that writes several topics at once: `all` is what
  /// its Publish() returns (every topic was sent); `any_stamped` tells whether
  /// at least one topic that carries the stamp went out (the stamp then
  /// reached a subscriber). A topic without a stamp (e.g. a bare Pose) counts
  /// for `all` only.
  struct PublishTally {
    bool all = true;
    bool any_stamped = false;

    void Add(bool sent, bool has_stamp) {
      all = all && sent;
      any_stamped = any_stamped || (sent && has_stamp);
    }
  };

} // namespace ros2
} // namespace carla
