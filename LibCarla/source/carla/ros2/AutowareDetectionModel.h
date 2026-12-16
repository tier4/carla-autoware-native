// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: simulated object detection of sensor.other.autoware_objects. Decides
// which ground-truth objects are output as detections, from the object's
// class, LiDAR point count and distance, then applies the position noise and
// the random misses of scenario_simulator_v2 (noise model v1). Kept apart from
// the ground truth: the ground truth never goes through this model.
// Header-only.

#pragma once

#include "carla/ros2/AutowareObjects.h"


#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace carla {
namespace ros2 {
namespace autoware_objects {

// ===========================================================================
// Random numbers (identical on every platform and standard library)
// ===========================================================================

/// splitmix64-seeded xoshiro256** generator. The C++ standard leaves the
/// output of std:: distributions implementation-defined, so the draws are made
/// here to keep a fixed seed reproducible across compilers.
class Rng {
public:
  explicit Rng(uint64_t seed = 0u) { Seed(seed); }

  void Seed(uint64_t seed) {
    uint64_t x = seed;
    for (auto &s : _s) {
      x += 0x9E3779B97F4A7C15ull;
      uint64_t z = x;
      z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
      s = z ^ (z >> 31);
    }
  }

  uint64_t Next() {
    const uint64_t result = Rotl(_s[1] * 5u, 7) * 9u;
    const uint64_t t = _s[1] << 17;
    _s[2] ^= _s[0];
    _s[3] ^= _s[1];
    _s[1] ^= _s[2];
    _s[0] ^= _s[3];
    _s[2] ^= t;
    _s[3] = Rotl(_s[3], 45);
    return result;
  }

  /// Uniform in [0, 1).
  double Uniform() { return static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0); }

  /// Standard normal (Box-Muller; one value per call, two uniforms consumed).
  double Normal() {
    constexpr double kTwoPi = 6.283185307179586476925286766559;
    double u1 = Uniform();
    const double u2 = Uniform();
    if (u1 < 1.0e-300) {
      u1 = 1.0e-300;
    }
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
  }

private:
  static uint64_t Rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
  uint64_t _s[4] = {0u, 0u, 0u, 0u};
};

/// Seed of the random stream of one object in one sample: a function of the
/// sensor seed, the object's UUID and the sample index only, so an object's
/// draws do not depend on which other objects exist or on the order they are
/// visited in, and a run with the same seed, identities and sample sequence
/// reproduces them exactly.
inline uint64_t ObjectSampleSeed(uint64_t seed, const std::array<uint8_t, 16> &uuid, uint64_t sample_index) {
  const auto mix = [](uint64_t z) {
    z += 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  };
  uint64_t lo = 0u, hi = 0u;
  for (int i = 0; i < 8; ++i) {
    lo |= static_cast<uint64_t>(uuid[i]) << (8 * i);
    hi |= static_cast<uint64_t>(uuid[8 + i]) << (8 * i);
  }
  return mix(mix(mix(seed) ^ lo) ^ hi) ^ mix(sample_index + 0x632BE59BD9B4E019ull);
}

// ===========================================================================
// Detection probability models
// ===========================================================================

enum class DetectionModelKind : uint8_t {
  /// Every evaluated object with at least `min_points` (estimated full
  /// resolution) points is detected; probability 0 or 1. With min_points 1
  /// this is scenario_simulator_v2's "seen by the LiDAR" rule; with no LiDAR
  /// visibility source (clairvoyant) every object in range is detected.
  Passthrough = 0u,
  /// Empirical probability table per class over (distance, points).
  Lut = 1u,
  /// Logistic model per class: p = sigmoid(b0 + b1*log1p(points) + b2*d + b3*log1p(points)*d).
  Logistic = 2u,
};

struct DetectionLut {
  std::vector<double> distance_edges;  // m, ascending, >= 2 values
  std::vector<double> points_edges;    // full-resolution points, ascending, >= 2 values
  std::vector<double> probability;     // [distance bin][points bin], row-major
  std::vector<double> samples;         // same shape (optional)

  std::size_t DistanceBins() const { return distance_edges.size() - 1u; }
  std::size_t PointsBins() const { return points_edges.size() - 1u; }
  double At(std::size_t d, std::size_t p) const { return probability[d * PointsBins() + p]; }

  bool Valid(std::string *error = nullptr) const {
    const auto fail = [error](const std::string &m) {
      if (error != nullptr) *error = m;
      return false;
    };
    if (distance_edges.size() < 2u || points_edges.size() < 2u) {
      return fail("a table needs at least two distance edges and two points edges");
    }
    if (!std::is_sorted(distance_edges.begin(), distance_edges.end()) ||
        !std::is_sorted(points_edges.begin(), points_edges.end())) {
      return fail("bin edges must be ascending");
    }
    if (probability.size() != DistanceBins() * PointsBins()) {
      return fail("probability has the wrong shape");
    }
    if (!samples.empty() && samples.size() != probability.size()) {
      return fail("samples has the wrong shape");
    }
    for (double p : probability) {
      if (!(p >= 0.0 && p <= 1.0)) {
        return fail("probabilities must be in [0, 1]");
      }
    }
    return true;
  }
};

struct DetectionLogistic {
  double intercept = 0.0;
  double coef_log1p_points = 0.0;
  double coef_distance_m = 0.0;
  double coef_interaction = 0.0;  // log1p(points) * distance
};

namespace detail {

/// Index of the bin of `v` ([edges[i], edges[i+1])), clamped to the table.
inline std::size_t BinIndex(const std::vector<double> &edges, double v) {
  const auto it = std::upper_bound(edges.begin(), edges.end(), v);
  std::ptrdiff_t i = static_cast<std::ptrdiff_t>(it - edges.begin()) - 1;
  const std::ptrdiff_t last = static_cast<std::ptrdiff_t>(edges.size()) - 2;
  return static_cast<std::size_t>(std::max<std::ptrdiff_t>(0, std::min(i, last)));
}

/// Bin center (the last bin of the points axis is open-ended: its center is
/// its lower edge times 1.5 so interpolation does not run past its data).
inline double Center(const std::vector<double> &edges, std::size_t i, bool open_last) {
  if (open_last && i + 2u == edges.size()) {
    return edges[i] * 1.5 + 0.5;
  }
  return 0.5 * (edges[i] + edges[i + 1u]);
}

/// Linear interpolation weights of `v` over the bin centers of an axis.
inline void Weights(const std::vector<double> &edges, double v, bool open_last,
    std::size_t &i0, std::size_t &i1, double &w1,
    double (*map)(double)) {
  const std::size_t n = edges.size() - 1u;
  const std::size_t b = BinIndex(edges, v);
  const double mv = map(v);
  const double cb = map(Center(edges, b, open_last));
  if (n == 1u) {
    i0 = i1 = b;
    w1 = 0.0;
    return;
  }
  if (mv <= cb) {
    if (b == 0u) { i0 = i1 = 0u; w1 = 0.0; return; }
    i0 = b - 1u;
    i1 = b;
  } else {
    if (b + 1u >= n) { i0 = i1 = b; w1 = 0.0; return; }
    i0 = b;
    i1 = b + 1u;
  }
  const double c0 = map(Center(edges, i0, open_last));
  const double c1 = map(Center(edges, i1, open_last));
  w1 = c1 > c0 ? std::min(1.0, std::max(0.0, (mv - c0) / (c1 - c0))) : 0.0;
}

inline double Identity(double v) { return v; }
inline double Log1p(double v) { return std::log1p(std::max(0.0, v)); }

}  // namespace detail

/// Probability of detection of one object.
class DetectionModel {
public:
  DetectionModelKind kind = DetectionModelKind::Passthrough;
  /// Passthrough: the points an object needs to be detected.
  double min_points = 1.0;
  /// Lut: interpolate between bin centers (bilinear; points axis in
  /// log1p space; a points value below the first non-zero edge stays in the
  /// zero-points bin) instead of taking the bin's value.
  bool bilinear = false;
  std::map<uint8_t, DetectionLut> lut;
  std::map<uint8_t, DetectionLogistic> logistic;
  /// Class -> class whose table it uses instead of its own (too little data
  /// for its own table, which the file may still carry for reference).
  std::map<uint8_t, uint8_t> fallbacks;
  std::string description;
  /// Correlation time [s] of each class's detections ("persistence.tau_s"):
  /// see DetectionPersistence. Missing or 0: independent draws per sample.
  std::map<uint8_t, double> persistence_tau;
  /// The detector outputs no box whose centre, in the ego's base_link frame,
  /// lies outside [x_min, y_min, z_min, x_max, y_max, z_max]
  /// ("output_range_base_link_m"); empty: no limit.
  std::vector<double> output_range_base_link;

  /// Correlation time of a class: its own entry (the file lists only classes
  /// with enough data), else its fallback's; 0 if neither.
  double PersistenceTau(uint8_t label) const {
    auto it = persistence_tau.find(label);
    if (it == persistence_tau.end()) {
      auto fb = fallbacks.find(label);
      if (fb != fallbacks.end()) {
        it = persistence_tau.find(fb->second);
      }
    }
    return it == persistence_tau.end() ? 0.0 : it->second;
  }

  /// Whether an object centre (base_link frame, m) is inside the output range.
  bool InOutputRange(double x, double y, double z) const {
    if (output_range_base_link.size() != 6u) {
      return true;
    }
    const auto &r = output_range_base_link;
    return x >= r[0] && y >= r[1] && z >= r[2] && x <= r[3] && y <= r[4] && z <= r[5];
  }

  /// P(detected | class, full-resolution points, distance). `points` NaN
  /// means no point count (clairvoyant): Passthrough detects, the tables use
  /// their highest points bin (the visibility is not modelled).
  double Probability(uint8_t label, double points, double distance_m) const {
    switch (kind) {
      case DetectionModelKind::Passthrough:
        return std::isnan(points) || points >= min_points ? 1.0 : 0.0;
      case DetectionModelKind::Lut: {
        const DetectionLut *table = Find(lut, label);
        if (table == nullptr) {
          return std::isnan(points) || points >= min_points ? 1.0 : 0.0;
        }
        const double pts = std::isnan(points) ? table->points_edges.back() : points;
        return LookUp(*table, pts, distance_m);
      }
      case DetectionModelKind::Logistic: {
        const DetectionLogistic *m = Find(logistic, label);
        if (m == nullptr) {
          return std::isnan(points) || points >= min_points ? 1.0 : 0.0;
        }
        if (std::isnan(points)) {
          return 1.0;
        }
        const double lp = std::log1p(std::max(0.0, points));
        const double z = m->intercept + m->coef_log1p_points * lp +
            m->coef_distance_m * distance_m + m->coef_interaction * lp * distance_m;
        return 1.0 / (1.0 + std::exp(-z));
      }
    }
    return 1.0;
  }

  double LookUp(const DetectionLut &t, double points, double distance_m) const {
    if (!bilinear) {
      return t.At(detail::BinIndex(t.distance_edges, distance_m),
                  detail::BinIndex(t.points_edges, points));
    }
    std::size_t d0, d1, p0, p1;
    double wd, wp;
    detail::Weights(t.distance_edges, distance_m, false, d0, d1, wd, &detail::Identity);
    const bool zero_bin = t.points_edges.front() <= 0.0 && t.points_edges.size() > 2u &&
        points < t.points_edges[1];
    if (zero_bin) {
      p0 = p1 = 0u;
      wp = 0.0;
    } else {
      detail::Weights(t.points_edges, points, true, p0, p1, wp, &detail::Log1p);
      if (t.points_edges.front() <= 0.0 && t.points_edges.size() > 2u && p0 == 0u) {
        // Never blend the zero-points bin into a non-zero count.
        p0 = p1;
        wp = 0.0;
      }
    }
    const double a = (1.0 - wp) * t.At(d0, p0) + wp * t.At(d0, p1);
    const double b = (1.0 - wp) * t.At(d1, p0) + wp * t.At(d1, p1);
    return std::min(1.0, std::max(0.0, (1.0 - wd) * a + wd * b));
  }

private:
  template <typename T>
  const T *Find(const std::map<uint8_t, T> &tables, uint8_t label) const {
    auto fb = fallbacks.find(label);
    if (fb != fallbacks.end()) {
      auto it = tables.find(fb->second);
      if (it != tables.end()) {
        return &it->second;
      }
    }
    auto it = tables.find(label);
    return it != tables.end() ? &it->second : nullptr;
  }
};

// ===========================================================================
// JSON tables (schema "carla_autoware_detection_model/v1")
// ===========================================================================

namespace detail {

inline std::vector<double> ReadVector(const JsonValue &node) {
  if (node.type != JsonValue::Type::Array) {
    throw std::runtime_error("expected an array");
  }
  std::vector<double> v;
  v.reserve(node.array.size());
  for (const auto &e : node.array) {
    v.push_back(e.AsNumber());
  }
  return v;
}

inline std::vector<double> ReadMatrix(const JsonValue &node, std::size_t &rows, std::size_t &cols) {
  if (node.type != JsonValue::Type::Array) {
    throw std::runtime_error("expected an array of rows");
  }
  std::vector<double> v;
  rows = 0u;
  cols = 0u;
  for (const auto &row : node.array) {
    const std::vector<double> r = ReadVector(row);
    if (rows == 0u) {
      cols = r.size();
    } else if (r.size() != cols) {
      throw std::runtime_error("ragged matrix");
    }
    v.insert(v.end(), r.begin(), r.end());
    ++rows;
  }
  return v;
}

inline std::string StringOr(const JsonValue &root, const std::string &key, const std::string &fallback) {
  const JsonValue *v = root.Find(key);
  return v == nullptr ? fallback : v->AsString();
}

inline double NumberOr(const JsonValue &root, const std::string &key, double fallback) {
  const JsonValue *v = root.Find(key);
  return v == nullptr ? fallback : v->AsNumber();
}

}  // namespace detail

/// Parses a detection model file. `kind` selects which part of the file is
/// used ("lut" or "logistic"). Returns false with a message on any schema
/// error; `out` is then left unchanged.
inline bool ParseDetectionModelJson(const std::string &json, DetectionModelKind kind,
    DetectionModel &out, std::string &error) {
  try {
    const JsonValue root = JsonReader::Parse(json);
    if (root.type != JsonValue::Type::Object) {
      error = "the file is not a JSON object";
      return false;
    }
    const std::string schema = detail::StringOr(root, "schema", "");
    if (schema != "carla_autoware_detection_model/v1") {
      error = "unsupported schema '" + schema + "'";
      return false;
    }
    DetectionModel model;
    model.kind = kind;
    model.description = detail::StringOr(root, "description", "");
    model.bilinear = detail::StringOr(root, "interpolation", "nearest") == "bilinear";
    if (const JsonValue *fb = root.Find("class_fallbacks")) {
      for (const auto &entry : fb->object) {
        uint8_t from = 0u, to = 0u;
        if (!LabelFromName(entry.first, from) || !LabelFromName(entry.second.AsString(), to)) {
          error = "bad class_fallbacks entry '" + entry.first + "'";
          return false;
        }
        model.fallbacks[from] = to;
      }
    }
    if (const JsonValue *persistence = root.Find("persistence")) {
      for (const auto &entry : persistence->At("tau_s").object) {
        uint8_t label = 0u;
        if (!LabelFromName(entry.first, label) || entry.second.AsNumber() < 0.0) {
          error = "bad persistence.tau_s entry '" + entry.first + "'";
          return false;
        }
        model.persistence_tau[label] = entry.second.AsNumber();
      }
    }
    if (const JsonValue *range = root.Find("output_range_base_link_m")) {
      model.output_range_base_link = detail::ReadVector(*range);
      if (model.output_range_base_link.size() != 6u) {
        error = "output_range_base_link_m needs 6 values (x_min, y_min, z_min, x_max, y_max, z_max)";
        return false;
      }
    }
    if (kind == DetectionModelKind::Lut) {
      for (const auto &entry : root.At("classes").object) {
        uint8_t label = 0u;
        if (!LabelFromName(entry.first, label)) {
          error = "unknown class '" + entry.first + "'";
          return false;
        }
        DetectionLut t;
        t.distance_edges = detail::ReadVector(entry.second.At("distance_edges_m"));
        t.points_edges = detail::ReadVector(entry.second.At("points_edges"));
        std::size_t rows = 0u, cols = 0u;
        t.probability = detail::ReadMatrix(entry.second.At("probability"), rows, cols);
        if (rows + 1u != t.distance_edges.size() || cols + 1u != t.points_edges.size()) {
          error = "class " + entry.first + ": probability shape does not match the edges";
          return false;
        }
        if (const JsonValue *s = entry.second.Find("samples")) {
          t.samples = detail::ReadMatrix(*s, rows, cols);
        }
        std::string why;
        if (!t.Valid(&why)) {
          error = "class " + entry.first + ": " + why;
          return false;
        }
        model.lut[label] = std::move(t);
      }
      if (model.lut.empty()) {
        error = "no class tables";
        return false;
      }
    } else if (kind == DetectionModelKind::Logistic) {
      const JsonValue *node = root.Find("logistic");
      if (node == nullptr || node->type != JsonValue::Type::Object) {
        error = "the file has no logistic model";
        return false;
      }
      for (const auto &entry : node->object) {
        uint8_t label = 0u;
        if (!LabelFromName(entry.first, label)) {
          error = "unknown class '" + entry.first + "'";
          return false;
        }
        DetectionLogistic m;
        m.intercept = entry.second.At("intercept").AsNumber();
        m.coef_log1p_points = detail::NumberOr(entry.second, "coef_log1p_points", 0.0);
        m.coef_distance_m = detail::NumberOr(entry.second, "coef_distance_m", 0.0);
        m.coef_interaction = detail::NumberOr(entry.second, "coef_interaction", 0.0);
        model.logistic[label] = m;
      }
    } else {
      error = "a passthrough model has no file";
      return false;
    }
    out = std::move(model);
    return true;
  } catch (const std::exception &e) {
    error = e.what();
    return false;
  }
}

// ===========================================================================
// Detection of one sample
// ===========================================================================

/// scenario_simulator_v2 noise model v1 (detectedObjectPositionStandardDeviation,
/// detectedObjectMissingProbability), applied to the objects the model detected.
struct DetectionNoise {
  double position_stddev = 0.0;      // m, map-frame x and y independently
  double missing_probability = 0.0;  // per object and sample
};

/// Detections that persist in time, as a real detector's do: per object, a
/// two-state continuous-time Markov chain whose stationary probability is the
/// model's p and whose correlation time is tau:
///   P(detected now | state dt ago) = p + (state - p) * exp(-dt / tau).
/// tau = 0 (or the first sample of an object) is an independent draw with p.
/// Fitted on real data at 1 s spacing; using it at the simulator's sample
/// period assumes the chain is Markov at that scale.
class DetectionPersistence {
public:
  /// Probability that the object is detected in this sample, given its state
  /// in its previous sample (if any) and the model's p.
  double Probability(uint32_t actor_id, double t, double p, double tau) const {
    auto it = _state.find(actor_id);
    if (tau <= 0.0 || it == _state.end()) {
      return p;
    }
    const double dt = t - it->second.second;
    if (!(dt > 0.0) || dt > 20.0 * tau) {
      return p;
    }
    const double a = std::exp(-dt / tau);
    const double prev = it->second.first ? 1.0 : 0.0;
    return std::min(1.0, std::max(0.0, p + (prev - p) * a));
  }

  void Record(uint32_t actor_id, double t, bool detected) { _state[actor_id] = {detected, t}; }

  template <typename IsAlive>
  void Prune(IsAlive &&is_alive) {
    for (auto it = _state.begin(); it != _state.end();) {
      it = is_alive(it->first) ? std::next(it) : _state.erase(it);
    }
  }

private:
  std::unordered_map<uint32_t, std::pair<bool, double>> _state;
};

struct DetectionDecision {
  double probability = 1.0;  // from the model
  bool detected = false;     // after the model draw and the random miss
  double dx = 0.0;           // map-frame position noise, m
  double dy = 0.0;
};

/// Decides one object. The draws are made in a fixed order and always made,
/// whatever the parameters, so changing one parameter does not shift the
/// random sequence of the others: model draw, miss draw, two normals.
/// `persistence` (optional) carries each object's previous state: the model
/// draw then follows DetectionPersistence with the class's tau, and the
/// object's new state (before the random miss) is recorded at time `t`.
inline DetectionDecision DecideDetection(
    const DetectionModel &model, const DetectionNoise &noise, Rng &rng,
    uint8_t label, double points, double distance_m, bool evaluable,
    DetectionPersistence *persistence = nullptr, uint32_t actor_id = 0u, double t = 0.0) {
  DetectionDecision d;
  const double u_model = rng.Uniform();
  const double u_miss = rng.Uniform();
  const double nx = rng.Normal();
  const double ny = rng.Normal();
  if (!evaluable) {
    d.probability = 0.0;
    return d;
  }
  d.probability = model.Probability(label, points, distance_m);
  double p = d.probability;
  if (persistence != nullptr) {
    p = persistence->Probability(actor_id, t, d.probability, model.PersistenceTau(label));
  }
  const bool model_detected = u_model < p;
  if (persistence != nullptr) {
    persistence->Record(actor_id, t, model_detected);
  }
  d.detected = model_detected && !(u_miss < noise.missing_probability);
  if (noise.position_stddev > 0.0) {
    d.dx = nx * noise.position_stddev;
    d.dy = ny * noise.position_stddev;
  }
  return d;
}

} // namespace autoware_objects
} // namespace ros2
} // namespace carla
