// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/ros2/AutowareDetectionModel.h"

#include <boost/json.hpp>
#include <boost/uuid/name_generator_sha1.hpp>
#include <stdexcept>

namespace carla {
namespace ros2 {
namespace autoware_objects {

std::array<uint8_t, 16> Uuid5(const std::array<uint8_t, 16> &ns, const std::string &name) {
  boost::uuids::uuid namespace_id;
  std::copy(ns.begin(), ns.end(), namespace_id.begin());
  const auto id = boost::uuids::name_generator_sha1(namespace_id)(name);
  std::array<uint8_t, 16> bytes;
  std::copy(id.begin(), id.end(), bytes.begin());
  return bytes;
}

namespace {
namespace json = boost::json;

uint8_t ClassLabel(json::string_view name) {
  uint8_t label;
  if (!LabelFromName(std::string(name), label)) {
    throw std::runtime_error("unknown class '" + std::string(name) + "'");
  }
  return label;
}

DetectionLut ReadTable(const json::object &table) {
  DetectionLut lut;
  lut.distance_edges = json::value_to<std::vector<double>>(table.at("distance_edges_m"));
  lut.points_edges = json::value_to<std::vector<double>>(table.at("points_edges"));
  const auto &rows = table.at("probability").as_array();
  if (rows.size() + 1u != lut.distance_edges.size()) {
    throw std::runtime_error("probability rows do not match distance edges");
  }
  for (const auto &row : rows) {
    if (row.as_array().size() + 1u != lut.points_edges.size()) {
      throw std::runtime_error("probability columns do not match points edges");
    }
    for (const auto &p : row.as_array()) {
      lut.probability.push_back(p.to_number<double>());
    }
  }
  std::string why;
  if (!lut.Valid(&why)) {
    throw std::runtime_error(why);
  }
  return lut;
}
}  // namespace

bool ParseDetectionModelJson(const std::string &text, DetectionModelKind kind,
    DetectionModel &out, std::string &error) {
  try {
    json::parse_options options;
    options.numbers = json::number_precision::precise;
    const auto document = json::parse(text, {}, options);
    const auto &root = document.as_object();
    if (root.at("schema") != "carla_autoware_detection_model/v1") {
      throw std::runtime_error("unsupported detection model schema");
    }
    DetectionModel model;
    model.kind = kind;
    if (const auto *v = root.if_contains("description")) {
      model.description = json::value_to<std::string>(*v);
    }
    if (const auto *v = root.if_contains("interpolation")) {
      model.bilinear = v->as_string() == "bilinear";
    }
    if (const auto *v = root.if_contains("class_fallbacks")) {
      for (const auto &entry : v->as_object()) {
        model.fallbacks[ClassLabel(entry.key())] = ClassLabel(entry.value().as_string());
      }
    }
    if (const auto *v = root.if_contains("persistence")) {
      for (const auto &entry : v->at("tau_s").as_object()) {
        const double tau = entry.value().to_number<double>();
        if (tau < 0.0) {
          throw std::runtime_error("negative persistence.tau_s");
        }
        model.persistence_tau[ClassLabel(entry.key())] = tau;
      }
    }
    if (const auto *v = root.if_contains("output_range_base_link_m")) {
      model.output_range_base_link = json::value_to<std::vector<double>>(*v);
      if (model.output_range_base_link.size() != 6u) {
        throw std::runtime_error("output_range_base_link_m needs 6 values");
      }
    }
    if (kind == DetectionModelKind::Lut) {
      for (const auto &entry : root.at("classes").as_object()) {
        model.lut.emplace(ClassLabel(entry.key()), ReadTable(entry.value().as_object()));
      }
      if (model.lut.empty()) {
        throw std::runtime_error("no class tables");
      }
    } else if (kind == DetectionModelKind::Logistic) {
      for (const auto &entry : root.at("logistic").as_object()) {
        const auto &params = entry.value().as_object();
        const auto coefficient = [&params](const char *key) {
          const auto *value = params.if_contains(key);
          return value ? value->to_number<double>() : 0.0;
        };
        DetectionLogistic m;
        m.intercept = params.at("intercept").to_number<double>();
        m.coef_log1p_points = coefficient("coef_log1p_points");
        m.coef_distance_m = coefficient("coef_distance_m");
        m.coef_interaction = coefficient("coef_interaction");
        model.logistic.emplace(ClassLabel(entry.key()), m);
      }
      if (model.logistic.empty()) {
        throw std::runtime_error("no logistic classes");
      }
    } else {
      throw std::runtime_error("a passthrough model has no file");
    }
    out = std::move(model);
    return true;
  } catch (const std::exception &e) {
    error = e.what();
    return false;
  }
}

}  // namespace autoware_objects
}  // namespace ros2
}  // namespace carla
