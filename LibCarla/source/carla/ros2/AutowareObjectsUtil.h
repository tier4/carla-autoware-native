// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: small self-contained helpers of sensor.other.autoware_objects that
// would otherwise need Boost libraries CARLA does not build (uuid,
// property_tree): SHA-1 for name-based (version 5) UUIDs and a minimal JSON
// reader for the detection model tables.

#pragma once

#include <array>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace carla {
namespace ros2 {
namespace autoware_objects {

// ===========================================================================
// SHA-1 (FIPS 180-4) and RFC 4122 version 5 UUIDs
// ===========================================================================

inline std::array<uint8_t, 20> Sha1(const std::string &data) {
  uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
  std::string msg = data;
  const uint64_t bit_length = static_cast<uint64_t>(data.size()) * 8u;
  msg.push_back(static_cast<char>(0x80));
  while (msg.size() % 64u != 56u) {
    msg.push_back('\0');
  }
  for (int i = 7; i >= 0; --i) {
    msg.push_back(static_cast<char>((bit_length >> (8 * i)) & 0xFFu));
  }
  const auto rotl = [](uint32_t x, int n) { return (x << n) | (x >> (32 - n)); };
  for (std::size_t chunk = 0u; chunk < msg.size(); chunk += 64u) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<uint32_t>(static_cast<uint8_t>(msg[chunk + 4 * i])) << 24) |
             (static_cast<uint32_t>(static_cast<uint8_t>(msg[chunk + 4 * i + 1])) << 16) |
             (static_cast<uint32_t>(static_cast<uint8_t>(msg[chunk + 4 * i + 2])) << 8) |
             static_cast<uint32_t>(static_cast<uint8_t>(msg[chunk + 4 * i + 3]));
    }
    for (int i = 16; i < 80; ++i) {
      w[i] = rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      uint32_t f, k;
      if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999u; }
      else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1u; }
      else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCu; }
      else { f = b ^ c ^ d; k = 0xCA62C1D6u; }
      const uint32_t t = rotl(a, 5) + f + e + k + w[i];
      e = d; d = c; c = rotl(b, 30); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }
  std::array<uint8_t, 20> out{};
  for (int i = 0; i < 5; ++i) {
    out[4 * i] = static_cast<uint8_t>(h[i] >> 24);
    out[4 * i + 1] = static_cast<uint8_t>(h[i] >> 16);
    out[4 * i + 2] = static_cast<uint8_t>(h[i] >> 8);
    out[4 * i + 3] = static_cast<uint8_t>(h[i]);
  }
  return out;
}

/// RFC 4122 name-based UUID, version 5 (SHA-1), of `name` in `name_space`.
inline std::array<uint8_t, 16> Uuid5(const std::array<uint8_t, 16> &name_space, const std::string &name) {
  std::string data(name_space.begin(), name_space.end());
  data += name;
  const auto digest = Sha1(data);
  std::array<uint8_t, 16> u{};
  for (int i = 0; i < 16; ++i) {
    u[i] = digest[i];
  }
  u[6] = static_cast<uint8_t>((u[6] & 0x0Fu) | 0x50u);
  u[8] = static_cast<uint8_t>((u[8] & 0x3Fu) | 0x80u);
  return u;
}

// ===========================================================================
// Minimal JSON reader
// ===========================================================================

/// A parsed JSON value (objects keep their keys in order).
struct JsonValue {
  enum class Type { Null, Bool, Number, String, Array, Object };
  Type type = Type::Null;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<JsonValue> array;
  std::vector<std::pair<std::string, JsonValue>> object;

  const JsonValue *Find(const std::string &key) const {
    for (const auto &kv : object) {
      if (kv.first == key) {
        return &kv.second;
      }
    }
    return nullptr;
  }

  const JsonValue &At(const std::string &key) const {
    const JsonValue *v = Find(key);
    if (v == nullptr) {
      throw std::runtime_error("missing key '" + key + "'");
    }
    return *v;
  }

  double AsNumber() const {
    if (type != Type::Number) {
      throw std::runtime_error("expected a number");
    }
    return number;
  }

  const std::string &AsString() const {
    if (type != Type::String) {
      throw std::runtime_error("expected a string");
    }
    return string;
  }
};

/// Parses RFC 8259 JSON. Throws std::runtime_error on malformed input.
class JsonReader {
public:
  static JsonValue Parse(const std::string &text) {
    JsonReader r(text);
    JsonValue v = r.Value(0);
    r.Space();
    if (r._i != r._s.size()) {
      r.Fail("trailing characters");
    }
    return v;
  }

private:
  explicit JsonReader(const std::string &s) : _s(s) {}

  [[noreturn]] void Fail(const std::string &what) const {
    throw std::runtime_error("JSON: " + what + " at offset " + std::to_string(_i));
  }

  void Space() {
    while (_i < _s.size() && (_s[_i] == ' ' || _s[_i] == '\t' || _s[_i] == '\n' || _s[_i] == '\r')) {
      ++_i;
    }
  }

  bool Consume(const char *word) {
    const std::string w(word);
    if (_s.compare(_i, w.size(), w) == 0) {
      _i += w.size();
      return true;
    }
    return false;
  }

  JsonValue Value(int depth) {
    if (depth > 64) {
      Fail("nesting too deep");
    }
    Space();
    if (_i >= _s.size()) {
      Fail("unexpected end");
    }
    JsonValue v;
    const char c = _s[_i];
    if (c == '{') {
      v.type = JsonValue::Type::Object;
      ++_i;
      Space();
      if (_i < _s.size() && _s[_i] == '}') { ++_i; return v; }
      while (true) {
        Space();
        if (_i >= _s.size() || _s[_i] != '"') Fail("expected a key");
        std::string key = String();
        Space();
        if (_i >= _s.size() || _s[_i] != ':') Fail("expected ':'");
        ++_i;
        v.object.emplace_back(std::move(key), Value(depth + 1));
        Space();
        if (_i < _s.size() && _s[_i] == ',') { ++_i; continue; }
        if (_i < _s.size() && _s[_i] == '}') { ++_i; return v; }
        Fail("expected ',' or '}'");
      }
    }
    if (c == '[') {
      v.type = JsonValue::Type::Array;
      ++_i;
      Space();
      if (_i < _s.size() && _s[_i] == ']') { ++_i; return v; }
      while (true) {
        v.array.push_back(Value(depth + 1));
        Space();
        if (_i < _s.size() && _s[_i] == ',') { ++_i; continue; }
        if (_i < _s.size() && _s[_i] == ']') { ++_i; return v; }
        Fail("expected ',' or ']'");
      }
    }
    if (c == '"') {
      v.type = JsonValue::Type::String;
      v.string = String();
      return v;
    }
    if (Consume("true")) { v.type = JsonValue::Type::Bool; v.boolean = true; return v; }
    if (Consume("false")) { v.type = JsonValue::Type::Bool; v.boolean = false; return v; }
    if (Consume("null")) { return v; }
    if (c == '-' || (c >= '0' && c <= '9')) {
      const char *begin = _s.c_str() + _i;
      char *end = nullptr;
      v.type = JsonValue::Type::Number;
      v.number = std::strtod(begin, &end);
      if (end == begin) Fail("bad number");
      _i += static_cast<std::size_t>(end - begin);
      return v;
    }
    Fail("unexpected character");
  }

  std::string String() {
    ++_i;  // opening quote
    std::string out;
    while (_i < _s.size()) {
      const char c = _s[_i++];
      if (c == '"') {
        return out;
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (_i >= _s.size()) break;
      const char e = _s[_i++];
      switch (e) {
        case '"': out.push_back('"'); break;
        case '\\': out.push_back('\\'); break;
        case '/': out.push_back('/'); break;
        case 'b': out.push_back('\b'); break;
        case 'f': out.push_back('\f'); break;
        case 'n': out.push_back('\n'); break;
        case 'r': out.push_back('\r'); break;
        case 't': out.push_back('\t'); break;
        case 'u': {
          if (_i + 4u > _s.size()) Fail("bad \\u escape");
          const unsigned long cp = std::strtoul(_s.substr(_i, 4u).c_str(), nullptr, 16);
          _i += 4u;
          // Keys and values of the model files are ASCII; encode BMP code points as UTF-8.
          if (cp < 0x80u) {
            out.push_back(static_cast<char>(cp));
          } else if (cp < 0x800u) {
            out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
            out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
          } else {
            out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
            out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
          }
          break;
        }
        default: Fail("bad escape");
      }
    }
    Fail("unterminated string");
  }

  const std::string &_s;
  std::size_t _i = 0u;
};

} // namespace autoware_objects
} // namespace ros2
} // namespace carla
