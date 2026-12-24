// Helpers for reading <param> values from the URDF <ros2_control> block.
#pragma once

#include <stdexcept>
#include <string>
#include <unordered_map>

namespace rasptank_hardware
{

using ParamMap = std::unordered_map<std::string, std::string>;

inline const std::string * find_param(const ParamMap & params, const std::string & key)
{
  const auto it = params.find(key);
  return it == params.end() ? nullptr : &it->second;
}

inline std::string param_str(
  const ParamMap & params, const std::string & key, const std::string & fallback)
{
  const auto * v = find_param(params, key);
  return v ? *v : fallback;
}

inline double param_double(const ParamMap & params, const std::string & key, double fallback)
{
  const auto * v = find_param(params, key);
  try {
    return v ? std::stod(*v) : fallback;
  } catch (const std::exception &) {
    throw std::invalid_argument("parameter '" + key + "' is not a number: " + *v);
  }
}

// Accepts decimal or 0x-prefixed hex.
inline int param_int(const ParamMap & params, const std::string & key)
{
  const auto * v = find_param(params, key);
  if (!v) {
    throw std::invalid_argument("missing required parameter '" + key + "'");
  }
  try {
    return std::stoi(*v, nullptr, 0);
  } catch (const std::exception &) {
    throw std::invalid_argument("parameter '" + key + "' is not an integer: " + *v);
  }
}

inline int param_int(const ParamMap & params, const std::string & key, int fallback)
{
  return find_param(params, key) ? param_int(params, key) : fallback;
}

inline bool param_bool(const ParamMap & params, const std::string & key, bool fallback)
{
  const auto * v = find_param(params, key);
  if (!v) {
    return fallback;
  }
  if (*v == "true" || *v == "True" || *v == "1") {
    return true;
  }
  if (*v == "false" || *v == "False" || *v == "0") {
    return false;
  }
  throw std::invalid_argument("parameter '" + key + "' is not a boolean: " + *v);
}

}  // namespace rasptank_hardware
