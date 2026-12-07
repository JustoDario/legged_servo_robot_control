// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#include "lsrc_mov_control/robot_config.hpp"

#include <cmath>
#include <set>
#include <stdexcept>

namespace lsrc_mov_control
{

std::vector<std::string> RobotConfig::all_joints() const
{
  std::vector<std::string> out;
  for (const auto & leg : legs) {
    out.insert(out.end(), leg.joints.begin(), leg.joints.end());
  }
  return out;
}

static std::array<double, 3> read_xyz(rclcpp::Node & node, const std::string & name)
{
  const auto v = node.declare_parameter<std::vector<double>>(name, std::vector<double>{});
  if (v.size() != 3) {
    throw std::runtime_error("Parameter '" + name + "' must be a list of 3 numbers [x, y, z] (mm)");
  }
  return {v[0], v[1], v[2]};
}

RobotConfig load_robot_config(rclcpp::Node & node)
{
  RobotConfig cfg;
  cfg.configuration = node.declare_parameter<std::string>("robot_configuration", "custom");
  const auto names = node.declare_parameter<std::vector<std::string>>("legs", std::vector<std::string>{});
  if (names.empty()) {
    throw std::runtime_error("Parameter 'legs' is empty: list the leg names, e.g. [left, right]");
  }

  const std::size_t expected =
    cfg.configuration == "biped" ? 2 : cfg.configuration == "quadruped" ? 4 :
    cfg.configuration == "hexapod" ? 6 : 0;
  if (cfg.configuration != "custom" && expected == 0) {
    throw std::runtime_error(
      "robot_configuration '" + cfg.configuration + "' is not valid (biped, quadruped, hexapod, custom)");
  }
  if (expected != 0 && names.size() != expected) {
    throw std::runtime_error(
      "robot_configuration '" + cfg.configuration + "' needs " + std::to_string(expected) +
      " legs, but 'legs' has " + std::to_string(names.size()));
  }

  std::set<std::string> seen;
  for (size_t i = 0; i < names.size(); ++i) {
    LegConfig leg;
    leg.name = names[i];
    leg.index = i;
    const std::string p = "leg." + leg.name + ".";
    leg.joints = node.declare_parameter<std::vector<std::string>>(p + "joints", std::vector<std::string>{});
    if (leg.joints.empty()) {
      throw std::runtime_error("Parameter '" + p + "joints' is empty: list the joints of leg '" + leg.name + "'");
    }
    for (const auto & j : leg.joints) {
      if (!seen.insert(j).second) {
        throw std::runtime_error("Joint '" + j + "' appears in more than one leg");
      }
    }
    leg.origin_mm = read_xyz(node, p + "origin_mm");
    leg.standby_mm = read_xyz(node, p + "standby_mm");
    leg.is_left = leg.origin_mm[1] >= 0.0;
    cfg.legs.push_back(leg);
  }
  return cfg;
}

std::vector<double> default_phases(const std::string & configuration, size_t n_legs)
{
  if (configuration == "biped" && n_legs == 2) {
    return {0.0, M_PI};
  }
  if (configuration == "quadruped" && n_legs == 4) {
    return {0.0, M_PI, M_PI, 0.0};
  }
  if (configuration == "hexapod" && n_legs == 6) {
    return {0.0, M_PI, M_PI, 0.0, 0.0, M_PI};
  }
  // custom: legs alternate.
  std::vector<double> out(n_legs);
  for (size_t i = 0; i < n_legs; ++i) {
    out[i] = (i % 2 == 0) ? 0.0 : M_PI;
  }
  return out;
}

}  // namespace lsrc_mov_control
