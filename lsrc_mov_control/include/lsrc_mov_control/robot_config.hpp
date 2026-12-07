// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_MOV_CONTROL__ROBOT_CONFIG_HPP_
#define LSRC_MOV_CONTROL__ROBOT_CONFIG_HPP_

#include <array>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace lsrc_mov_control
{

// One leg, as declared in the robot parameters (`legs` and `leg.<name>.*`).
struct LegConfig
{
  std::string name;
  size_t index{0};                    // Position of the leg in `legs` (and in every StepPoint).
  std::vector<std::string> joints;    // Joints of the leg, from hip to foot. Any number (DoF).
  std::array<double, 3> origin_mm{};  // Leg origin in the body frame (x forward, y left, z up).
  std::array<double, 3> standby_mm{}; // Foot position at rest, relative to the leg origin.
  bool is_left{true};                 // origin_mm y >= 0.
};

struct RobotConfig
{
  std::string configuration;          // biped | quadruped | hexapod | custom
  std::vector<LegConfig> legs;

  size_t n_legs() const {return legs.size();}
  std::vector<std::string> all_joints() const;
};

// Declares and reads `robot_configuration`, `legs` and `leg.<name>.{joints, origin_mm, standby_mm}`.
// Throws std::runtime_error with a readable message if the configuration is not valid.
RobotConfig load_robot_config(rclcpp::Node & node);

// Default CPG phase offsets (rad) for each configuration, in the order of `legs`.
// biped: alternate legs. quadruped (LF, RF, LB, RB): trot. hexapod (LF, RF, LM, RM, LB, RB): tripod.
std::vector<double> default_phases(const std::string & configuration, size_t n_legs);

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__ROBOT_CONFIG_HPP_
