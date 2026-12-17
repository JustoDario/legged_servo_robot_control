// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#include "lsrc_mov_control/gait.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lsrc_mov_control
{

namespace
{
constexpr double kEps = 1e-3;
}  // namespace

const std::vector<std::pair<std::string, std::vector<MovementId>>> & movement_names()
{
  static const std::vector<std::pair<std::string, std::vector<MovementId>>> names = {
    {"forward", {MovementId::FORWARD}},
    {"backward", {MovementId::BACKWARD}},
    {"side_left", {MovementId::SIDE_LEFT}},
    {"side_right", {MovementId::SIDE_RIGHT}},
    {"spin_left", {MovementId::SPIN_LEFT}},
    {"spin_right", {MovementId::SPIN_RIGHT}},
    {"diagonal", {MovementId::D_FRONT_LEFT, MovementId::D_FRONT_RIGHT, MovementId::D_BACK_LEFT,
        MovementId::D_BACK_RIGHT}},
  };
  return names;
}

std::string movement_name(MovementId id)
{
  if (id == MovementId::STANDBY) {return "standby";}
  if (id == MovementId::EMOTE) {return "emote";}
  for (const auto & [name, ids] : movement_names()) {
    if (std::find(ids.begin(), ids.end(), id) != ids.end()) {return name;}
  }
  return "unknown";
}

void validate_movement(const MovementParams & m, size_t n, const std::string & p)
{
  if (!m.leg_step_scale.empty() && m.leg_step_scale.size() != n) {
    throw std::runtime_error(p + "leg_step_scale must be empty or have one value per leg");
  }
  if (m.duty_factor <= 0.0 || m.duty_factor >= 1.0 || m.frequency_hz <= 0.0) {
    throw std::runtime_error(p + "duty_factor must be in (0, 1) and frequency_hz > 0");
  }
  if (!m.standby_mm.empty() && m.standby_mm.size() != n * 3) {
    throw std::runtime_error(p + "standby_mm must be empty or have n_legs * 3 values");
  }
}

std::map<MovementId, MovementParams> declare_movement_params(rclcpp::Node & node, size_t n)
{
  std::vector<std::string> all_names;
  for (const auto & m : movement_names()) {all_names.push_back(m.first);}
  const auto enabled = node.declare_parameter<std::vector<std::string>>("movements_enabled", all_names);
  for (const auto & name : enabled) {
    if (std::find(all_names.begin(), all_names.end(), name) == all_names.end()) {
      throw std::runtime_error("movements_enabled: unknown movement '" + name + "'");
    }
  }

  std::map<MovementId, MovementParams> out;
  for (const auto & [name, ids] : movement_names()) {
    const std::string p = "movement." + name + ".";
    MovementParams m;
    m.enabled = std::find(enabled.begin(), enabled.end(), name) != enabled.end();
    m.duty_factor = node.declare_parameter(p + "duty_factor", m.duty_factor);
    m.frequency_hz = node.declare_parameter(p + "frequency_hz", m.frequency_hz);
    m.step_length_mm = node.declare_parameter(p + "step_length_mm", m.step_length_mm);
    m.step_height_mm = node.declare_parameter(p + "step_height_mm", m.step_height_mm);
    m.standby_mm = node.declare_parameter<std::vector<double>>(p + "standby_mm", std::vector<double>{});
    m.leg_step_scale = node.declare_parameter<std::vector<double>>(p + "leg_step_scale", std::vector<double>{});
    m.step_out_mm = node.declare_parameter(p + "step_out_mm", m.step_out_mm);
    validate_movement(m, n, p);
    for (auto id : ids) {out[id] = m;}
  }
  return out;
}

Cpg make_cpg(
  const RobotConfig & robot, const MovementParams & params, const std::vector<double> & phases, MovementId id,
  double vx, double vy, double curvature, const std::vector<double> & standby, double height_offset_mm)
{
  const size_t n = robot.n_legs();
  Cpg cpg;
  cpg.params = params;
  cpg.scale = params.leg_step_scale.empty() ? std::vector<double>(n, 1.0) : params.leg_step_scale;
  cpg.phases = phases;
  cpg.standby = standby;
  cpg.out_sign.assign(n, 0.0);
  for (size_t leg = 0; leg < n; ++leg) {
    const double y = robot.legs[leg].origin_mm[1];
    cpg.out_sign[leg] = y > 0.0 ? 1.0 : (y < 0.0 ? -1.0 : 0.0);
  }
  if (!params.standby_mm.empty()) {
    cpg.standby = params.standby_mm;
    for (size_t leg = 0; leg < n; ++leg) {cpg.standby[leg * 3 + 2] += height_offset_mm;}
  }

  cpg.directions.assign(n, {0.0, 0.0});
  std::array<double, 2> common{0.0, 0.0};
  switch (id) {
    case MovementId::FORWARD: common = {1.0, 0.0}; break;
    case MovementId::BACKWARD: common = {-1.0, 0.0}; break;
    case MovementId::SIDE_LEFT: common = {0.0, 1.0}; break;
    case MovementId::SIDE_RIGHT: common = {0.0, -1.0}; break;
    case MovementId::SPIN_LEFT:
    case MovementId::SPIN_RIGHT: {
        // Each leg moves along the tangent of the circle through its origin (body origin = centre).
        const double sign = id == MovementId::SPIN_LEFT ? 1.0 : -1.0;
        for (const auto & leg : robot.legs) {
          const double tx = -leg.origin_mm[1], ty = leg.origin_mm[0];
          const double norm = std::hypot(tx, ty);
          if (norm > kEps) {cpg.directions[leg.index] = {sign * tx / norm, sign * ty / norm};}
        }
        return cpg;
      }
    default: {
        const double norm = std::hypot(vx, vy);
        if (norm > kEps) {common = {vx / norm, vy / norm};}
      }
  }
  cpg.directions.assign(n, common);

  // Arc (forward/backward while turning): each leg follows the velocity of its origin, v + w x r, so the
  // outer legs make longer steps than the inner ones.
  if ((id == MovementId::FORWARD || id == MovementId::BACKWARD) && curvature != 0.0) {
    const double sign = id == MovementId::FORWARD ? 1.0 : -1.0;
    for (const auto & leg : robot.legs) {
      const double px = sign * (1.0 - curvature * leg.origin_mm[1] / 1000.0);
      const double py = sign * curvature * leg.origin_mm[0] / 1000.0;
      const double norm = std::hypot(px, py);
      if (norm > kEps) {
        cpg.directions[leg.index] = {px / norm, py / norm};
        cpg.scale[leg.index] *= norm;
      }
    }
  }
  return cpg;
}

std::vector<double> gait_positions(const Cpg & cpg, double global_phase)
{
  const size_t n = cpg.phases.size();
  const double duty = cpg.params.duty_factor;
  std::vector<double> out(n * 3);
  for (size_t leg = 0; leg < n; ++leg) {
    double phase = std::fmod(global_phase + cpg.phases[leg], 2.0 * M_PI);
    if (phase < 0.0) {phase += 2.0 * M_PI;}
    const double phi = phase / (2.0 * M_PI);
    const double len = cpg.params.step_length_mm * cpg.scale[leg];
    double advance, lift = 0.0, out_mm;
    if (phi < duty) {
      advance = len / 2.0 - len * (phi / duty);
      out_mm = 1.0 - phi / duty;                 // closes linearly while the foot pushes back
    } else {
      const double v = (phi - duty) / (1.0 - duty);
      advance = -len / 2.0 + len * v;
      lift = cpg.params.step_height_mm * std::sin(M_PI * v);
      out_mm = std::sin(M_PI_2 * v);             // opens early in the swing, fully open at touchdown
    }
    out_mm *= cpg.params.step_out_mm * cpg.out_sign[leg];
    const size_t idx = leg * 3;
    out[idx] = cpg.standby[idx] + advance * cpg.directions[leg][0];
    out[idx + 1] = cpg.standby[idx + 1] + advance * cpg.directions[leg][1] + out_mm;
    out[idx + 2] = cpg.standby[idx + 2] + lift;
  }
  return out;
}

}  // namespace lsrc_mov_control
