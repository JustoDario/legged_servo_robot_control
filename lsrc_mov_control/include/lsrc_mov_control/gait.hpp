// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Gait (CPG) shared by the foot trajectory generator and the gait tuner, so both make exactly the same steps.

#ifndef LSRC_MOV_CONTROL__GAIT_HPP_
#define LSRC_MOV_CONTROL__GAIT_HPP_

#include <array>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "lsrc_mov_control/robot_config.hpp"

namespace lsrc_mov_control
{

enum class MovementId : uint8_t
{
  STANDBY = 0, FORWARD = 1, BACKWARD = 2, SIDE_LEFT = 3, SIDE_RIGHT = 4, SPIN_RIGHT = 5, SPIN_LEFT = 6,
  D_FRONT_LEFT = 7, D_FRONT_RIGHT = 8, D_BACK_LEFT = 9, D_BACK_RIGHT = 10, EMOTE = 11
};

// Gait parameters of one movement (`movement.<name>.*`).
struct MovementParams
{
  bool enabled{false};
  double duty_factor{0.75};      // Fraction of the cycle each foot is on the ground.
  double frequency_hz{1.0};      // Gait cycles per second (one cycle = two steps).
  double step_length_mm{60.0};
  double step_height_mm{20.0};
  std::vector<double> standby_mm;  // Optional standby for this movement (n_legs * 3); empty = default.
  std::vector<double> leg_step_scale;  // Optional step length factor per leg (trim); empty = all 1.
  double step_out_mm{0.0};  // Outward foot offset at touchdown (opens during the swing, closes in stance).
};

// Central pattern generator state used to build the steps of the current movement.
struct Cpg
{
  MovementParams params;
  std::vector<std::array<double, 2>> directions;  // Body direction (x, y) of each leg.
  std::vector<double> scale;                        // Step length factor of each leg.
  std::vector<double> phases;                       // Phase offset of each leg (rad).
  std::vector<double> standby;                      // n_legs * 3.
  std::vector<double> out_sign;                     // Outward y direction of each leg (+1 left, -1 right).
};

// Movement names used in the parameters and the ids each one covers ("diagonal" covers the four diagonals).
const std::vector<std::pair<std::string, std::vector<MovementId>>> & movement_names();

// Name of the movement of `id` ("forward", "spin_left"...), "standby" or "emote".
std::string movement_name(MovementId id);

// Throws std::runtime_error with a readable message if `m` is not valid for a robot with `n_legs` legs.
void validate_movement(const MovementParams & m, size_t n_legs, const std::string & prefix);

// Declares and reads `movements_enabled` and `movement.<name>.*` (all movements, enabled or not).
std::map<MovementId, MovementParams> declare_movement_params(rclcpp::Node & node, size_t n_legs);

// CPG of movement `id`. `standby` is the default standby of the robot (n_legs * 3, height offset applied);
// `height_offset_mm` is added to the movement's own standby_mm. (vx, vy) sets the direction of the side and
// diagonal movements; `curvature` (wz / vx, 1/m) bends forward and backward into an arc.
Cpg make_cpg(
  const RobotConfig & robot, const MovementParams & params, const std::vector<double> & phases, MovementId id,
  double vx, double vy, double curvature, const std::vector<double> & standby, double height_offset_mm);

// Foot positions of every leg (n_legs * 3, mm) at the global gait phase `phase` (rad).
// Stance (foot on the ground, moving backwards) while the leg phase is below the duty factor, then swing.
std::vector<double> gait_positions(const Cpg & cpg, double phase);

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__GAIT_HPP_
