// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_MOV_CONTROL__LEG_IK_HPP_
#define LSRC_MOV_CONTROL__LEG_IK_HPP_

#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "lsrc_mov_control/robot_config.hpp"

namespace lsrc_mov_control
{

// Inverse kinematics of one robot. This is the only code a new robot has to write.
//
// `ros2 run lsrc_mov_control create_robot_package` generates a package with a class that derives from
// LegIK and an empty solve(); fill in the maths there. The kinematic translator loads the class with
// pluginlib (parameter `ik_plugin`), so the framework itself is never edited.
class LegIK
{
public:
  virtual ~LegIK() = default;

  // Called once, before the first solve(). Declare and read your own parameters here (link lengths,
  // offsets...) with node.declare_parameter(...). They go in the same YAML file as the rest.
  virtual void initialize(rclcpp::Node & node, const RobotConfig & robot)
  {
    (void)node;
    (void)robot;
  }

  // Joint angles (rad) that place the foot of `leg` at (x, y, z).
  //   x, y, z: foot target in millimetres, relative to the leg origin (leg.origin_mm), with the axes of the
  //            body frame: x forward, y left, z up.
  //   joints:  output, already sized to leg.joints.size(); fill it in the same order as leg.joints, using the
  //            same angle convention as the URDF (what the controller receives).
  // Return false if the point cannot be reached. The kinematic translator clamps the result to the joint
  // limits of the URDF, so you do not need to clamp here.
  virtual bool solve(
    const LegConfig & leg, double x, double y, double z, std::vector<double> & joints) = 0;
};

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__LEG_IK_HPP_
