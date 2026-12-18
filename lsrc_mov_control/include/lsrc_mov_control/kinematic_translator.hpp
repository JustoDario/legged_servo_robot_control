// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_MOV_CONTROL__KINEMATIC_TRANSLATOR_HPP_
#define LSRC_MOV_CONTROL__KINEMATIC_TRANSLATOR_HPP_

#include <array>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "lsrc_interfaces/srv/get_step.hpp"
#include "lsrc_mov_control/leg_ik.hpp"
#include "lsrc_mov_control/robot_config.hpp"

namespace lsrc_mov_control
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandleFJT = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
using JointTrajectory = trajectory_msgs::msg::JointTrajectory;

/*
  KinematicTranslator (KT)
  - While movement is enabled, asks the FTG for the next step (`get_step`).
  - Converts every foot position to joint angles with the robot's IK plugin (`ik_plugin`).
  - Clamps the angles to the joint limits of the URDF and sends the trajectory to the
    JointTrajectoryController. The next step is requested when the controller finishes.
  - Never asks a joint to move faster than joint_velocity_scale x its URDF velocity limit: if a step is too fast,
    its points are spread out in time (the step is slowed down, the path is the same).
*/
class KinematicTranslator : public rclcpp::Node
{
public:
  explicit KinematicTranslator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Limits
  {
    double min{-std::numeric_limits<double>::infinity()};
    double max{std::numeric_limits<double>::infinity()};
    double velocity{0.0};   // rad/s from the URDF; 0 = unknown.
  };

  void on_robot_description(const std_msgs::msg::String::ConstSharedPtr msg);
  void on_movement_enabled(const std_msgs::msg::Bool::ConstSharedPtr msg);
  void request_next_step();
  // `seq` is the step_seq_ of the request that started the step: answers of older steps are ignored.
  void on_step_received(rclcpp::Client<lsrc_interfaces::srv::GetStep>::SharedFuture future, uint64_t seq);
  void on_goal_response(const GoalHandleFJT::SharedPtr & goal, uint64_t seq);
  void on_action_result(const GoalHandleFJT::WrappedResult & result, uint64_t seq);
  void watchdog_callback();
  // Stops the step being executed where the robot is now (movement disabled in the middle of a step).
  void abort_step();
  double limit_joint_velocity(JointTrajectory & trajectory, std::string & slowest_joint) const;
  bool solve_leg(
    const LegConfig & leg, const std::array<double, 3> & foot, const lsrc_interfaces::msg::Step & step,
    std::vector<double> & joints);

  RobotConfig robot_;
  std::vector<std::string> joint_names_;
  std::vector<Limits> limits_;
  bool limits_from_urdf_{false};

  pluginlib::ClassLoader<LegIK> ik_loader_;
  std::shared_ptr<LegIK> ik_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr movement_enabled_sub_;
  rclcpp::Client<lsrc_interfaces::srv::GetStep>::SharedPtr get_step_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // Parameters
  bool apply_body_rpy_{true};
  std::array<double, 3> rpy_limits_{0.5, 0.5, 0.5};
  std::string get_step_service_;
  double joint_velocity_scale_{0.9};

  // State
  bool movement_enabled_{false};
  bool finished_step_{true};
  // Increased on every step request. When the watchdog gives up on a step, the old step's late answers (the
  // service response, or the ABORTED result when the new goal preempts it) must not start a second chain of steps.
  uint64_t step_seq_{0};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  // Watchdog: independent of sim time.
  rclcpp::Time last_request_time_;
  double current_duration_s_{1.5};

  // State reached after the last successful step (sent back with the next request) and the state the
  // current step will reach. Pending becomes current only when the controller reports success.
  std::vector<float> current_feet_, pending_feet_;
  std::array<double, 3> current_rpy_{}, pending_rpy_{};
  double current_height_{0.0}, pending_height_{0.0};
  bool current_valid_{false}, pending_valid_{false};
  std::vector<double> last_joints_;   // Last point sent to the controller (start of the next step).

  // Step being executed, to stop it in the middle (abort_step): its trajectory as sent, the feet of each point,
  // where it started and when, and the controller goal.
  JointTrajectory sent_trajectory_;
  std::vector<std::vector<float>> sent_feet_;
  std::vector<double> sent_start_joints_;
  std::vector<float> sent_start_feet_;
  rclcpp::Time sent_time_;
  uint64_t sent_seq_{0};
  GoalHandleFJT::SharedPtr goal_handle_;
  uint64_t aborted_seq_{0};
};

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__KINEMATIC_TRANSLATOR_HPP_
