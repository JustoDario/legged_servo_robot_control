// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_MOV_CONTROL__FOOT_TRAJECTORY_GENERATOR_HPP_
#define LSRC_MOV_CONTROL__FOOT_TRAJECTORY_GENERATOR_HPP_

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "lsrc_interfaces/action/execute_emote.hpp"
#include "lsrc_interfaces/msg/height.hpp"
#include "lsrc_interfaces/msg/orientation.hpp"
#include "lsrc_interfaces/msg/step.hpp"
#include "lsrc_interfaces/srv/get_step.hpp"
#include "lsrc_mov_control/gait.hpp"
#include "lsrc_mov_control/robot_config.hpp"

namespace lsrc_mov_control
{

using Twist = geometry_msgs::msg::Twist;
using Step = lsrc_interfaces::msg::Step;
using StepPoint = lsrc_interfaces::msg::StepPoint;
using GetStep = lsrc_interfaces::srv::GetStep;
using Height = lsrc_interfaces::msg::Height;
using Orientation = lsrc_interfaces::msg::Orientation;
using EmoteAction = lsrc_interfaces::action::ExecuteEmote;
using GoalHandleEmote = rclcpp_action::ServerGoalHandle<EmoteAction>;

/*
  FootTrajectoryGenerator (FTG)
  - Maps cmd_vel to a movement (forward, spin...) and its gait parameters.
  - Generates steps (foot positions in mm) with a CPG and keeps them in a FIFO.
  - Speed: the size of cmd_vel scales the gait frequency (`speed.*`), within safe limits and with a ramp.
  - Gives the next step to whoever calls `get_step` (the kinematic translator).
  - Plays emotes (foot trajectories loaded from the robot's emotes file) through an action.
*/
class FootTrajectoryGenerator : public rclcpp::Node
{
public:
  explicit FootTrajectoryGenerator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void initialize_parameters();
  void load_emotes(const std::string & path);

  // Steps
  void generate_step(Cpg & cpg, Step & step);
  void generate_standby_step(Step & step);
  void generate_transition_step(Step & step, const std::vector<double> & target);
  void refill_buffer();
  void transition_to_standby();
  void set_time(StepPoint & point, double t_s);
  std::vector<double> standby_positions() const;

  // Movement mapping
  MovementId classify(const Twist & twist) const;
  const MovementParams * params_for(MovementId id) const;
  void build_cpg(MovementId id, double vx, double vy);
  double target_speed_factor(MovementId id, const Twist & twist) const;
  double step_frequency(const Cpg & cpg, double factor) const;

  // FIFO
  void push_step(const Step & step);
  bool pop_step(Step & step);
  void clear_buffer();

  // ROS callbacks
  void twist_callback(const Twist::ConstSharedPtr msg);
  void height_callback(const Height::ConstSharedPtr msg);
  void orientation_callback(const Orientation::ConstSharedPtr msg);
  void watchdog_callback();
  void provide_step(
    const std::shared_ptr<GetStep::Request> req, std::shared_ptr<GetStep::Response> res);
  void shutdown_movement(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void movement_enabled_switch(bool enabled);

  rclcpp_action::GoalResponse handle_emote_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const EmoteAction::Goal> goal);
  rclcpp_action::CancelResponse handle_emote_cancel(const std::shared_ptr<GoalHandleEmote> goal);
  void handle_emote_accepted(const std::shared_ptr<GoalHandleEmote> goal);
  bool next_emote_step(Step & step);
  void finish_emote(bool success, const std::string & message);
  void hold_after_cancel();

  // Robot
  RobotConfig robot_;
  std::vector<double> phases_;
  std::map<MovementId, MovementParams> movements_;

  // State
  std::mutex mtx_;
  MovementId movement_{MovementId::STANDBY};
  MovementId cpg_id_{MovementId::STANDBY};   // Movement of cpg_ (kept while in standby).
  Cpg cpg_;
  double global_phase_{0.0};
  double generation_phase_{0.0};
  bool movement_enabled_{false};
  bool first_twist_received_{false};
  double curvature_{0.0};   // wz / vx of the current arc (1/m).
  rclcpp::Time last_twist_time_;
  std::vector<double> current_positions_;
  double height_offset_mm_{0.0};
  std::array<double, 3> rpy_{0.0, 0.0, 0.0};

  std::vector<Step> fifo_;
  std::vector<double> fifo_factor_;   // Speed factor each step of the FIFO was generated with.
  size_t head_{0}, tail_{0}, size_{0};

  // Speed (frequency factor): `target` from cmd_vel, `generation` of the last generated step, `executing` of the
  // step being executed. The factor moves towards the target by at most speed_ramp_per_s_ per second of gait.
  double speed_target_{1.0};
  double speed_generation_{1.0};
  double speed_executing_{1.0};

  // Emotes
  std::map<std::string, Step> emotes_;
  std::shared_ptr<GoalHandleEmote> active_emote_;
  std::string emote_name_;
  bool emote_continuous_{false};
  bool emote_stop_requested_{false};
  size_t emote_index_{0};   // 0 = not sent yet, 1 = sent (holding if continuous).
  // After a cancelled emote the robot holds where it stopped and current_positions_ is unknown: the next GetStep
  // request (current_leg_positions, from the KT) sets it and the queued steps are generated again from there.
  bool resync_pending_{false};

  // Parameters
  double twist_timeout_s_{0.4};
  size_t max_fifo_{8};
  size_t step_resolution_{10};
  double lin_tol_{0.05};
  double ang_tol_{0.1};
  double default_height_mm_{0.0};
  double standby_step_s_{0.5};
  double transition_step_s_{0.25};
  double hold_step_s_{0.2};
  double max_curvature_{5.0};
  bool speed_enabled_{true};
  double speed_ref_linear_{0.5};
  double speed_ref_angular_{1.0};
  double speed_min_factor_{0.5};
  double speed_max_factor_{2.0};
  double speed_start_factor_{0.5};
  double speed_ramp_per_s_{0.5};
  double speed_max_frequency_hz_{2.0};

  // ROS objects
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Subscription<Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<Height>::SharedPtr height_sub_;
  rclcpp::Subscription<Orientation>::SharedPtr orientation_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr movement_enabled_pub_;
  rclcpp::Service<GetStep>::SharedPtr get_step_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_srv_;
  rclcpp_action::Server<EmoteAction>::SharedPtr emote_server_;
};

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__FOOT_TRAJECTORY_GENERATOR_HPP_
