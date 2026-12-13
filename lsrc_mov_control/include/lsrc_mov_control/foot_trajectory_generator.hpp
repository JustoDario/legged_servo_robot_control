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

/*
  FootTrajectoryGenerator (FTG)
  - Maps cmd_vel to a movement (forward, spin...) and its gait parameters.
  - Generates steps (foot positions in mm) with a CPG and keeps them in a FIFO.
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
  void build_cpg(MovementId id, double vx, double vy, double wz);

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

  // Robot
  RobotConfig robot_;
  std::vector<double> phases_;
  std::map<MovementId, MovementParams> movements_;

  // State
  std::mutex mtx_;
  MovementId movement_{MovementId::STANDBY};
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
  size_t head_{0}, tail_{0}, size_{0};

  // Emotes
  std::map<std::string, Step> emotes_;
  std::shared_ptr<GoalHandleEmote> active_emote_;
  std::string emote_name_;
  bool emote_continuous_{false};
  bool emote_stop_requested_{false};
  size_t emote_index_{0};   // 0 = not sent yet, 1 = sent (holding if continuous).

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
