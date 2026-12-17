// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_MOV_CONTROL__GAIT_TUNER_HPP_
#define LSRC_MOV_CONTROL__GAIT_TUNER_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "lsrc_interfaces/msg/step.hpp"
#include "lsrc_interfaces/srv/get_step.hpp"
#include "lsrc_mov_control/gait.hpp"
#include "lsrc_mov_control/robot_config.hpp"

namespace lsrc_mov_control
{

/*
  GaitTuner: replaces the foot trajectory generator while the gait of a real robot is being tuned (based on the
  cpg_params_tester of the COCO quadruped).
  - Reads the same robot YAML as the FTG, so it starts from the current gait.
  - Walks the movement asked on `gait_tuner/command` (std_msgs/String: forward, backward, spin_left... or standby)
    for as long as the command keeps arriving (command_timeout_s; then standby). No speed scaling: the gait runs
    exactly as tuned (factor 1).
  - The gait parameters (`movement.<name>.*`) are ROS parameters that can be changed while it walks: every step is
    built with the values of that moment (`ros2 param set`, or the GUI of lsrc_gait_tuner_gui).
  - `gait_tuner/save` (std_srvs/Trigger) writes the parameters of every enabled movement to `output_file` (a
    parameters file that can be loaded after the robot YAML) and returns that YAML in the message.
  - Serves `ftg/get_step` to the kinematic translator, like the FTG. Do not run both at the same time.
*/
class GaitTuner : public rclcpp::Node
{
public:
  explicit GaitTuner(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Step = lsrc_interfaces::msg::Step;
  using StepPoint = lsrc_interfaces::msg::StepPoint;
  using GetStep = lsrc_interfaces::srv::GetStep;
  using Trigger = std_srvs::srv::Trigger;

  rcl_interfaces::msg::SetParametersResult on_set_parameters(const std::vector<rclcpp::Parameter> & params);
  void on_command(const std_msgs::msg::String::ConstSharedPtr msg);
  void provide_step(const std::shared_ptr<GetStep::Request> req, std::shared_ptr<GetStep::Response> res);
  void save(const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> res);
  void publish_state();

  void transition_step(Step & step, const std::vector<double> & target, double duration_s) const;
  void gait_step(const Cpg & cpg, Step & step);
  std::string to_yaml() const;
  static void set_time(StepPoint & point, double t_s);

  RobotConfig robot_;
  std::vector<double> phases_;
  std::vector<double> standby_;                 // Default standby of the robot (n_legs * 3).
  std::map<MovementId, MovementParams> movements_;
  std::map<std::string, MovementId> ids_;      // Movement names the tuner can walk (no diagonals).

  std::mutex mtx_;
  MovementId commanded_{MovementId::STANDBY};
  MovementId active_{MovementId::STANDBY};
  rclcpp::Time last_command_time_;
  double phase_{0.0};
  std::vector<double> last_positions_;          // Feet at the end of the last step sent.
  size_t steps_walked_{0};

  // Parameters
  size_t step_resolution_{10};
  double standby_step_s_{0.5};
  double transition_step_s_{0.4};
  double command_timeout_s_{1.0};
  double max_frequency_hz_{2.0};
  double max_offset_mm_{60.0};
  std::string output_file_;
  std::string output_header_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr movement_enabled_pub_;
  rclcpp::Service<GetStep>::SharedPtr get_step_srv_;
  rclcpp::Service<Trigger>::SharedPtr save_srv_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace lsrc_mov_control

#endif  // LSRC_MOV_CONTROL__GAIT_TUNER_HPP_
