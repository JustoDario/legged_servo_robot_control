// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Based on the kinematic translator of the COCO quadruped. The robot-specific inverse kinematics is now a
// plugin (LegIK), and the number of legs and of joints per leg come from the parameters.

#include "lsrc_mov_control/kinematic_translator.hpp"

#include <Eigen/Dense>
#include <urdf/model.h>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace lsrc_mov_control
{

using namespace std::chrono_literals;
using std::placeholders::_1;

KinematicTranslator::KinematicTranslator(const rclcpp::NodeOptions & options)
: Node("kinematic_translator", options),
  ik_loader_("lsrc_mov_control", "lsrc_mov_control::LegIK")
{
  robot_ = load_robot_config(*this);
  joint_names_ = robot_.all_joints();
  limits_.assign(joint_names_.size(), Limits{});

  apply_body_rpy_ = declare_parameter("apply_body_rpy", true);
  const double deg = M_PI / 180.0;
  rpy_limits_ = {declare_parameter("roll_limit_deg", 30.0) * deg,
    declare_parameter("pitch_limit_deg", 30.0) * deg, declare_parameter("yaw_limit_deg", 30.0) * deg};
  get_step_service_ = declare_parameter<std::string>("get_step_service", "ftg/get_step");
  joint_velocity_scale_ = declare_parameter("joint_velocity_scale", joint_velocity_scale_);

  const auto plugin = declare_parameter<std::string>("ik_plugin", "");
  if (plugin.empty()) {
    throw std::runtime_error("Parameter 'ik_plugin' is empty: set it to your LegIK class, e.g. "
            "my_robot_locomotion/MyRobotLegIK");
  }
  ik_ = ik_loader_.createSharedInstance(plugin);
  ik_->initialize(*this, robot_);

  description_sub_ = create_subscription<std_msgs::msg::String>(
    declare_parameter<std::string>("robot_description_topic", "/robot_description"),
    rclcpp::QoS(1).transient_local(), std::bind(&KinematicTranslator::on_robot_description, this, _1));
  movement_enabled_sub_ = create_subscription<std_msgs::msg::Bool>(
    declare_parameter<std::string>("movement_enabled_topic", "movement_enabled"),
    rclcpp::QoS(1).transient_local(), std::bind(&KinematicTranslator::on_movement_enabled, this, _1));
  get_step_client_ = create_client<lsrc_interfaces::srv::GetStep>(get_step_service_);
  action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
    this, declare_parameter<std::string>(
      "controller_action", "/joint_trajectory_controller/follow_joint_trajectory"));

  last_request_time_ = steady_clock_.now();
  watchdog_timer_ = create_wall_timer(500ms, std::bind(&KinematicTranslator::watchdog_callback, this));
  RCLCPP_INFO(get_logger(), "KT ready: %zu legs, %zu joints, IK '%s'", robot_.n_legs(),
    joint_names_.size(), plugin.c_str());
}

// Joint limits come from the URDF (the real mechanical limits of the robot).
void KinematicTranslator::on_robot_description(const std_msgs::msg::String::ConstSharedPtr msg)
{
  urdf::Model model;
  if (!model.initString(msg->data)) {
    RCLCPP_ERROR(get_logger(), "Could not parse robot_description; joint limits not applied");
    return;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto joint = model.getJoint(joint_names_[i]);
    if (!joint) {
      RCLCPP_ERROR(get_logger(), "Joint '%s' is not in robot_description", joint_names_[i].c_str());
      continue;
    }
    if (joint->limits && joint->type != urdf::Joint::CONTINUOUS) {
      limits_[i].min = joint->limits->lower;
      limits_[i].max = joint->limits->upper;
    }
    if (joint->limits && joint->limits->velocity > 0.0) {
      limits_[i].velocity = joint->limits->velocity;
    }
  }
  limits_from_urdf_ = true;
  RCLCPP_INFO(get_logger(), "Joint limits loaded from robot_description");
}

// Foot target of one leg, with the requested body orientation, solved by the IK plugin.
bool KinematicTranslator::solve_leg(
  const LegConfig & leg, const std::array<double, 3> & foot, const lsrc_interfaces::msg::Step & step,
  std::vector<double> & joints)
{
  Eigen::Vector3d target(foot[0], foot[1], foot[2]);
  if (apply_body_rpy_ && step.change_body_rpy) {
    const double r = std::clamp(step.body_rpy_offset.x, -rpy_limits_[0], rpy_limits_[0]);
    const double p = std::clamp(step.body_rpy_offset.y, -rpy_limits_[1], rpy_limits_[1]);
    const double y = std::clamp(step.body_rpy_offset.z, -rpy_limits_[2], rpy_limits_[2]);
    if (r != 0.0 || p != 0.0 || y != 0.0) {
      // Rotate the body around its origin while the foot stays in place.
      const Eigen::Matrix3d R = (Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()) *
        Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ())).toRotationMatrix();
      const Eigen::Vector3d origin(leg.origin_mm[0], leg.origin_mm[1], leg.origin_mm[2]);
      target = R.transpose() * (target + origin) - origin;
    }
  }
  joints.assign(leg.joints.size(), std::numeric_limits<double>::quiet_NaN());
  if (!ik_->solve(leg, target.x(), target.y(), target.z(), joints)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "IK: leg '%s' cannot reach [%.1f, %.1f, %.1f] mm", leg.name.c_str(), target.x(), target.y(),
      target.z());
    return false;
  }
  if (joints.size() != leg.joints.size() ||
    std::any_of(joints.begin(), joints.end(), [](double v) {return !std::isfinite(v);}))
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
      "IK: leg '%s' returned %zu values (expected %zu) or NaN", leg.name.c_str(), joints.size(),
      leg.joints.size());
    return false;
  }
  return true;
}

void KinematicTranslator::on_movement_enabled(const std_msgs::msg::Bool::ConstSharedPtr msg)
{
  if (!msg->data && movement_enabled_ && !finished_step_ && sent_seq_ == step_seq_ &&
    !sent_trajectory_.points.empty())
  {
    abort_step();
  }
  movement_enabled_ = msg->data;
  if (movement_enabled_ && finished_step_) {
    request_next_step();
  }
}

void KinematicTranslator::request_next_step()
{
  if (!movement_enabled_) {return;}
  if (!get_step_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for service %s",
      get_step_client_->get_service_name());
    finished_step_ = true;
    return;
  }
  if (!action_client_->action_server_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for the controller action server");
    finished_step_ = true;
    return;
  }
  finished_step_ = false;
  last_request_time_ = steady_clock_.now();
  const uint64_t seq = ++step_seq_;

  auto request = std::make_shared<lsrc_interfaces::srv::GetStep::Request>();
  if (current_valid_) {
    request->current_leg_positions = current_feet_;
    request->current_body_height = static_cast<float>(current_height_);
    request->current_rpy.x = current_rpy_[0];
    request->current_rpy.y = current_rpy_[1];
    request->current_rpy.z = current_rpy_[2];
  }
  get_step_client_->async_send_request(
    request, [this, seq](rclcpp::Client<lsrc_interfaces::srv::GetStep>::SharedFuture future) {
      on_step_received(future, seq);
    });
}

void KinematicTranslator::on_step_received(
  rclcpp::Client<lsrc_interfaces::srv::GetStep>::SharedFuture future, uint64_t seq)
{
  auto res = future.get();
  if (seq != step_seq_) {return;}   // Answer to a step the watchdog already gave up on.
  pending_valid_ = false;
  if (!res || !res->available || res->step.points.empty()) {
    finished_step_ = true;
    return;
  }
  const size_t n = robot_.n_legs();

  JointTrajectory trajectory;
  trajectory.joint_names = joint_names_;
  std::vector<double> leg_joints;
  bool clamped = false;
  for (const auto & sp : res->step.points) {
    if (sp.positions.size() != n * 3) {
      RCLCPP_ERROR(get_logger(), "Step point has %zu values, expected %zu (n_legs * 3)",
        sp.positions.size(), n * 3);
      finished_step_ = true;
      return;
    }
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.reserve(joint_names_.size());
    for (const auto & leg : robot_.legs) {
      const size_t idx = leg.index * 3;
      if (!solve_leg(leg, {sp.positions[idx], sp.positions[idx + 1], sp.positions[idx + 2]},
          res->step, leg_joints))
      {
        finished_step_ = true;   // Skip the step; the watchdog asks for the next one.
        return;
      }
      point.positions.insert(point.positions.end(), leg_joints.begin(), leg_joints.end());
    }
    for (size_t j = 0; j < point.positions.size(); ++j) {
      const double v = std::clamp(point.positions[j], limits_[j].min, limits_[j].max);
      clamped = clamped || std::abs(v - point.positions[j]) > 1e-3;
      point.positions[j] = v;
    }
    point.time_from_start = sp.time_from_start;
    trajectory.points.push_back(std::move(point));
  }
  if (clamped) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Some joint targets were clamped to the URDF limits");
  }
  if (!limits_from_urdf_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "No robot_description received yet: joint limits are not applied");
  }

  std::string slowest;
  const double slow = limit_joint_velocity(trajectory, slowest);
  if (slow > 1.01) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Step slowed down x%.2f: joint %s would exceed %.0f%% of its velocity limit", slow, slowest.c_str(),
      joint_velocity_scale_ * 100.0);
  }
  sent_start_joints_ = last_joints_;
  sent_start_feet_ = current_valid_ ? current_feet_ : std::vector<float>{};
  sent_feet_.clear();
  for (const auto & sp : res->step.points) {sent_feet_.push_back(sp.positions);}
  sent_trajectory_ = trajectory;
  sent_time_ = steady_clock_.now();
  sent_seq_ = seq;
  goal_handle_.reset();
  last_joints_ = trajectory.points.back().positions;

  const auto & end = trajectory.points.back().time_from_start;
  current_duration_s_ = end.sec + end.nanosec * 1e-9;

  pending_feet_ = res->step.points.back().positions;
  pending_height_ = res->step.body_height;
  pending_rpy_ = res->step.change_body_rpy ?
    std::array<double, 3>{res->step.body_rpy_offset.x, res->step.body_rpy_offset.y, res->step.body_rpy_offset.z} :
    current_rpy_;
  pending_valid_ = true;

  FollowJointTrajectory::Goal goal;
  goal.trajectory = trajectory;
  rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
  options.goal_response_callback = [this, seq](const GoalHandleFJT::SharedPtr & goal) {on_goal_response(goal, seq);};
  options.result_callback = [this, seq](const GoalHandleFJT::WrappedResult & result) {on_action_result(result, seq);};
  action_client_->async_send_goal(goal, options);
}

// Spreads the points of `trajectory` in time so that no joint moves faster than joint_velocity_scale x its URDF
// velocity limit (the first segment starts at the last point sent). Returns how much longer the step became
// (1 = unchanged) and the joint that needed most time.
double KinematicTranslator::limit_joint_velocity(JointTrajectory & trajectory, std::string & slowest_joint) const
{
  if (joint_velocity_scale_ <= 0.0 || trajectory.points.empty()) {return 1.0;}
  const auto to_s = [](const builtin_interfaces::msg::Duration & d) {return d.sec + d.nanosec * 1e-9;};
  const double original_end = to_s(trajectory.points.back().time_from_start);
  const std::vector<double> * prev = last_joints_.size() == joint_names_.size() ? &last_joints_ : nullptr;
  double prev_original = 0.0, prev_new = 0.0, worst = 1.0;
  for (auto & point : trajectory.points) {
    const double t = to_s(point.time_from_start);
    double dt = t - prev_original;
    if (prev) {
      for (size_t j = 0; j < point.positions.size(); ++j) {
        if (limits_[j].velocity <= 0.0) {continue;}
        const double needed = std::abs(point.positions[j] - (*prev)[j]) / (limits_[j].velocity * joint_velocity_scale_);
        if (needed > dt + 1e-6) {
          if (t - prev_original > 1e-6 && needed / (t - prev_original) > worst) {
            worst = needed / (t - prev_original);
            slowest_joint = joint_names_[j];
          }
          dt = needed;
        }
      }
    }
    prev_original = t;
    prev_new += dt;
    point.time_from_start.sec = static_cast<int32_t>(std::floor(prev_new));
    point.time_from_start.nanosec = static_cast<uint32_t>((prev_new - std::floor(prev_new)) * 1e9);
    prev = &point.positions;
  }
  return original_end > 0.0 ? prev_new / original_end : 1.0;
}

void KinematicTranslator::on_goal_response(const GoalHandleFJT::SharedPtr & goal, uint64_t seq)
{
  if (goal && seq == aborted_seq_) {
    // The step was aborted before the controller accepted it: stop it now.
    action_client_->async_cancel_goal(goal);
    return;
  }
  if (seq != step_seq_) {return;}
  goal_handle_ = goal;
  if (!goal) {
    // Usually the controller is loaded but not active yet (start-up). Do not retry at once: the watchdog asks
    // for the next step in 0.5 s.
    RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 2000,
      "Trajectory rejected by the controller (is it active?); retrying");
    pending_valid_ = false;
    finished_step_ = true;
  }
}

void KinematicTranslator::on_action_result(const GoalHandleFJT::WrappedResult & result, uint64_t seq)
{
  // A step the watchdog gave up on ends ABORTED when the next goal preempts it: ignore it, or a second chain of
  // steps would start and the two would preempt each other forever.
  if (seq != step_seq_) {return;}
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    if (pending_valid_) {
      current_feet_ = pending_feet_;
      current_rpy_ = pending_rpy_;
      current_height_ = pending_height_;
      current_valid_ = true;
    }
  } else {
    RCLCPP_ERROR(get_logger(), "Trajectory ended with code %d (error %d: %s)",
      static_cast<int>(result.code), result.result ? result.result->error_code : 0,
      result.result ? result.result->error_string.c_str() : "");
  }
  pending_valid_ = false;
  finished_step_ = true;
  request_next_step();
}

void KinematicTranslator::abort_step()
{
  const auto to_s = [](const builtin_interfaces::msg::Duration & d) {return d.sec + d.nanosec * 1e-9;};
  const double t = (steady_clock_.now() - sent_time_).seconds();
  const auto & pts = sent_trajectory_.points;
  // Point reached at time t, interpolated between the two points around it (the controller interpolates too).
  size_t k = 0;
  while (k < pts.size() && to_s(pts[k].time_from_start) <= t) {++k;}
  std::vector<double> joints;
  std::vector<float> feet;
  if (k == pts.size()) {
    joints = pts.back().positions;
    feet = sent_feet_.back();
  } else {
    const double t1 = to_s(pts[k].time_from_start);
    const double t0 = k > 0 ? to_s(pts[k - 1].time_from_start) : 0.0;
    const double u = t1 > t0 ? std::clamp((t - t0) / (t1 - t0), 0.0, 1.0) : 1.0;
    const std::vector<double> & j0 = k > 0 ? pts[k - 1].positions : sent_start_joints_;
    const std::vector<float> & f0 = k > 0 ? sent_feet_[k - 1] : sent_start_feet_;
    joints = pts[k].positions;
    if (j0.size() == joints.size()) {
      for (size_t i = 0; i < joints.size(); ++i) {joints[i] = j0[i] + u * (joints[i] - j0[i]);}
    }
    feet = sent_feet_[k];
    if (f0.size() == feet.size()) {
      for (size_t i = 0; i < feet.size(); ++i) {feet[i] = static_cast<float>(f0[i] + u * (feet[i] - f0[i]));}
    }
  }
  last_joints_ = joints;
  current_feet_ = feet;
  current_valid_ = true;
  pending_valid_ = false;
  aborted_seq_ = step_seq_;
  if (goal_handle_) {action_client_->async_cancel_goal(goal_handle_);}
  goal_handle_.reset();
  ++step_seq_;   // Late answers of the aborted step are ignored.
  finished_step_ = true;
  RCLCPP_WARN(get_logger(), "Movement disabled: step stopped after %.2f of %.2f s", t, current_duration_s_);
}

void KinematicTranslator::watchdog_callback()
{
  if (!movement_enabled_) {return;}
  if (finished_step_) {
    // Service was not ready before, or the FTG had nothing: try again.
    request_next_step();
    return;
  }
  const double elapsed = (steady_clock_.now() - last_request_time_).seconds();
  const double max_allowed = std::max(1.5, current_duration_s_ + 2.0);
  if (elapsed > max_allowed) {
    RCLCPP_ERROR(get_logger(), "Step timed out after %.2f s; requesting a new one", elapsed);
    finished_step_ = true;
    request_next_step();
  }
}

}  // namespace lsrc_mov_control
