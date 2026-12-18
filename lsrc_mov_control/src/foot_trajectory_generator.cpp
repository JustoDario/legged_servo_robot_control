// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Based on the foot trajectory generator of the COCO quadruped, generalised to any number of legs.

#include "lsrc_mov_control/foot_trajectory_generator.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace lsrc_mov_control
{

using std::placeholders::_1;
using std::placeholders::_2;

namespace
{
constexpr double kEps = 1e-3;

}  // namespace

FootTrajectoryGenerator::FootTrajectoryGenerator(const rclcpp::NodeOptions & options)
: Node("foot_trajectory_generator", options)
{
  initialize_parameters();

  movement_enabled_pub_ = create_publisher<std_msgs::msg::Bool>(
    declare_parameter<std::string>("movement_enabled_topic", "movement_enabled"),
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

  current_positions_ = standby_positions();
  fifo_.resize(max_fifo_);
  fifo_factor_.assign(max_fifo_, 1.0);
  Step init_step;
  generate_standby_step(init_step);
  push_step(init_step);
  movement_enabled_switch(true);

  twist_sub_ = create_subscription<Twist>(
    declare_parameter<std::string>("twist_topic", "cmd_vel"), 1,
    std::bind(&FootTrajectoryGenerator::twist_callback, this, _1));
  height_sub_ = create_subscription<Height>(
    declare_parameter<std::string>("height_topic", "body_height"), 10,
    std::bind(&FootTrajectoryGenerator::height_callback, this, _1));
  orientation_sub_ = create_subscription<Orientation>(
    declare_parameter<std::string>("orientation_topic", "body_orientation"), 10,
    std::bind(&FootTrajectoryGenerator::orientation_callback, this, _1));
  get_step_srv_ = create_service<GetStep>(
    declare_parameter<std::string>("ftg_get_step_service", "ftg/get_step"),
    std::bind(&FootTrajectoryGenerator::provide_step, this, _1, _2));
  shutdown_srv_ = create_service<std_srvs::srv::Trigger>(
    declare_parameter<std::string>("shutdown_service", "shutdown"),
    std::bind(&FootTrajectoryGenerator::shutdown_movement, this, _1, _2));
  emote_server_ = rclcpp_action::create_server<EmoteAction>(
    this, declare_parameter<std::string>("emote_action", "execute_emote"),
    std::bind(&FootTrajectoryGenerator::handle_emote_goal, this, _1, _2),
    std::bind(&FootTrajectoryGenerator::handle_emote_cancel, this, _1),
    std::bind(&FootTrajectoryGenerator::handle_emote_accepted, this, _1));

  last_twist_time_ = now();
  const auto period = std::chrono::milliseconds(std::max(10, static_cast<int>(twist_timeout_s_ * 250.0)));
  watchdog_timer_ = create_wall_timer(period, std::bind(&FootTrajectoryGenerator::watchdog_callback, this));

  std::string enabled;
  for (const auto & [name, ids] : movement_names()) {
    if (movements_.at(ids.front()).enabled) {enabled += name + " ";}
  }
  RCLCPP_INFO(
    get_logger(), "FTG ready: %zu legs (%s), movements: %s, emotes: %zu", robot_.n_legs(),
    robot_.configuration.c_str(), enabled.c_str(), emotes_.size());
  if (speed_enabled_) {
    RCLCPP_INFO(
      get_logger(), "Speed: x%.2f at %.2f m/s (%.2f rad/s), factor %.2f-%.2f, ramp %.2f/s, max %.2f Hz",
      1.0, speed_ref_linear_, speed_ref_angular_, speed_min_factor_, speed_max_factor_, speed_ramp_per_s_,
      speed_max_frequency_hz_);
  }
}

void FootTrajectoryGenerator::initialize_parameters()
{
  robot_ = load_robot_config(*this);
  const size_t n = robot_.n_legs();

  twist_timeout_s_ = declare_parameter("twist_timeout_s", 0.4);
  step_resolution_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("step_points_per_step", 10)));
  max_fifo_ = static_cast<size_t>(std::max<int64_t>(2, declare_parameter<int64_t>("max_fifo", 8)));
  lin_tol_ = declare_parameter("linear_tolerance", 0.05);
  ang_tol_ = declare_parameter("angular_tolerance", 0.1);
  default_height_mm_ = declare_parameter("default_height_mm", 0.0);
  standby_step_s_ = declare_parameter("standby_step_s", 0.5);
  transition_step_s_ = declare_parameter("transition_step_s", 0.25);
  hold_step_s_ = declare_parameter("emote_hold_step_s", 0.2);
  max_curvature_ = declare_parameter("max_curvature", 5.0);

  phases_ = declare_parameter<std::vector<double>>("gait_phases", std::vector<double>{});
  if (phases_.empty()) {
    phases_ = default_phases(robot_.configuration, n);
  } else if (phases_.size() != n) {
    throw std::runtime_error("gait_phases must have one value per leg");
  }

  movements_ = declare_movement_params(*this, n);

  // Speed: the size of cmd_vel scales the frequency of the gait of each movement. At speed.reference_linear
  // (m/s; spins: speed.reference_angular rad/s) the gait runs as tuned (factor 1).
  speed_enabled_ = declare_parameter("speed.enabled", speed_enabled_);
  speed_ref_linear_ = declare_parameter("speed.reference_linear", speed_ref_linear_);
  speed_ref_angular_ = declare_parameter("speed.reference_angular", speed_ref_angular_);
  speed_min_factor_ = declare_parameter("speed.min_factor", speed_min_factor_);
  speed_max_factor_ = declare_parameter("speed.max_factor", speed_max_factor_);
  speed_start_factor_ = declare_parameter("speed.start_factor", speed_start_factor_);
  speed_ramp_per_s_ = declare_parameter("speed.ramp_per_s", speed_ramp_per_s_);
  speed_max_frequency_hz_ = declare_parameter("speed.max_frequency_hz", speed_max_frequency_hz_);
  if (speed_ref_linear_ <= 0.0 || speed_ref_angular_ <= 0.0 || speed_min_factor_ <= 0.0 ||
    speed_max_factor_ < speed_min_factor_ || speed_ramp_per_s_ <= 0.0 || speed_max_frequency_hz_ <= 0.0)
  {
    throw std::runtime_error(
      "speed.*: reference_* > 0, 0 < min_factor <= max_factor, ramp_per_s > 0 and max_frequency_hz > 0");
  }

  const auto emotes_file = declare_parameter<std::string>("emotes_file", "");
  if (!emotes_file.empty()) {
    load_emotes(emotes_file);
  }
}

// ---------------- Emotes file ----------------
//
// emotes:
//   <name>:
//     points:
//       - time_s: 1.0                       # from the start of the emote, strictly increasing
//         positions_mm: [x0, y0, z0, ...]   # n_legs * 3, relative to each leg origin
//       - time_s: 2.0
//         standby_offset_mm: [dx0, dy0, dz0, ...]   # alternative: offset from the standby positions
void FootTrajectoryGenerator::load_emotes(const std::string & path)
{
  const size_t n = robot_.n_legs() * 3;
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception & e) {
    throw std::runtime_error("Cannot read emotes_file '" + path + "': " + e.what());
  }
  if (!root["emotes"]) {
    RCLCPP_WARN(get_logger(), "emotes_file '%s' has no 'emotes' key", path.c_str());
    return;
  }
  const auto standby = standby_positions();
  for (const auto & item : root["emotes"]) {
    const auto name = item.first.as<std::string>();
    Step step;
    step.no_movement = true;
    double last_t = 0.0;
    std::string error;
    const auto points = item.second["points"];
    if (!points || !points.IsSequence() || points.size() == 0) {
      error = "needs a non-empty 'points' list";
    }
    for (size_t i = 0; error.empty() && i < points.size(); ++i) {
      const auto pt = points[i];
      const double t = pt["time_s"] ? pt["time_s"].as<double>() : -1.0;
      if (t <= last_t) {
        error = "point " + std::to_string(i) + ": time_s must be > 0 and increasing";
        break;
      }
      last_t = t;
      const bool absolute = static_cast<bool>(pt["positions_mm"]);
      const auto values = absolute ? pt["positions_mm"] : pt["standby_offset_mm"];
      if (!values || values.size() != n) {
        error = "point " + std::to_string(i) + ": needs positions_mm or standby_offset_mm with " +
          std::to_string(n) + " values (n_legs * 3)";
        break;
      }
      StepPoint sp;
      sp.positions.resize(n);
      for (size_t k = 0; k < n; ++k) {
        const double v = values[k].as<double>();
        sp.positions[k] = static_cast<float>(absolute ? v : standby[k] + v);
      }
      set_time(sp, t);
      step.points.push_back(sp);
    }
    if (!error.empty()) {
      RCLCPP_ERROR(get_logger(), "Emote '%s' ignored: %s", name.c_str(), error.c_str());
      continue;
    }
    emotes_[name] = step;
  }
}

// ---------------- Helpers ----------------

void FootTrajectoryGenerator::set_time(StepPoint & point, double t_s)
{
  point.time_from_start.sec = static_cast<int32_t>(std::floor(t_s));
  point.time_from_start.nanosec = static_cast<uint32_t>((t_s - std::floor(t_s)) * 1e9);
}

std::vector<double> FootTrajectoryGenerator::standby_positions() const
{
  std::vector<double> out(robot_.n_legs() * 3);
  for (const auto & leg : robot_.legs) {
    for (size_t k = 0; k < 3; ++k) {
      out[leg.index * 3 + k] = leg.standby_mm[k];
    }
    out[leg.index * 3 + 2] += height_offset_mm_;
  }
  return out;
}

// ---------------- FIFO ----------------

void FootTrajectoryGenerator::push_step(const Step & step)
{
  if (size_ >= max_fifo_) {return;}
  fifo_[tail_] = step;
  fifo_factor_[tail_] = speed_generation_;
  tail_ = (tail_ + 1) % max_fifo_;
  ++size_;
}

bool FootTrajectoryGenerator::pop_step(Step & step)
{
  if (size_ == 0) {return false;}
  step = fifo_[head_];
  speed_executing_ = fifo_factor_[head_];
  head_ = (head_ + 1) % max_fifo_;
  --size_;
  if (!step.no_movement) {
    // The step is consumed: the real phase advances half a cycle.
    global_phase_ = std::fmod(global_phase_ + M_PI, 2.0 * M_PI);
  }
  return true;
}

void FootTrajectoryGenerator::clear_buffer()
{
  head_ = tail_ = size_ = 0;
  generation_phase_ = global_phase_;
  speed_generation_ = speed_executing_;
}

void FootTrajectoryGenerator::refill_buffer()
{
  while (size_ < max_fifo_) {
    // Ramp: the factor moves towards the target by at most ramp_per_s per second of the step it starts.
    const double dt = 1.0 / (2.0 * step_frequency(cpg_, speed_generation_));
    const double max_change = speed_ramp_per_s_ * dt;
    speed_generation_ += std::clamp(speed_target_ - speed_generation_, -max_change, max_change);
    Step s;
    generate_step(cpg_, s);
    push_step(s);
  }
}

// ---------------- Step generation ----------------

// One step = half a gait cycle. Each foot follows the CPG: stance (on the ground, moving backwards
// relative to the body) while its phase is below the duty factor, then swing (lifted, moving forwards).
void FootTrajectoryGenerator::generate_step(Cpg & cpg, Step & step)
{
  const double phase_inc = M_PI / static_cast<double>(step_resolution_);
  const double t_step = 1.0 / (2.0 * step_frequency(cpg, speed_generation_));
  const double dt = t_step / static_cast<double>(step_resolution_);

  step.points.clear();
  step.no_movement = false;
  for (size_t i = 0; i < step_resolution_; ++i) {
    generation_phase_ += phase_inc;
    StepPoint point;
    const auto pos = gait_positions(cpg, generation_phase_);
    point.positions.assign(pos.begin(), pos.end());
    set_time(point, dt * static_cast<double>(i + 1));
    step.points.push_back(point);
  }
}

// Frequency of the gait with speed factor `factor`, never above speed.max_frequency_hz.
double FootTrajectoryGenerator::step_frequency(const Cpg & cpg, double factor) const
{
  const double f = cpg.params.frequency_hz * (speed_enabled_ ? factor : 1.0);
  return std::min(f, std::max(speed_max_frequency_hz_, cpg.params.frequency_hz));
}

// Speed factor asked by cmd_vel: size of the command over the reference speed, within [min, max]_factor.
double FootTrajectoryGenerator::target_speed_factor(MovementId id, const Twist & t) const
{
  if (!speed_enabled_) {return 1.0;}
  const double ratio = (id == MovementId::SPIN_LEFT || id == MovementId::SPIN_RIGHT) ?
    std::abs(t.angular.z) / speed_ref_angular_ : std::hypot(t.linear.x, t.linear.y) / speed_ref_linear_;
  return std::clamp(ratio, speed_min_factor_, speed_max_factor_);
}

void FootTrajectoryGenerator::generate_standby_step(Step & step)
{
  generate_transition_step(step, standby_positions());
  // Linear interpolation is enough here; keep the longer standby duration.
  const double dt = standby_step_s_ / static_cast<double>(step_resolution_);
  for (size_t i = 0; i < step.points.size(); ++i) {
    set_time(step.points[i], dt * static_cast<double>(i + 1));
  }
}

// Smooth (cosine) interpolation from the current foot positions to `target`.
void FootTrajectoryGenerator::generate_transition_step(Step & step, const std::vector<double> & target)
{
  const size_t n = target.size();
  const double dt = transition_step_s_ / static_cast<double>(step_resolution_);
  step.points.clear();
  for (size_t i = 0; i < step_resolution_; ++i) {
    const double u = static_cast<double>(i + 1) / static_cast<double>(step_resolution_);
    const double s = 0.5 * (1.0 - std::cos(M_PI * u));
    StepPoint point;
    point.positions.resize(n);
    for (size_t k = 0; k < n; ++k) {
      const double start = current_positions_.size() == n ? current_positions_[k] : target[k];
      point.positions[k] = static_cast<float>(start + s * (target[k] - start));
    }
    set_time(point, dt * static_cast<double>(i + 1));
    step.points.push_back(point);
  }
  step.no_movement = true;  // Does not advance the gait phase.
}

void FootTrajectoryGenerator::transition_to_standby()
{
  if (movement_ == MovementId::STANDBY) {return;}
  movement_ = MovementId::STANDBY;
  clear_buffer();
  Step s;
  generate_standby_step(s);
  push_step(s);
  RCLCPP_INFO(get_logger(), "Transitioning to STANDBY");
}

void FootTrajectoryGenerator::movement_enabled_switch(bool enabled)
{
  if (enabled == movement_enabled_) {return;}
  movement_enabled_ = enabled;
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  movement_enabled_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "Movement %s", enabled ? "ENABLED" : "DISABLED");
}

// ---------------- Movement mapping ----------------
//
//            x+ (forward)
//               |
//   y+ (left) --o-- y- (right)       angular.z > 0: spin left (counter-clockwise)
//               |
MovementId FootTrajectoryGenerator::classify(const Twist & t) const
{
  const double x = std::abs(t.linear.x), y = std::abs(t.linear.y), z = std::abs(t.angular.z);
  const bool mx = x >= lin_tol_, my = y >= lin_tol_, mz = z >= ang_tol_;
  if (!mx && !my && !mz) {return MovementId::STANDBY;}
  if (mz && !mx && !my) {return t.angular.z > 0.0 ? MovementId::SPIN_LEFT : MovementId::SPIN_RIGHT;}
  if (mx && !my) {return t.linear.x > 0.0 ? MovementId::FORWARD : MovementId::BACKWARD;}  // With mz: arc.
  if (mz) {return MovementId::STANDBY;}  // Sideways/diagonal + rotation: not supported.
  if (my && !mx) {return t.linear.y > 0.0 ? MovementId::SIDE_LEFT : MovementId::SIDE_RIGHT;}
  if (t.linear.x > 0.0) {return t.linear.y > 0.0 ? MovementId::D_FRONT_LEFT : MovementId::D_FRONT_RIGHT;}
  return t.linear.y > 0.0 ? MovementId::D_BACK_LEFT : MovementId::D_BACK_RIGHT;
}

const MovementParams * FootTrajectoryGenerator::params_for(MovementId id) const
{
  auto it = movements_.find(id);
  return it == movements_.end() ? nullptr : &it->second;
}

void FootTrajectoryGenerator::build_cpg(MovementId id, double vx, double vy)
{
  cpg_ = make_cpg(robot_, *params_for(id), phases_, id, vx, vy, curvature_, standby_positions(), height_offset_mm_);
}

// ---------------- Callbacks ----------------

void FootTrajectoryGenerator::twist_callback(const Twist::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (active_emote_) {return;}  // Emotes have priority.
  last_twist_time_ = now();

  MovementId id = classify(*msg);
  const auto * params = params_for(id);
  if (id != MovementId::STANDBY && (!params || !params->enabled)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Movement %u is not enabled for this robot",
      static_cast<unsigned>(id));
    id = MovementId::STANDBY;
  }

  if (id == MovementId::STANDBY) {
    transition_to_standby();
    first_twist_received_ = true;
    return;
  }
  double curvature = 0.0;
  if ((id == MovementId::FORWARD || id == MovementId::BACKWARD) && std::abs(msg->angular.z) >= ang_tol_) {
    curvature = std::clamp(msg->angular.z / msg->linear.x, -max_curvature_, max_curvature_);
  }
  const double target = target_speed_factor(id, *msg);
  if (id != movement_ || !first_twist_received_ || std::abs(curvature - curvature_) > 0.05) {
    const bool from_standby = movement_ == MovementId::STANDBY || movement_ == MovementId::EMOTE;
    movement_ = id;
    curvature_ = curvature;
    clear_buffer();
    // Start (or change direction) slowly and speed up with the ramp. An arc that only changes its curvature
    // keeps the current speed.
    if (from_standby || id != cpg_id_) {
      speed_executing_ = speed_generation_ = std::min(target, speed_start_factor_);
    }
    speed_target_ = target;
    cpg_id_ = id;
    build_cpg(id, msg->linear.x, msg->linear.y);
    // Move smoothly to the standby of this movement before the first gait step.
    Step transition;
    generate_transition_step(transition, cpg_.standby);
    push_step(transition);
    refill_buffer();
    movement_enabled_switch(true);
  } else if (std::abs(target - speed_target_) > 0.01) {
    // Same movement, other speed: regenerate the queued steps from the step being executed, with the ramp.
    speed_target_ = target;
    clear_buffer();
    refill_buffer();
    RCLCPP_INFO(get_logger(), "Speed factor -> %.2f", target);
  }
  first_twist_received_ = true;
}

void FootTrajectoryGenerator::height_callback(const Height::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mtx_);
  const double offset = msg->height_mm - default_height_mm_;
  if (std::abs(offset - height_offset_mm_) > kEps) {
    height_offset_mm_ = offset;
    movement_enabled_switch(true);
  }
}

void FootTrajectoryGenerator::orientation_callback(const Orientation::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mtx_);
  rpy_ = {msg->roll, msg->pitch, msg->yaw};
  movement_enabled_switch(true);
}

void FootTrajectoryGenerator::watchdog_callback()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (active_emote_ && active_emote_->is_canceling()) {
    hold_after_cancel();
    return;
  }
  if (!first_twist_received_ || movement_ == MovementId::STANDBY || active_emote_) {return;}
  if ((now() - last_twist_time_).seconds() > twist_timeout_s_) {
    RCLCPP_WARN(get_logger(), "cmd_vel timeout: entering standby");
    transition_to_standby();
  }
}

void FootTrajectoryGenerator::provide_step(
  const std::shared_ptr<GetStep::Request> req, std::shared_ptr<GetStep::Response> res)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (resync_pending_ && !req->current_leg_positions.empty() &&
    req->current_leg_positions.size() == current_positions_.size())
  {
    // First step after a cancelled emote: start from where the KT stopped, not from the end of the emote.
    current_positions_.assign(req->current_leg_positions.begin(), req->current_leg_positions.end());
    resync_pending_ = false;
    if (!active_emote_) {
      clear_buffer();
      Step first;
      if (movement_ == MovementId::STANDBY) {
        generate_standby_step(first);
        push_step(first);
      } else {
        generate_transition_step(first, cpg_.standby);
        push_step(first);
        refill_buffer();
      }
    }
  }
  Step s;
  bool found = false;

  if (active_emote_) {
    found = next_emote_step(s);
    res->movement_id = static_cast<uint8_t>(MovementId::EMOTE);
  }
  if (!found) {
    if (size_ == 0) {
      if (movement_ == MovementId::STANDBY) {
        // Keep the pipeline alive while standing (applies height/orientation changes).
        Step standby;
        generate_standby_step(standby);
        push_step(standby);
      } else {
        refill_buffer();
      }
    }
    found = pop_step(s);
    res->movement_id = static_cast<uint8_t>(movement_);
    if (found && !active_emote_) {
      s.change_body_rpy = true;
      s.body_rpy_offset.x = rpy_[0];
      s.body_rpy_offset.y = rpy_[1];
      s.body_rpy_offset.z = rpy_[2];
    }
  }

  if (found && !s.points.empty()) {
    const auto & last = s.points.back().positions;
    current_positions_.assign(last.begin(), last.end());
    s.body_height = static_cast<float>(default_height_mm_ + height_offset_mm_);
    s.header.stamp = now();
  }
  res->step = s;
  res->available = found && movement_enabled_;
}

void FootTrajectoryGenerator::shutdown_movement(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::lock_guard<std::mutex> lock(mtx_);
  if (active_emote_) {finish_emote(false, "Shutdown requested");}
  transition_to_standby();
  movement_enabled_switch(false);
  res->success = true;
  res->message = "Movement disabled";
}

// ---------------- Emote action ----------------

rclcpp_action::GoalResponse FootTrajectoryGenerator::handle_emote_goal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const EmoteAction::Goal> goal)
{
  (void)uuid;
  std::lock_guard<std::mutex> lock(mtx_);
  if (active_emote_) {
    if (emote_continuous_ && goal->emote_name == emote_name_) {
      // The same continuous emote again means "stop holding".
      emote_stop_requested_ = true;
      RCLCPP_INFO(get_logger(), "Stopping continuous emote '%s'", emote_name_.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Emote rejected: '%s' is still playing", emote_name_.c_str());
    }
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (emotes_.count(goal->emote_name) == 0) {
    RCLCPP_WARN(get_logger(), "Emote rejected: '%s' is not in emotes_file", goal->emote_name.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FootTrajectoryGenerator::handle_emote_cancel(
  const std::shared_ptr<GoalHandleEmote> goal)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (active_emote_ && goal == active_emote_) {
    // An emote is sent to the KT as one long step: disabling the movement makes the KT stop the controller where
    // the robot is now, instead of at the end of the emote. The goal is finished by the watchdog timer.
    movement_enabled_switch(false);
    RCLCPP_WARN(get_logger(), "Emote '%s' cancelled: stopping where it is", emote_name_.c_str());
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

// Finishes a cancelled emote: the robot holds where it stopped (movement disabled) until the next command.
void FootTrajectoryGenerator::hold_after_cancel()
{
  auto result = std::make_shared<EmoteAction::Result>();
  result->success = false;
  result->message = "Canceled";
  active_emote_->canceled(result);
  active_emote_.reset();
  movement_ = MovementId::STANDBY;
  clear_buffer();
  resync_pending_ = true;
  movement_enabled_switch(false);
  RCLCPP_INFO(get_logger(), "Emote '%s': canceled, holding the current position", emote_name_.c_str());
}

void FootTrajectoryGenerator::handle_emote_accepted(const std::shared_ptr<GoalHandleEmote> goal)
{
  std::lock_guard<std::mutex> lock(mtx_);
  active_emote_ = goal;
  emote_name_ = goal->get_goal()->emote_name;
  emote_continuous_ = goal->get_goal()->is_continuous;
  emote_stop_requested_ = false;
  emote_index_ = 0;
  movement_ = MovementId::EMOTE;
  clear_buffer();
  movement_enabled_switch(true);
  RCLCPP_INFO(get_logger(), "Playing emote '%s'", emote_name_.c_str());
}

// Returns the next step of the active emote. When the emote is over it finishes the goal and returns
// false, so the caller falls back to standby.
bool FootTrajectoryGenerator::next_emote_step(Step & step)
{
  auto feedback = std::make_shared<EmoteAction::Feedback>();
  if (active_emote_->is_canceling()) {
    hold_after_cancel();
    return false;
  }
  if (emote_index_ == 0) {
    step = emotes_.at(emote_name_);
    emote_index_ = 1;
    feedback->progress = emote_continuous_ ? 0.5f : 1.0f;
    active_emote_->publish_feedback(feedback);
    return true;
  }
  if (emote_continuous_ && !emote_stop_requested_) {
    // Hold the last point.
    step = Step();
    step.no_movement = true;
    StepPoint p;
    p.positions = emotes_.at(emote_name_).points.back().positions;
    set_time(p, hold_step_s_);
    step.points.push_back(p);
    return true;
  }
  finish_emote(true, "Emote finished");
  return false;
}

void FootTrajectoryGenerator::finish_emote(bool success, const std::string & message)
{
  auto result = std::make_shared<EmoteAction::Result>();
  result->success = success;
  result->message = message;
  if (success) {
    active_emote_->succeed(result);
  } else {
    active_emote_->abort(result);
  }
  active_emote_.reset();
  RCLCPP_INFO(get_logger(), "Emote '%s': %s", emote_name_.c_str(), message.c_str());
  movement_ = MovementId::EMOTE;  // Forces transition_to_standby to run.
  transition_to_standby();
}

}  // namespace lsrc_mov_control
