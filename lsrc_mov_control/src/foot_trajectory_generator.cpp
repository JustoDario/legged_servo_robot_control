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

const std::vector<std::pair<std::string, std::vector<MovementId>>> kMovementNames = {
  {"forward", {MovementId::FORWARD}},
  {"backward", {MovementId::BACKWARD}},
  {"side_left", {MovementId::SIDE_LEFT}},
  {"side_right", {MovementId::SIDE_RIGHT}},
  {"spin_left", {MovementId::SPIN_LEFT}},
  {"spin_right", {MovementId::SPIN_RIGHT}},
  {"diagonal", {MovementId::D_FRONT_LEFT, MovementId::D_FRONT_RIGHT, MovementId::D_BACK_LEFT,
      MovementId::D_BACK_RIGHT}},
};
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
  for (const auto & [name, ids] : kMovementNames) {
    if (movements_.at(ids.front()).enabled) {enabled += name + " ";}
  }
  RCLCPP_INFO(
    get_logger(), "FTG ready: %zu legs (%s), movements: %s, emotes: %zu", robot_.n_legs(),
    robot_.configuration.c_str(), enabled.c_str(), emotes_.size());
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

  std::vector<std::string> all_names;
  for (const auto & m : kMovementNames) {all_names.push_back(m.first);}
  const auto enabled = declare_parameter<std::vector<std::string>>("movements_enabled", all_names);

  for (const auto & [name, ids] : kMovementNames) {
    const std::string p = "movement." + name + ".";
    MovementParams m;
    m.enabled = std::find(enabled.begin(), enabled.end(), name) != enabled.end();
    m.duty_factor = declare_parameter(p + "duty_factor", m.duty_factor);
    m.frequency_hz = declare_parameter(p + "frequency_hz", m.frequency_hz);
    m.step_length_mm = declare_parameter(p + "step_length_mm", m.step_length_mm);
    m.step_height_mm = declare_parameter(p + "step_height_mm", m.step_height_mm);
    m.standby_mm = declare_parameter<std::vector<double>>(p + "standby_mm", std::vector<double>{});
    m.leg_step_scale = declare_parameter<std::vector<double>>(p + "leg_step_scale", std::vector<double>{});
    m.step_out_mm = declare_parameter(p + "step_out_mm", m.step_out_mm);
    if (!m.leg_step_scale.empty() && m.leg_step_scale.size() != n) {
      throw std::runtime_error(p + "leg_step_scale must be empty or have one value per leg");
    }
    if (m.duty_factor <= 0.0 || m.duty_factor >= 1.0 || m.frequency_hz <= 0.0) {
      throw std::runtime_error(p + "duty_factor must be in (0, 1) and frequency_hz > 0");
    }
    if (!m.standby_mm.empty() && m.standby_mm.size() != n * 3) {
      throw std::runtime_error(p + "standby_mm must be empty or have n_legs * 3 values");
    }
    for (auto id : ids) {movements_[id] = m;}
  }
  for (const auto & name : enabled) {
    if (std::none_of(kMovementNames.begin(), kMovementNames.end(), [&](auto & m) {return m.first == name;})) {
      throw std::runtime_error("movements_enabled: unknown movement '" + name + "'");
    }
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
  tail_ = (tail_ + 1) % max_fifo_;
  ++size_;
}

bool FootTrajectoryGenerator::pop_step(Step & step)
{
  if (size_ == 0) {return false;}
  step = fifo_[head_];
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
}

void FootTrajectoryGenerator::refill_buffer()
{
  while (size_ < max_fifo_) {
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
  const size_t n = robot_.n_legs();
  const double phase_inc = M_PI / static_cast<double>(step_resolution_);
  const double t_step = 1.0 / (2.0 * cpg.params.frequency_hz);
  const double dt = t_step / static_cast<double>(step_resolution_);
  const double duty = cpg.params.duty_factor;

  step.points.clear();
  step.no_movement = false;
  for (size_t i = 0; i < step_resolution_; ++i) {
    generation_phase_ += phase_inc;
    StepPoint point;
    point.positions.resize(n * 3);
    for (size_t leg = 0; leg < n; ++leg) {
      double phase = std::fmod(generation_phase_ + cpg.phases[leg], 2.0 * M_PI);
      if (phase < 0.0) {phase += 2.0 * M_PI;}
      const double phi = phase / (2.0 * M_PI);
      const double len = cpg.params.step_length_mm * cpg.scale[leg];
      double advance, lift = 0.0, out;
      if (phi < duty) {
        advance = len / 2.0 - len * (phi / duty);
        out = 1.0 - phi / duty;                 // closes linearly while the foot pushes back
      } else {
        const double v = (phi - duty) / (1.0 - duty);
        advance = -len / 2.0 + len * v;
        lift = cpg.params.step_height_mm * std::sin(M_PI * v);
        out = std::sin(M_PI_2 * v);             // opens early in the swing, fully open at touchdown
      }
      out *= cpg.params.step_out_mm * cpg.out_sign[leg];
      const size_t idx = leg * 3;
      point.positions[idx] = static_cast<float>(cpg.standby[idx] + advance * cpg.directions[leg][0]);
      point.positions[idx + 1] = static_cast<float>(
        cpg.standby[idx + 1] + advance * cpg.directions[leg][1] + out);
      point.positions[idx + 2] = static_cast<float>(cpg.standby[idx + 2] + lift);
    }
    set_time(point, dt * static_cast<double>(i + 1));
    step.points.push_back(point);
  }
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

void FootTrajectoryGenerator::build_cpg(MovementId id, double vx, double vy, double wz)
{
  const size_t n = robot_.n_legs();
  cpg_.params = *params_for(id);
  cpg_.scale = cpg_.params.leg_step_scale.empty() ? std::vector<double>(n, 1.0) : cpg_.params.leg_step_scale;
  cpg_.phases = phases_;
  cpg_.standby = standby_positions();
  cpg_.out_sign.assign(n, 0.0);
  for (size_t leg = 0; leg < n; ++leg) {
    const double y = robot_.legs[leg].origin_mm[1];
    cpg_.out_sign[leg] = y > 0.0 ? 1.0 : (y < 0.0 ? -1.0 : 0.0);
  }
  if (!cpg_.params.standby_mm.empty()) {
    cpg_.standby = cpg_.params.standby_mm;
    for (size_t leg = 0; leg < n; ++leg) {cpg_.standby[leg * 3 + 2] += height_offset_mm_;}
  }

  cpg_.directions.assign(n, {0.0, 0.0});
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
        for (const auto & leg : robot_.legs) {
          const double tx = -leg.origin_mm[1], ty = leg.origin_mm[0];
          const double norm = std::hypot(tx, ty);
          if (norm > kEps) {cpg_.directions[leg.index] = {sign * tx / norm, sign * ty / norm};}
        }
        return;
      }
    default: {
        const double norm = std::hypot(vx, vy);
        if (norm > kEps) {common = {vx / norm, vy / norm};}
      }
  }
  cpg_.directions.assign(n, common);

  // Arc (forward/backward while turning): each leg follows the velocity of its origin, v + w x r, so the
  // outer legs make longer steps than the inner ones.
  if ((id == MovementId::FORWARD || id == MovementId::BACKWARD) && curvature_ != 0.0) {
    const double sign = vx >= 0.0 ? 1.0 : -1.0;
    (void)wz;
    for (const auto & leg : robot_.legs) {
      const double px = sign * (1.0 - curvature_ * leg.origin_mm[1] / 1000.0);
      const double py = sign * curvature_ * leg.origin_mm[0] / 1000.0;
      const double norm = std::hypot(px, py);
      if (norm > kEps) {
        cpg_.directions[leg.index] = {px / norm, py / norm};
        cpg_.scale[leg.index] *= norm;
      }
    }
  }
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
  if (id != movement_ || !first_twist_received_ || std::abs(curvature - curvature_) > 0.05) {
    movement_ = id;
    curvature_ = curvature;
    clear_buffer();
    build_cpg(id, msg->linear.x, msg->linear.y, msg->angular.z);
    // Move smoothly to the standby of this movement before the first gait step.
    Step transition;
    generate_transition_step(transition, cpg_.standby);
    push_step(transition);
    refill_buffer();
    movement_enabled_switch(true);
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
  if (!first_twist_received_ || movement_ == MovementId::STANDBY || active_emote_) {return;}
  if ((now() - last_twist_time_).seconds() > twist_timeout_s_) {
    RCLCPP_WARN(get_logger(), "cmd_vel timeout: entering standby");
    transition_to_standby();
  }
}

void FootTrajectoryGenerator::provide_step(
  const std::shared_ptr<GetStep::Request> req, std::shared_ptr<GetStep::Response> res)
{
  (void)req;
  std::lock_guard<std::mutex> lock(mtx_);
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
  (void)goal;
  return rclcpp_action::CancelResponse::ACCEPT;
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
    auto result = std::make_shared<EmoteAction::Result>();
    result->success = false;
    result->message = "Canceled";
    active_emote_->canceled(result);
    active_emote_.reset();
    movement_ = MovementId::EMOTE;  // Forces transition_to_standby to run.
    transition_to_standby();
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
