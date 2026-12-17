// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Based on the cpg_params_tester of the COCO quadruped: the robot keeps doing the movement being tuned and every
// change of its gait parameters is applied at the next step, so its effect can be seen on the real robot.

#include "lsrc_mov_control/gait_tuner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace lsrc_mov_control
{

using std::placeholders::_1;
using std::placeholders::_2;
using namespace std::chrono_literals;

GaitTuner::GaitTuner(const rclcpp::NodeOptions & options)
: Node("gait_tuner", options)
{
  robot_ = load_robot_config(*this);
  const size_t n = robot_.n_legs();
  phases_ = declare_parameter<std::vector<double>>("gait_phases", std::vector<double>{});
  if (phases_.empty()) {
    phases_ = default_phases(robot_.configuration, n);
  } else if (phases_.size() != n) {
    throw std::runtime_error("gait_phases must have one value per leg");
  }
  movements_ = declare_movement_params(*this, n);
  for (const auto & [name, ids] : movement_names()) {
    if (ids.size() == 1 && movements_.at(ids.front()).enabled) {ids_[name] = ids.front();}
  }
  standby_.resize(n * 3);
  for (const auto & leg : robot_.legs) {
    for (size_t k = 0; k < 3; ++k) {standby_[leg.index * 3 + k] = leg.standby_mm[k];}
  }

  step_resolution_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("step_points_per_step", 10)));
  standby_step_s_ = declare_parameter("standby_step_s", 0.5);
  transition_step_s_ = declare_parameter("tuner.transition_step_s", transition_step_s_);
  command_timeout_s_ = declare_parameter("tuner.command_timeout_s", command_timeout_s_);
  max_offset_mm_ = declare_parameter("tuner.max_standby_offset_mm", max_offset_mm_);
  // The same frequency cap as the FTG (speed.max_frequency_hz).
  max_frequency_hz_ = declare_parameter("speed.max_frequency_hz", max_frequency_hz_);
  output_file_ = declare_parameter<std::string>("tuner.output_file", "");
  output_header_ = declare_parameter<std::string>("tuner.output_header", "");

  param_cb_ = add_on_set_parameters_callback(std::bind(&GaitTuner::on_set_parameters, this, _1));

  command_sub_ = create_subscription<std_msgs::msg::String>(
    "gait_tuner/command", 10, std::bind(&GaitTuner::on_command, this, _1));
  state_pub_ = create_publisher<std_msgs::msg::String>("gait_tuner/state", 10);
  movement_enabled_pub_ = create_publisher<std_msgs::msg::Bool>(
    declare_parameter<std::string>("movement_enabled_topic", "movement_enabled"),
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
  get_step_srv_ = create_service<GetStep>(
    declare_parameter<std::string>("ftg_get_step_service", "ftg/get_step"),
    std::bind(&GaitTuner::provide_step, this, _1, _2));
  save_srv_ = create_service<Trigger>("gait_tuner/save", std::bind(&GaitTuner::save, this, _1, _2));
  state_timer_ = create_wall_timer(250ms, std::bind(&GaitTuner::publish_state, this));

  last_command_time_ = now();
  std_msgs::msg::Bool enabled;
  enabled.data = true;
  movement_enabled_pub_->publish(enabled);

  std::string names;
  for (const auto & m : ids_) {names += m.first + " ";}
  RCLCPP_INFO(get_logger(), "Gait tuner ready: %zu legs, movements: %s, output: %s", n, names.c_str(),
    output_file_.empty() ? "(none, only the save response)" : output_file_.c_str());
}

// ---------------- Parameters ----------------

// Only `movement.<name>.*` change while tuning. Each change is checked against safe ranges and applied at the
// next step.
rcl_interfaces::msg::SetParametersResult GaitTuner::on_set_parameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(mtx_);
  auto updated = movements_;
  const size_t n = robot_.n_legs();
  auto fail = [&](const std::string & reason) {
      result.successful = false;
      result.reason = reason;
      return result;
    };

  for (const auto & p : params) {
    const std::string & full = p.get_name();
    if (full.rfind("movement.", 0) != 0) {continue;}
    const auto dot = full.find('.', 9);
    if (dot == std::string::npos) {continue;}
    const std::string name = full.substr(9, dot - 9), field = full.substr(dot + 1);
    const auto it = std::find_if(movement_names().begin(), movement_names().end(),
        [&](const auto & m) {return m.first == name;});
    if (it == movement_names().end()) {return fail("unknown movement '" + name + "'");}
    MovementParams m = updated.at(it->second.front());
    try {
      if (field == "duty_factor") {
        m.duty_factor = p.as_double();
        if (m.duty_factor < 0.1 || m.duty_factor > 0.95) {return fail("duty_factor must be in [0.1, 0.95]");}
      } else if (field == "frequency_hz") {
        m.frequency_hz = p.as_double();
        if (m.frequency_hz < 0.05 || m.frequency_hz > max_frequency_hz_) {
          std::ostringstream os;
          os << "frequency_hz must be in [0.05, " << max_frequency_hz_ << "] (speed.max_frequency_hz)";
          return fail(os.str());
        }
      } else if (field == "step_length_mm") {
        m.step_length_mm = p.as_double();
        if (m.step_length_mm < 0.0 || m.step_length_mm > 150.0) {return fail("step_length_mm must be in [0, 150]");}
      } else if (field == "step_height_mm") {
        m.step_height_mm = p.as_double();
        if (m.step_height_mm < 0.0 || m.step_height_mm > 80.0) {return fail("step_height_mm must be in [0, 80]");}
      } else if (field == "step_out_mm") {
        m.step_out_mm = p.as_double();
        if (std::abs(m.step_out_mm) > 60.0) {return fail("step_out_mm must be in [-60, 60]");}
      } else if (field == "leg_step_scale") {
        m.leg_step_scale = p.as_double_array();
        for (double v : m.leg_step_scale) {
          if (v < 0.3 || v > 1.7) {return fail("leg_step_scale values must be in [0.3, 1.7]");}
        }
      } else if (field == "standby_mm") {
        m.standby_mm = p.as_double_array();
        if (m.standby_mm.size() == n * 3) {
          for (size_t k = 0; k < n * 3; ++k) {
            if (std::abs(m.standby_mm[k] - standby_[k]) > max_offset_mm_) {
              std::ostringstream os;
              os << "standby_mm must stay within " << max_offset_mm_ << " mm of the leg standby (tuner.max_standby_offset_mm)";
              return fail(os.str());
            }
          }
        }
      } else {
        continue;
      }
      validate_movement(m, n, full.substr(0, dot + 1));
    } catch (const std::exception & e) {
      return fail(e.what());
    }
    for (auto id : it->second) {
      const bool enabled = updated.at(id).enabled;
      updated[id] = m;
      updated[id].enabled = enabled;
    }
  }
  movements_ = updated;
  return result;
}

// ---------------- Command ----------------

void GaitTuner::on_command(const std_msgs::msg::String::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (msg->data == "standby" || msg->data == "stop") {
    commanded_ = MovementId::STANDBY;
  } else {
    const auto it = ids_.find(msg->data);
    if (it == ids_.end()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Unknown or disabled movement '%s': standby",
        msg->data.c_str());
      commanded_ = MovementId::STANDBY;
    } else {
      commanded_ = it->second;
    }
  }
  last_command_time_ = now();
}

void GaitTuner::publish_state()
{
  std_msgs::msg::String msg;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    std::ostringstream os;
    os << "active=" << movement_name(active_) << " commanded=" << movement_name(commanded_)
       << " steps=" << steps_walked_;
    msg.data = os.str();
  }
  state_pub_->publish(msg);
}

// ---------------- Steps ----------------

void GaitTuner::set_time(StepPoint & point, double t_s)
{
  point.time_from_start.sec = static_cast<int32_t>(std::floor(t_s));
  point.time_from_start.nanosec = static_cast<uint32_t>((t_s - std::floor(t_s)) * 1e9);
}

// Smooth (cosine) move from the last positions to `target`. Does not advance the gait phase.
void GaitTuner::transition_step(Step & step, const std::vector<double> & target, double duration_s) const
{
  step.points.clear();
  step.no_movement = true;
  const double dt = duration_s / static_cast<double>(step_resolution_);
  for (size_t i = 0; i < step_resolution_; ++i) {
    const double u = static_cast<double>(i + 1) / static_cast<double>(step_resolution_);
    const double s = 0.5 * (1.0 - std::cos(M_PI * u));
    StepPoint point;
    point.positions.resize(target.size());
    for (size_t k = 0; k < target.size(); ++k) {
      const double start = last_positions_.size() == target.size() ? last_positions_[k] : target[k];
      point.positions[k] = static_cast<float>(start + s * (target[k] - start));
    }
    set_time(point, dt * static_cast<double>(i + 1));
    step.points.push_back(point);
  }
}

// Half a gait cycle from the current phase, with the parameters of this moment.
void GaitTuner::gait_step(const Cpg & cpg, Step & step)
{
  step.points.clear();
  step.no_movement = false;
  const double phase_inc = M_PI / static_cast<double>(step_resolution_);
  const double dt = 1.0 / (2.0 * cpg.params.frequency_hz) / static_cast<double>(step_resolution_);
  for (size_t i = 0; i < step_resolution_; ++i) {
    phase_ = std::fmod(phase_ + phase_inc, 2.0 * M_PI);
    StepPoint point;
    const auto pos = gait_positions(cpg, phase_);
    point.positions.assign(pos.begin(), pos.end());
    set_time(point, dt * static_cast<double>(i + 1));
    step.points.push_back(point);
  }
}

void GaitTuner::provide_step(const std::shared_ptr<GetStep::Request> req, std::shared_ptr<GetStep::Response> res)
{
  std::lock_guard<std::mutex> lock(mtx_);
  const size_t n = robot_.n_legs() * 3;
  if (commanded_ != MovementId::STANDBY && (now() - last_command_time_).seconds() > command_timeout_s_) {
    RCLCPP_WARN(get_logger(), "No command for %.1f s: standby", command_timeout_s_);
    commanded_ = MovementId::STANDBY;
  }
  if (last_positions_.size() != n) {
    if (req->current_leg_positions.size() == n) {
      last_positions_.assign(req->current_leg_positions.begin(), req->current_leg_positions.end());
    } else {
      last_positions_ = standby_;
    }
  }
  if (commanded_ != active_) {
    RCLCPP_INFO(get_logger(), "%s -> %s", movement_name(active_).c_str(), movement_name(commanded_).c_str());
    active_ = commanded_;
    phase_ = 0.0;
    steps_walked_ = 0;
  }

  Step step;
  if (active_ == MovementId::STANDBY) {
    transition_step(step, standby_, standby_step_s_);
  } else {
    const Cpg cpg = make_cpg(robot_, movements_.at(active_), phases_, active_, 0.0, 0.0, 0.0, standby_, 0.0);
    // A new standby or step length moves the foot path: go there smoothly before walking on.
    const auto start = gait_positions(cpg, phase_);
    double jump = 0.0;
    for (size_t k = 0; k < n; ++k) {jump = std::max(jump, std::abs(start[k] - last_positions_[k]));}
    if (jump > 1.0) {
      transition_step(step, start, transition_step_s_);
    } else {
      gait_step(cpg, step);
      ++steps_walked_;
    }
  }
  const auto & last = step.points.back().positions;
  last_positions_.assign(last.begin(), last.end());
  step.body_height = 0.0f;
  step.header.stamp = now();
  res->step = step;
  res->movement_id = static_cast<uint8_t>(active_);
  res->available = true;
}

// ---------------- Save ----------------

std::string GaitTuner::to_yaml() const
{
  std::ostringstream os;
  os << std::fixed;
  const std::time_t t = std::time(nullptr);
  if (!output_header_.empty()) {
    std::istringstream lines(output_header_);
    std::string line;
    while (std::getline(lines, line)) {os << "# " << line << "\n";}
  }
  os << "# Saved by lsrc_mov_control/gait_tuner on " << std::put_time(std::localtime(&t), "%Y-%m-%d %H:%M:%S")
     << ".\n/**:\n  ros__parameters:\n    movement:\n";
  auto list = [&os](const std::vector<double> & v, int precision) {
      os << "[" << std::setprecision(precision);
      for (size_t i = 0; i < v.size(); ++i) {os << (i ? ", " : "") << v[i];}
      os << "]";
    };
  for (const auto & [name, ids] : movement_names()) {
    const auto & m = movements_.at(ids.front());
    if (!m.enabled) {continue;}
    os << "      " << name << ":\n" << std::setprecision(3)
       << "        duty_factor: " << m.duty_factor << "\n"
       << "        frequency_hz: " << m.frequency_hz << "\n" << std::setprecision(1)
       << "        step_length_mm: " << m.step_length_mm << "\n"
       << "        step_height_mm: " << m.step_height_mm << "\n"
       << "        step_out_mm: " << m.step_out_mm << "\n";
    if (!m.standby_mm.empty()) {os << "        standby_mm: "; list(m.standby_mm, 1); os << "\n";}
    if (!m.leg_step_scale.empty()) {os << "        leg_step_scale: "; list(m.leg_step_scale, 3); os << "\n";}
  }
  return os.str();
}

void GaitTuner::save(const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> res)
{
  (void)req;
  std::string yaml;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    yaml = to_yaml();
  }
  res->message = yaml;
  res->success = true;
  if (output_file_.empty()) {return;}
  std::ofstream f(output_file_);
  f << yaml;
  f.close();
  if (!f) {
    res->success = false;
    res->message = "Could not write " + output_file_;
    RCLCPP_ERROR(get_logger(), "%s", res->message.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "Gait saved to %s", output_file_.c_str());
}

}  // namespace lsrc_mov_control
