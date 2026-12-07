// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Generalised from the PCA9685 hardware interface of the COCO quadruped: joints, channels, boards and pulse
// ranges come from the URDF instead of being hard-coded.

#include "lsrc_hardware/pca9685_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace lsrc_hardware
{

namespace
{
std::string param(const std::unordered_map<std::string, std::string> & p, const std::string & k,
  const std::string & def)
{
  auto it = p.find(k);
  return it == p.end() ? def : it->second;
}

bool to_bool(const std::string & s) {return s == "true" || s == "True" || s == "1";}
}  // namespace

hardware_interface::CallbackReturn Pca9685SystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    device_ = param(info_.hardware_parameters, "i2c_device", device_);
    frequency_hz_ = std::stod(param(info_.hardware_parameters, "pwm_frequency_hz", "50"));
    dry_run_ = to_bool(param(info_.hardware_parameters, "dry_run", "false"));

    for (const auto & joint : info_.joints) {
      if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
      {
        RCLCPP_FATAL(logger_, "Joint '%s' needs exactly one 'position' command interface", joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      const auto & p = joint.parameters;
      if (p.find("channel") == p.end()) {
        RCLCPP_FATAL(logger_, "Joint '%s' has no 'channel' parameter", joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      Servo s;
      s.channel = std::stoi(p.at("channel"));
      s.board = static_cast<uint8_t>(std::stoi(param(p, "board_address", "0x40"), nullptr, 0));
      s.min_us = std::stod(param(p, "min_pulse_us", "500"));
      s.max_us = std::stod(param(p, "max_pulse_us", "2500"));
      s.range_rad = std::stod(param(p, "range_rad", std::to_string(M_PI)));
      s.offset_rad = std::stod(param(p, "offset_rad", "0.0"));
      s.inverted = to_bool(param(p, "inverted", "false"));
      for (const auto & si : joint.state_interfaces) {
        if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
          s.initial = std::stod(si.initial_value);
        }
      }
      if (s.channel < 0 || s.channel > 15 || s.max_us <= s.min_us || s.range_rad <= 0.0) {
        RCLCPP_FATAL(logger_, "Joint '%s': invalid channel or pulse range", joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      for (size_t k = 0; k < servos_.size(); ++k) {
        if (servos_[k].board == s.board && servos_[k].channel == s.channel) {
          RCLCPP_FATAL(logger_, "Joints '%s' and '%s' use the same board and channel",
            info_.joints[k].name.c_str(), joint.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
      servos_.push_back(s);
      RCLCPP_INFO(logger_, "%s -> board 0x%02X channel %d, %.0f-%.0f us over %.3f rad%s", joint.name.c_str(),
        s.board, s.channel, s.min_us, s.max_us, s.range_rad, s.inverted ? ", inverted" : "");
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Invalid parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  commands_.assign(servos_.size(), std::numeric_limits<double>::quiet_NaN());
  last_sent_.assign(servos_.size(), std::numeric_limits<double>::quiet_NaN());
  states_.resize(servos_.size());
  for (size_t i = 0; i < servos_.size(); ++i) {states_[i] = servos_[i].initial;}
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Pca9685SystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &states_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> Pca9685SystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &commands_[i]);
  }
  return out;
}

// Opens the boards and moves every servo to its initial position.
hardware_interface::CallbackReturn Pca9685SystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  if (!dry_run_) {
    try {
      for (const auto & s : servos_) {
        if (boards_.count(s.board) == 0) {
          auto board = std::make_unique<Pca9685>(device_, s.board);
          board->set_frequency(frequency_hz_);
          boards_[s.board] = std::move(board);
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_FATAL(logger_, "PCA9685 on %s: %s", device_.c_str(), e.what());
      boards_.clear();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (size_t i = 0; i < servos_.size(); ++i) {
    commands_[i] = servos_[i].initial;
    send(i, commands_[i]);
  }
  RCLCPP_INFO(logger_, "Activated: %zu servos on %zu board(s)%s", servos_.size(),
    dry_run_ ? 0 : boards_.size(), dry_run_ ? " (dry run)" : "");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// Servos keep their last position (no sudden movement); the boards are closed.
hardware_interface::CallbackReturn Pca9685SystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  boards_.clear();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type Pca9685SystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Pca9685SystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  try {
    for (size_t i = 0; i < servos_.size(); ++i) {
      if (std::isnan(commands_[i])) {continue;}
      states_[i] = commands_[i];
      if (commands_[i] != last_sent_[i]) {send(i, commands_[i]);}
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "I2C write failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

// joint angle -> servo angle (offset, direction) -> pulse width
double Pca9685SystemHardware::pulse_us(const Servo & s, double command) const
{
  double a = command + s.offset_rad;
  if (s.inverted) {a = s.range_rad - a;}
  a = std::clamp(a, 0.0, s.range_rad);
  return s.min_us + a / s.range_rad * (s.max_us - s.min_us);
}

void Pca9685SystemHardware::send(size_t i, double command)
{
  const double us = pulse_us(servos_[i], command);
  last_sent_[i] = command;
  if (dry_run_) {
    RCLCPP_DEBUG(logger_, "%s: %.3f rad -> %.0f us", info_.joints[i].name.c_str(), command, us);
    return;
  }
  boards_.at(servos_[i].board)->set_pulse_us(servos_[i].channel, us);
}

}  // namespace lsrc_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(lsrc_hardware::Pca9685SystemHardware, hardware_interface::SystemInterface)
