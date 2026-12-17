// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#ifndef LSRC_HARDWARE__PCA9685_SYSTEM_HPP_
#define LSRC_HARDWARE__PCA9685_SYSTEM_HPP_

#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "lsrc_hardware/pca9685.hpp"

namespace lsrc_hardware
{

/*
  ros2_control system interface for position servos driven by one or more PCA9685 boards (open loop: the
  state is the last command).

  <hardware> parameters:
    i2c_device        /dev/i2c-1
    pwm_frequency_hz  50
    dry_run           false   (true: no I2C, only logs; to test the configuration on a PC)
  <joint> parameters:
    channel           0-15 (required)
    board_address     0x40 (boards chained on the same bus need different A0-A5 addresses)
    min_pulse_us      500    pulse for joint angle 0 (servo datasheet)
    max_pulse_us      2500   pulse for joint angle range_rad
    range_rad         3.14159  (180 deg servo; 4.71239 for 270 deg)
    offset_rad        0.0    calibration offset added to the command
    inverted          false  true if the servo turns the opposite way to the URDF joint
  The initial position of each joint is the initial_value of its state interface.
*/
class Pca9685SystemHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Servo
  {
    uint8_t board{0x40};
    int channel{0};
    double min_us{500.0};
    double max_us{2500.0};
    double range_rad{M_PI};
    double offset_rad{0.0};
    bool inverted{false};
    double initial{M_PI / 2.0};
  };

  double pulse_us(const Servo & s, double command) const;
  void send(size_t i, double command);

  std::vector<Servo> servos_;
  std::vector<std::string> interfaces_;  // "<joint>/position": the framework owns the state and command values
  std::vector<double> last_sent_;
  std::map<uint8_t, std::unique_ptr<Pca9685>> boards_;
  std::string device_{"/dev/i2c-1"};
  double frequency_hz_{50.0};
  bool dry_run_{false};
  // Commands below this value turn the servo output off (no pulse: the servo goes limp). Disabled by default.
  double release_below_{-std::numeric_limits<double>::infinity()};
  rclcpp::Logger logger_{rclcpp::get_logger("Pca9685SystemHardware")};
};

}  // namespace lsrc_hardware

#endif  // LSRC_HARDWARE__PCA9685_SYSTEM_HPP_
