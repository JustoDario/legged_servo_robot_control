// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// Minimal PCA9685 driver over Linux I2C (i2c-dev + libi2c), based on the driver of the COCO quadruped.

#ifndef LSRC_HARDWARE__PCA9685_HPP_
#define LSRC_HARDWARE__PCA9685_HPP_

#include <cstdint>
#include <string>

namespace lsrc_hardware
{

class Pca9685
{
public:
  // Opens `device` (e.g. /dev/i2c-1) and wakes up the board at `address` (0x40 + A0..A5 jumpers).
  // Throws std::system_error on failure.
  Pca9685(const std::string & device, uint8_t address);
  ~Pca9685();
  Pca9685(const Pca9685 &) = delete;
  Pca9685 & operator=(const Pca9685 &) = delete;

  void set_frequency(double hz);
  // Pulse width of one channel (0-15) in microseconds. 0 turns the output off.
  void set_pulse_us(int channel, double pulse_us);
  void all_off();

private:
  void write_reg(uint8_t reg, uint8_t value);
  uint8_t read_reg(uint8_t reg);

  int fd_{-1};
  double frequency_hz_{50.0};
};

}  // namespace lsrc_hardware

#endif  // LSRC_HARDWARE__PCA9685_HPP_
