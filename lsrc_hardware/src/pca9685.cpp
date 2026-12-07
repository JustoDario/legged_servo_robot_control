// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#include "lsrc_hardware/pca9685.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

extern "C" {
#include <linux/i2c-dev.h>
#include <i2c/smbus.h>
}

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <system_error>

namespace lsrc_hardware
{

namespace
{
constexpr uint8_t MODE1 = 0x00, MODE2 = 0x01, PRESCALE = 0xFE, LED0_ON_L = 0x06;
constexpr uint8_t ALL_LED_ON_L = 0xFA;
constexpr uint8_t RESTART = 0x80, SLEEP = 0x10, ALLCALL = 0x01, OUTDRV = 0x04;
}  // namespace

Pca9685::Pca9685(const std::string & device, uint8_t address)
{
  fd_ = ::open(device.c_str(), O_RDWR);
  if (fd_ < 0) {
    throw std::system_error(errno, std::system_category(), "Cannot open " + device);
  }
  if (::ioctl(fd_, I2C_SLAVE, address) < 0) {
    const int err = errno;
    ::close(fd_);
    throw std::system_error(err, std::system_category(), "Cannot select I2C address");
  }
  all_off();
  write_reg(MODE2, OUTDRV);
  write_reg(MODE1, ALLCALL);
  ::usleep(5000);
  write_reg(MODE1, read_reg(MODE1) & ~SLEEP);
  ::usleep(5000);
}

Pca9685::~Pca9685()
{
  if (fd_ >= 0) {::close(fd_);}
}

void Pca9685::write_reg(uint8_t reg, uint8_t value)
{
  if (i2c_smbus_write_byte_data(fd_, reg, value) < 0) {
    throw std::system_error(errno, std::system_category(), "I2C write failed");
  }
}

uint8_t Pca9685::read_reg(uint8_t reg)
{
  const int v = i2c_smbus_read_byte_data(fd_, reg);
  if (v < 0) {
    throw std::system_error(errno, std::system_category(), "I2C read failed");
  }
  return static_cast<uint8_t>(v);
}

void Pca9685::set_frequency(double hz)
{
  frequency_hz_ = hz;
  const int prescale = static_cast<int>(std::round(25e6 / (4096.0 * hz) - 1.0));
  const uint8_t old = read_reg(MODE1);
  write_reg(MODE1, (old & 0x7F) | SLEEP);
  write_reg(PRESCALE, static_cast<uint8_t>(std::clamp(prescale, 3, 255)));
  write_reg(MODE1, old);
  ::usleep(5000);
  write_reg(MODE1, old | RESTART);
}

void Pca9685::set_pulse_us(int channel, double pulse_us)
{
  const double period_us = 1e6 / frequency_hz_;
  const auto off = static_cast<uint16_t>(std::clamp(std::round(pulse_us / period_us * 4096.0), 0.0, 4095.0));
  const uint8_t base = static_cast<uint8_t>(LED0_ON_L + 4 * channel);
  write_reg(base, 0);
  write_reg(base + 1, 0);
  write_reg(base + 2, off & 0xFF);
  write_reg(base + 3, off >> 8);
}

void Pca9685::all_off()
{
  for (uint8_t r = 0; r < 4; ++r) {write_reg(ALL_LED_ON_L + r, 0);}
}

}  // namespace lsrc_hardware
