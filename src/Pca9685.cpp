#include "Pca9685.h"

#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

namespace {
constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t PRESCALE = 0xFE;
constexpr uint8_t LED0_ON_L = 0x06;

constexpr uint8_t MODE1_RESTART = 0x80;
constexpr uint8_t MODE1_SLEEP = 0x10;
constexpr uint8_t MODE1_AI = 0x20;

constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2500;
}  // namespace

Pca9685::Pca9685(int bus, uint8_t address)
    : bus_(bus), address_(address), fd_(-1), freq_hz_(50.0f) {}

Pca9685::~Pca9685() {
  closeBus();
}

std::string Pca9685::lastError() const {
  return last_error_;
}

bool Pca9685::openBus() {
  if (fd_ >= 0) {
    return true;
  }

  std::ostringstream dev;
  dev << "/dev/i2c-" << bus_;
  fd_ = ::open(dev.str().c_str(), O_RDWR);
  if (fd_ < 0) {
    last_error_ = "Failed to open " + dev.str() + ": " + std::strerror(errno);
    return false;
  }

  if (ioctl(fd_, I2C_SLAVE, address_) < 0) {
    last_error_ = "Failed to select I2C address: " + std::string(std::strerror(errno));
    closeBus();
    return false;
  }
  return true;
}

void Pca9685::closeBus() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool Pca9685::writeReg(uint8_t reg, uint8_t value) {
  uint8_t buf[2] = {reg, value};
  if (::write(fd_, buf, sizeof(buf)) != static_cast<ssize_t>(sizeof(buf))) {
    last_error_ = "I2C write failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

bool Pca9685::readReg(uint8_t reg, uint8_t& value) {
  if (::write(fd_, &reg, 1) != 1) {
    last_error_ = "I2C register select failed: " + std::string(std::strerror(errno));
    return false;
  }
  if (::read(fd_, &value, 1) != 1) {
    last_error_ = "I2C read failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

bool Pca9685::init() {
  if (!openBus()) {
    return false;
  }

  // Enable auto-increment for multi-register LED writes.
  if (!writeReg(MODE1, MODE1_AI)) {
    return false;
  }
  usleep(1000);
  return setFrequencyHz(freq_hz_);
}

bool Pca9685::setFrequencyHz(float freq_hz) {
  if (freq_hz <= 0.0f) {
    last_error_ = "Invalid frequency";
    return false;
  }
  if (!openBus()) {
    return false;
  }

  freq_hz_ = freq_hz;
  const float prescale_val = (25000000.0f / (4096.0f * freq_hz_)) - 1.0f;
  const uint8_t prescale = static_cast<uint8_t>(std::lround(prescale_val));

  uint8_t old_mode = 0;
  if (!readReg(MODE1, old_mode)) {
    return false;
  }

  const uint8_t sleep_mode = static_cast<uint8_t>((old_mode & ~MODE1_RESTART) | MODE1_SLEEP);
  if (!writeReg(MODE1, sleep_mode)) {
    return false;
  }
  if (!writeReg(PRESCALE, prescale)) {
    return false;
  }
  if (!writeReg(MODE1, static_cast<uint8_t>(old_mode | MODE1_AI))) {
    return false;
  }
  usleep(5000);
  if (!writeReg(MODE1, static_cast<uint8_t>(old_mode | MODE1_AI | MODE1_RESTART))) {
    return false;
  }
  return true;
}

bool Pca9685::setPwmRaw(uint8_t channel, uint16_t on, uint16_t off) {
  if (channel > 15) {
    last_error_ = "Channel out of range";
    return false;
  }
  if (!openBus()) {
    return false;
  }

  const uint8_t reg = static_cast<uint8_t>(LED0_ON_L + 4 * channel);
  uint8_t buf[5] = {
      reg,
      static_cast<uint8_t>(on & 0xFF),
      static_cast<uint8_t>((on >> 8) & 0x0F),
      static_cast<uint8_t>(off & 0xFF),
      static_cast<uint8_t>((off >> 8) & 0x0F)};
  if (::write(fd_, buf, sizeof(buf)) != static_cast<ssize_t>(sizeof(buf))) {
    last_error_ = "I2C PWM write failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

bool Pca9685::setPulseWidthUs(uint8_t channel, int pulse_width_us) {
  pulse_width_us = std::max(SERVO_MIN_US, std::min(SERVO_MAX_US, pulse_width_us));
  const float period_us = 1000000.0f / freq_hz_;
  int counts = static_cast<int>(std::lround((pulse_width_us / period_us) * 4096.0f));
  counts = std::max(0, std::min(4095, counts));
  return setPwmRaw(channel, 0, static_cast<uint16_t>(counts));
}
