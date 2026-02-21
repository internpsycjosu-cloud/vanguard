#ifndef PCA9685_H
#define PCA9685_H

#include <cstdint>
#include <string>

class Pca9685 {
 public:
  Pca9685(int bus = 1, uint8_t address = 0x40);
  ~Pca9685();

  bool init();
  bool setFrequencyHz(float freq_hz);
  bool setPulseWidthUs(uint8_t channel, int pulse_width_us);

  std::string lastError() const;

 private:
  int bus_;
  uint8_t address_;
  int fd_;
  float freq_hz_;
  std::string last_error_;

  bool openBus();
  void closeBus();
  bool writeReg(uint8_t reg, uint8_t value);
  bool readReg(uint8_t reg, uint8_t& value);
  bool setPwmRaw(uint8_t channel, uint16_t on, uint16_t off);
};

#endif
