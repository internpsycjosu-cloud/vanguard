#ifndef COMPAT_H
#define COMPAT_H

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <thread>

inline unsigned long millis() {
  static const auto start = std::chrono::steady_clock::now();
  const auto now = std::chrono::steady_clock::now();
  return static_cast<unsigned long>(
      std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count());
}

inline void delay(unsigned long ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

inline void yield() {
  std::this_thread::yield();
}

template <typename T>
inline T constrain(T value, T low, T high) {
  return std::min(std::max(value, low), high);
}

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

#endif
