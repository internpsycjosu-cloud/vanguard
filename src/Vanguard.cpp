#include "Vanguard.h"

#include "Compat.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
constexpr int kUpdatePeriodMs = 20;
constexpr float kReachEpsilon = 0.5f;
constexpr int kMaxWaitLoops = 5000;

float clampUnit(float value) {
  return std::max(-1.0f, std::min(1.0f, value));
}

unsigned int toStepCount(float steps) {
  return static_cast<unsigned int>(std::max(1.0f, std::round(steps)));
}

bool approxEqual(float a, float b, float eps = kReachEpsilon) {
  return std::fabs(a - b) < eps;
}
}  // namespace

Vanguard::Vanguard()
    : pca(1, 0x40),
      _init_time(0),
      _final_time(0),
      _partial_time(0),
      z_default(-60.0f),
      z_up(-30.0f),
      z_boot(kZAbsolute),
      x_default(70.0f),
      x_offset(0.0f),
      y_start(0.0f),
      y_step(40.0f),
      y_default(62.0f),
      spot_turn_speed(4.0f),
      leg_move_speed(8.0f),
      body_move_speed(3.0f),
      stand_seat_speed(1.0f),
      move_speed(1.0f),
      speed_multiple(1.0f),
      turn_x1(0.0f),
      turn_y1(0.0f),
      turn_x0(0.0f),
      turn_y0(0.0f),
      rest_counter(0) {
  const int default_board_pins[kServoCount] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
  for (int i = 0; i < kServoCount; ++i) {
    board_pins[i] = default_board_pins[i];
    trim[i] = 0;
    reverse[i] = false;
    _increment[i] = 0.0f;
    _servo_position[i] = 90.0f;
  }

  for (int leg = 0; leg < kLegCount; ++leg) {
    for (int axis = 0; axis < kJointCount; ++axis) {
      site_now[leg][axis] = 0.0f;
      site_expect[leg][axis] = 0.0f;
      temp_speed[leg][axis] = 0.0f;
    }
  }

  updateTurnGeometry();
}

int Vanguard::servoIndex(int leg, int joint) const {
  return leg * kJointCount + joint;
}

void Vanguard::updateTurnGeometry() {
  const float temp_a =
      std::sqrt(std::pow(2.0f * x_default + kLengthSide, 2.0f) + std::pow(y_step, 2.0f));
  const float temp_b = 2.0f * (y_start + y_step) + kLengthSide;
  const float temp_c = std::sqrt(std::pow(2.0f * x_default + kLengthSide, 2.0f) +
                                 std::pow(2.0f * y_start + y_step + kLengthSide, 2.0f));

  const float denom = 2.0f * temp_a * temp_b;
  float alpha_cos = 1.0f;
  if (denom > 1e-6f) {
    alpha_cos = (std::pow(temp_a, 2.0f) + std::pow(temp_b, 2.0f) - std::pow(temp_c, 2.0f)) / denom;
  }
  const float temp_alpha = std::acos(clampUnit(alpha_cos));

  turn_x1 = (temp_a - kLengthSide) / 2.0f;
  turn_y1 = y_start + y_step / 2.0f;
  turn_x0 = turn_x1 - temp_b * std::cos(temp_alpha);
  turn_y0 = temp_b * std::sin(temp_alpha) - turn_y1 - kLengthSide;
}

void Vanguard::setSpeedsForPeriod(float period_ms) {
  period_ms = constrain(period_ms, 180.0f, 2000.0f);
  float scale = 520.0f / period_ms;
  scale = constrain(scale, 0.4f, 3.0f);

  spot_turn_speed = 4.0f * scale;
  leg_move_speed = 8.0f * scale;
  body_move_speed = 3.0f * scale;
  stand_seat_speed = 1.0f * scale;
}

void Vanguard::init() {
  if (!pca.init()) {
    std::fprintf(stderr, "PCA9685 init failed: %s\n", pca.lastError().c_str());
  }
  if (!pca.setFrequencyHz(50.0f)) {
    std::fprintf(stderr, "PCA9685 setFrequencyHz failed: %s\n", pca.lastError().c_str());
  }

  move_speed = stand_seat_speed;

  setSite(0, x_default - x_offset, y_start + y_step, z_boot);
  setSite(1, x_default - x_offset, y_start + y_step, z_boot);
  setSite(2, x_default + x_offset, y_start, z_boot);
  setSite(3, x_default + x_offset, y_start, z_boot);

  for (int leg = 0; leg < kLegCount; ++leg) {
    for (int axis = 0; axis < kJointCount; ++axis) {
      site_now[leg][axis] = site_expect[leg][axis];
    }
  }

  servoServiceStep();
  delay(150);
  home();
}

void Vanguard::cartesianToPolar(float& alpha, float& beta, float& gamma, float x, float y, float z) const {
  const float w = (x >= 0.0f ? 1.0f : -1.0f) * std::sqrt(x * x + y * y);
  const float v = w - kLengthC;
  float distance = std::sqrt(v * v + z * z);
  if (distance < 1e-6f) {
    distance = 1e-6f;
  }

  const float alpha_term =
      (kLengthA * kLengthA - kLengthB * kLengthB + v * v + z * z) / (2.0f * kLengthA * distance);
  const float beta_term =
      (kLengthA * kLengthA + kLengthB * kLengthB - v * v - z * z) / (2.0f * kLengthA * kLengthB);

  alpha = std::atan2(z, v) + std::acos(clampUnit(alpha_term));
  beta = std::acos(clampUnit(beta_term));
  gamma = (w >= 0.0f) ? std::atan2(y, x) : std::atan2(-y, -x);

  alpha = alpha / kPi * 180.0f;
  beta = beta / kPi * 180.0f;
  gamma = gamma / kPi * 180.0f;
}

void Vanguard::polarToServo(int leg, float alpha, float beta, float gamma) {
  if (leg == 0) {
    alpha = 90.0f - alpha;
    gamma += 90.0f;
  } else if (leg == 1) {
    alpha += 90.0f;
    beta = 180.0f - beta;
    gamma = 90.0f - gamma;
  } else if (leg == 2) {
    alpha += 90.0f;
    beta = 180.0f - beta;
    gamma = 90.0f - gamma;
  } else if (leg == 3) {
    alpha = 90.0f - alpha;
    gamma += 90.0f;
  }

  setServo(servoIndex(leg, 0), alpha);
  setServo(servoIndex(leg, 1), beta);
  setServo(servoIndex(leg, 2), gamma);
}

void Vanguard::servoServiceStep() {
  for (int leg = 0; leg < kLegCount; ++leg) {
    for (int axis = 0; axis < kJointCount; ++axis) {
      const float delta = site_expect[leg][axis] - site_now[leg][axis];
      const float step = temp_speed[leg][axis];
      if (std::fabs(step) < 1e-6f || std::fabs(delta) <= std::fabs(step)) {
        site_now[leg][axis] = site_expect[leg][axis];
      } else {
        site_now[leg][axis] += step;
      }
    }

    float alpha = 0.0f;
    float beta = 0.0f;
    float gamma = 0.0f;
    cartesianToPolar(alpha, beta, gamma, site_now[leg][0], site_now[leg][1], site_now[leg][2]);
    polarToServo(leg, alpha, beta, gamma);
  }

  ++rest_counter;
}

void Vanguard::setSite(int leg, float x, float y, float z) {
  if (leg < 0 || leg >= kLegCount) {
    return;
  }

  float length_x = 0.0f;
  float length_y = 0.0f;
  float length_z = 0.0f;

  if (x != kKeep) {
    length_x = x - site_now[leg][0];
  }
  if (y != kKeep) {
    length_y = y - site_now[leg][1];
  }
  if (z != kKeep) {
    length_z = z - site_now[leg][2];
  }

  const float length = std::sqrt(length_x * length_x + length_y * length_y + length_z * length_z);
  if (length < 1e-6f) {
    temp_speed[leg][0] = 0.0f;
    temp_speed[leg][1] = 0.0f;
    temp_speed[leg][2] = 0.0f;
  } else {
    temp_speed[leg][0] = length_x / length * move_speed * speed_multiple;
    temp_speed[leg][1] = length_y / length * move_speed * speed_multiple;
    temp_speed[leg][2] = length_z / length * move_speed * speed_multiple;
  }

  if (x != kKeep) {
    site_expect[leg][0] = x;
  }
  if (y != kKeep) {
    site_expect[leg][1] = y;
  }
  if (z != kKeep) {
    site_expect[leg][2] = z;
  }
}

void Vanguard::waitReach(int leg) {
  if (leg < 0 || leg >= kLegCount) {
    return;
  }

  int loops = 0;
  while (true) {
    if (approxEqual(site_now[leg][0], site_expect[leg][0]) &&
        approxEqual(site_now[leg][1], site_expect[leg][1]) &&
        approxEqual(site_now[leg][2], site_expect[leg][2])) {
      break;
    }

    servoServiceStep();
    delay(kUpdatePeriodMs);

    ++loops;
    if (loops > kMaxWaitLoops) {
      std::fprintf(stderr, "waitReach timeout on leg %d\n", leg);
      break;
    }
  }
}

void Vanguard::waitAllReach() {
  for (int leg = 0; leg < kLegCount; ++leg) {
    waitReach(leg);
  }
}

void Vanguard::stepForward(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (approxEqual(site_now[2][1], y_start)) {
      setSite(2, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(2, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(2, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      waitAllReach();

      move_speed = body_move_speed;
      setSite(0, x_default + x_offset, y_start, z_default);
      setSite(1, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      setSite(2, x_default - x_offset, y_start + y_step, z_default);
      setSite(3, x_default - x_offset, y_start + y_step, z_default);
      waitAllReach();

      move_speed = leg_move_speed;
      setSite(1, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(1, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(1, x_default + x_offset, y_start, z_default);
      waitAllReach();
    } else {
      setSite(0, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(0, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(0, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      waitAllReach();

      move_speed = body_move_speed;
      setSite(0, x_default - x_offset, y_start + y_step, z_default);
      setSite(1, x_default - x_offset, y_start + y_step, z_default);
      setSite(2, x_default + x_offset, y_start, z_default);
      setSite(3, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      waitAllReach();

      move_speed = leg_move_speed;
      setSite(3, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(3, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(3, x_default + x_offset, y_start, z_default);
      waitAllReach();
    }
  }
}

void Vanguard::stepBack(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (approxEqual(site_now[3][1], y_start)) {
      setSite(3, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(3, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(3, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      waitAllReach();

      move_speed = body_move_speed;
      setSite(0, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      setSite(1, x_default + x_offset, y_start, z_default);
      setSite(2, x_default - x_offset, y_start + y_step, z_default);
      setSite(3, x_default - x_offset, y_start + y_step, z_default);
      waitAllReach();

      move_speed = leg_move_speed;
      setSite(0, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(0, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(0, x_default + x_offset, y_start, z_default);
      waitAllReach();
    } else {
      setSite(1, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(1, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(1, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      waitAllReach();

      move_speed = body_move_speed;
      setSite(0, x_default - x_offset, y_start + y_step, z_default);
      setSite(1, x_default - x_offset, y_start + y_step, z_default);
      setSite(2, x_default + x_offset, y_start + 2.0f * y_step, z_default);
      setSite(3, x_default + x_offset, y_start, z_default);
      waitAllReach();

      move_speed = leg_move_speed;
      setSite(2, x_default + x_offset, y_start + 2.0f * y_step, z_up);
      waitAllReach();
      setSite(2, x_default + x_offset, y_start, z_up);
      waitAllReach();
      setSite(2, x_default + x_offset, y_start, z_default);
      waitAllReach();
    }
  }
}

void Vanguard::turnLeft(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (approxEqual(site_now[3][1], y_start)) {
      setSite(3, x_default + x_offset, y_start, z_up);
      waitAllReach();

      setSite(0, turn_x1 - x_offset, turn_y1, z_default);
      setSite(1, turn_x0 - x_offset, turn_y0, z_default);
      setSite(2, turn_x1 + x_offset, turn_y1, z_default);
      setSite(3, turn_x0 + x_offset, turn_y0, z_up);
      waitAllReach();

      setSite(3, turn_x0 + x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(0, turn_x1 + x_offset, turn_y1, z_default);
      setSite(1, turn_x0 + x_offset, turn_y0, z_default);
      setSite(2, turn_x1 - x_offset, turn_y1, z_default);
      setSite(3, turn_x0 - x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(1, turn_x0 + x_offset, turn_y0, z_up);
      waitAllReach();

      setSite(0, x_default + x_offset, y_start, z_default);
      setSite(1, x_default + x_offset, y_start, z_up);
      setSite(2, x_default - x_offset, y_start + y_step, z_default);
      setSite(3, x_default - x_offset, y_start + y_step, z_default);
      waitAllReach();

      setSite(1, x_default + x_offset, y_start, z_default);
      waitAllReach();
    } else {
      setSite(0, x_default + x_offset, y_start, z_up);
      waitAllReach();

      setSite(0, turn_x0 + x_offset, turn_y0, z_up);
      setSite(1, turn_x1 + x_offset, turn_y1, z_default);
      setSite(2, turn_x0 - x_offset, turn_y0, z_default);
      setSite(3, turn_x1 - x_offset, turn_y1, z_default);
      waitAllReach();

      setSite(0, turn_x0 + x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(0, turn_x0 - x_offset, turn_y0, z_default);
      setSite(1, turn_x1 - x_offset, turn_y1, z_default);
      setSite(2, turn_x0 + x_offset, turn_y0, z_default);
      setSite(3, turn_x1 + x_offset, turn_y1, z_default);
      waitAllReach();

      setSite(2, turn_x0 + x_offset, turn_y0, z_up);
      waitAllReach();

      setSite(0, x_default - x_offset, y_start + y_step, z_default);
      setSite(1, x_default - x_offset, y_start + y_step, z_default);
      setSite(2, x_default + x_offset, y_start, z_up);
      setSite(3, x_default + x_offset, y_start, z_default);
      waitAllReach();

      setSite(2, x_default + x_offset, y_start, z_default);
      waitAllReach();
    }
  }
}

void Vanguard::turnRight(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (approxEqual(site_now[2][1], y_start)) {
      setSite(2, x_default + x_offset, y_start, z_up);
      waitAllReach();

      setSite(0, turn_x0 - x_offset, turn_y0, z_default);
      setSite(1, turn_x1 - x_offset, turn_y1, z_default);
      setSite(2, turn_x0 + x_offset, turn_y0, z_up);
      setSite(3, turn_x1 + x_offset, turn_y1, z_default);
      waitAllReach();

      setSite(2, turn_x0 + x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(0, turn_x0 + x_offset, turn_y0, z_default);
      setSite(1, turn_x1 + x_offset, turn_y1, z_default);
      setSite(2, turn_x0 - x_offset, turn_y0, z_default);
      setSite(3, turn_x1 - x_offset, turn_y1, z_default);
      waitAllReach();

      setSite(0, turn_x0 + x_offset, turn_y0, z_up);
      waitAllReach();

      setSite(0, x_default + x_offset, y_start, z_up);
      setSite(1, x_default + x_offset, y_start, z_default);
      setSite(2, x_default - x_offset, y_start + y_step, z_default);
      setSite(3, x_default - x_offset, y_start + y_step, z_default);
      waitAllReach();

      setSite(0, x_default + x_offset, y_start, z_default);
      waitAllReach();
    } else {
      setSite(1, x_default + x_offset, y_start, z_up);
      waitAllReach();

      setSite(0, turn_x1 + x_offset, turn_y1, z_default);
      setSite(1, turn_x0 + x_offset, turn_y0, z_up);
      setSite(2, turn_x1 - x_offset, turn_y1, z_default);
      setSite(3, turn_x0 - x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(1, turn_x0 + x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(0, turn_x1 - x_offset, turn_y1, z_default);
      setSite(1, turn_x0 - x_offset, turn_y0, z_default);
      setSite(2, turn_x1 + x_offset, turn_y1, z_default);
      setSite(3, turn_x0 + x_offset, turn_y0, z_default);
      waitAllReach();

      setSite(3, turn_x0 + x_offset, turn_y0, z_up);
      waitAllReach();

      setSite(0, x_default - x_offset, y_start + y_step, z_default);
      setSite(1, x_default - x_offset, y_start + y_step, z_default);
      setSite(2, x_default + x_offset, y_start, z_default);
      setSite(3, x_default + x_offset, y_start, z_up);
      waitAllReach();

      setSite(3, x_default + x_offset, y_start, z_default);
      waitAllReach();
    }
  }
}

void Vanguard::bodyShift(float delta) {
  setSite(0, site_now[0][0] + delta, kKeep, kKeep);
  setSite(1, site_now[1][0] + delta, kKeep, kKeep);
  setSite(2, site_now[2][0] - delta, kKeep, kKeep);
  setSite(3, site_now[3][0] - delta, kKeep, kKeep);
  waitAllReach();
}

void Vanguard::bodyRight(float steps, float T) {
  (void)T;
  move_speed = body_move_speed;
  bodyShift(-std::max(8.0f, steps));
}

void Vanguard::bodyLeft(float steps, float T) {
  (void)T;
  move_speed = body_move_speed;
  bodyShift(std::max(8.0f, steps));
}

void Vanguard::adjustHeight(int heightPercentage) {
  heightPercentage = constrain(heightPercentage, 0, 100);
  z_default = static_cast<float>(map(heightPercentage, 0, 100, -85, -45));

  move_speed = stand_seat_speed;
  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, z_default);
  }
  waitAllReach();
  updateTurnGeometry();
}

void Vanguard::jump() {
  const float crouch = z_default - 25.0f;
  move_speed = leg_move_speed;

  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, crouch);
  }
  waitAllReach();

  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, z_up);
  }
  waitAllReach();

  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, z_default);
  }
  waitAllReach();
}

void Vanguard::wheelmode() {
  home();
}

void Vanguard::sit() {
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, z_boot);
  }
  waitAllReach();
}

void Vanguard::crabstand() {
  move_speed = stand_seat_speed;
  home();
}

void Vanguard::twerk() {
  move_speed = body_move_speed;
  for (int i = 0; i < 3; ++i) {
    bodyShift(12.0f);
    bodyShift(-12.0f);
  }
}

void Vanguard::sitwiggle() {
  sit();
  move_speed = body_move_speed;
  bodyShift(10.0f);
  bodyShift(-10.0f);
  home();
}

void Vanguard::myfunction(float steps, float T) {
  walk(1, steps, T);
}

void Vanguard::pushUp(float steps, float T) {
  setSpeedsForPeriod(T);
  move_speed = leg_move_speed;

  const unsigned int reps = toStepCount(steps);
  const float lowered = z_default - 15.0f;
  for (unsigned int i = 0; i < reps; ++i) {
    for (int leg = 0; leg < kLegCount; ++leg) {
      setSite(leg, kKeep, kKeep, lowered);
    }
    waitAllReach();

    for (int leg = 0; leg < kLegCount; ++leg) {
      setSite(leg, kKeep, kKeep, z_default);
    }
    waitAllReach();
  }
}

void Vanguard::turnL(float steps, float period) {
  setSpeedsForPeriod(period);
  turnLeft(toStepCount(steps));
}

void Vanguard::turnR(float steps, float period) {
  setSpeedsForPeriod(period);
  turnRight(toStepCount(steps));
}

void Vanguard::dance(float steps, float period) {
  setSpeedsForPeriod(period);
  const unsigned int reps = toStepCount(steps);
  for (unsigned int i = 0; i < reps; ++i) {
    bodyRight(10.0f, period);
    bodyLeft(10.0f, period);
  }
}

void Vanguard::frontBack(float steps, float period) {
  setSpeedsForPeriod(period);
  walk(1, steps, period);
  walk(0, steps, period);
}

void Vanguard::run(int dir, float steps, float T) {
  walk(dir, steps, std::max(220.0f, T * 0.75f));
}

void Vanguard::omniWalk(float steps, float T, bool side, float turn_factor) {
  const float tf = constrain(turn_factor, -1.0f, 1.0f);
  if (std::fabs(tf) < 0.25f) {
    walk(side ? 1 : 0, steps, T);
  } else if (tf > 0.0f) {
    turnR(steps, T);
  } else {
    turnL(steps, T);
  }
}

void Vanguard::moonwalkL(float steps, float period) {
  turnL(steps, period);
}

void Vanguard::walk(int dir, float steps, float T) {
  setSpeedsForPeriod(T);
  if (dir <= 0) {
    stepBack(toStepCount(steps));
  } else {
    stepForward(toStepCount(steps));
  }
}

void Vanguard::upDown(float steps, float period) {
  setSpeedsForPeriod(period);
  const unsigned int reps = toStepCount(steps);
  for (unsigned int i = 0; i < reps; ++i) {
    for (int leg = 0; leg < kLegCount; ++leg) {
      setSite(leg, kKeep, kKeep, z_default - 12.0f);
    }
    waitAllReach();

    for (int leg = 0; leg < kLegCount; ++leg) {
      setSite(leg, kKeep, kKeep, z_default + 5.0f);
    }
    waitAllReach();
  }

  for (int leg = 0; leg < kLegCount; ++leg) {
    setSite(leg, kKeep, kKeep, z_default);
  }
  waitAllReach();
}

void Vanguard::hello(int T) {
  const unsigned int reps = static_cast<unsigned int>(std::max(1, T / 250));
  const int wave_leg = approxEqual(site_now[3][1], y_start) ? 2 : 0;

  const float x_saved = site_now[wave_leg][0];
  const float y_saved = site_now[wave_leg][1];
  const float z_saved = site_now[wave_leg][2];

  move_speed = body_move_speed;
  for (unsigned int i = 0; i < reps; ++i) {
    setSite(wave_leg, turn_x1, turn_y1, 50.0f);
    waitAllReach();
    setSite(wave_leg, turn_x0, turn_y0, 50.0f);
    waitAllReach();
  }

  setSite(wave_leg, x_saved, y_saved, z_saved);
  waitAllReach();
}

void Vanguard::home() {
  move_speed = stand_seat_speed;
  setSite(0, x_default - x_offset, y_start + y_step, z_default);
  setSite(1, x_default - x_offset, y_start + y_step, z_default);
  setSite(2, x_default + x_offset, y_start, z_default);
  setSite(3, x_default + x_offset, y_start, z_default);
  waitAllReach();
}

void Vanguard::reverseServo(int id) {
  if (id < 0 || id >= kServoCount) {
    return;
  }
  reverse[id] = !reverse[id];
}

void Vanguard::setServo(int id, float target) {
  if (id < 0 || id >= kServoCount) {
    return;
  }

  float angle = target + trim[id];
  if (reverse[id]) {
    angle = 180.0f - angle;
  }
  angle = constrain(angle, 0.0f, 180.0f);

  pca.setPulseWidthUs(static_cast<uint8_t>(board_pins[id]), angToUsec(angle));
  _servo_position[id] = angle;
}

float Vanguard::getServo(int id) {
  if (id < 0 || id >= kServoCount) {
    return 0.0f;
  }
  return _servo_position[id];
}

void Vanguard::moveServos(int time, const float target[12]) {
  if (time > 10) {
    for (int i = 0; i < kServoCount; ++i) {
      _increment[i] = (target[i] - _servo_position[i]) / (time / 10.0f);
    }

    _final_time = millis() + static_cast<unsigned long>(time);
    while (millis() < _final_time) {
      _partial_time = millis() + 10;
      for (int i = 0; i < kServoCount; ++i) {
        setServo(i, _servo_position[i] + _increment[i]);
      }
      while (millis() < _partial_time) {
      }
    }
  } else {
    for (int i = 0; i < kServoCount; ++i) {
      setServo(i, target[i]);
    }
  }

  for (int i = 0; i < kServoCount; ++i) {
    _servo_position[i] = target[i];
  }
}

int Vanguard::angToUsec(float value) const {
  constexpr int kMinPulseWidth = 544;
  constexpr int kMaxPulseWidth = 2400;
  return static_cast<int>(value / 180.0f * (kMaxPulseWidth - kMinPulseWidth) + kMinPulseWidth);
}

void Vanguard::setTrim(int index, int value) {
  if (index < 0 || index >= kServoCount) {
    return;
  }
  trim[index] = value;
}
