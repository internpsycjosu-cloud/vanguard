#ifndef VANGUARD_H
#define VANGUARD_H
#include "Pca9685.h"

class Vanguard {
 public:
  Vanguard();

  // Compatibility motion functions.
  void bodyRight(float steps, float T = 600);
  void bodyLeft(float steps, float T = 600);
  void adjustHeight(int heightPercentage);
  void jump();
  void wheelmode();
  void sit();
  void crabstand();
  void twerk();
  void sitwiggle();
  void myfunction(float steps, float T);

  void init();
  void run(int dir = 1, float steps = 1, float T = 550);
  void walk(int dir = 1, float steps = 1, float T = 550);
  void omniWalk(float steps = 1.5, float T = 1000, bool side = true, float turn_factor = 2.5);
  void turnL(float steps, float period);
  void turnR(float steps, float period);
  void moonwalkL(float steps, float period);
  void dance(float steps, float period);
  void upDown(float steps, float period);
  void pushUp(float steps, float period);
  void hello(int T);

  void home();
  void frontBack(float steps, float period);

  void setServo(int id, float target);
  void reverseServo(int id);
  float getServo(int id);
  void moveServos(int time, const float target[12]);
  void setTrim(int index, int value);

 private:
  static constexpr int kLegCount = 4;
  static constexpr int kJointCount = 3;
  static constexpr int kServoCount = kLegCount * kJointCount;
  static constexpr float kKeep = 255.0f;

  static constexpr float kLengthA = 55.0f;
  static constexpr float kLengthB = 77.5f;
  static constexpr float kLengthC = 27.5f;
  static constexpr float kLengthSide = 113.0f;
  static constexpr float kZAbsolute = -28.0f;
  static constexpr float kPi = 3.1415926f;

  Pca9685 pca;
  int board_pins[kServoCount];
  int trim[kServoCount];
  bool reverse[kServoCount];
  float _increment[kServoCount];
  float _servo_position[kServoCount];
  unsigned long _init_time;
  unsigned long _final_time;
  unsigned long _partial_time;

  float z_default;
  float z_up;
  float z_boot;
  float x_default;
  float x_offset;
  float y_start;
  float y_step;
  float y_default;

  float spot_turn_speed;
  float leg_move_speed;
  float body_move_speed;
  float stand_seat_speed;
  float move_speed;
  float speed_multiple;

  float turn_x1;
  float turn_y1;
  float turn_x0;
  float turn_y0;

  float site_now[kLegCount][kJointCount];
  float site_expect[kLegCount][kJointCount];
  float temp_speed[kLegCount][kJointCount];
  int rest_counter;

  int servoIndex(int leg, int joint) const;
  int angToUsec(float value) const;
  void updateTurnGeometry();
  void setSpeedsForPeriod(float period_ms);
  void servoServiceStep();
  void cartesianToPolar(float& alpha, float& beta, float& gamma, float x, float y, float z) const;
  void polarToServo(int leg, float alpha, float beta, float gamma);
  void setSite(int leg, float x, float y, float z);
  void waitReach(int leg);
  void waitAllReach();
  void stepForward(unsigned int step);
  void stepBack(unsigned int step);
  void turnLeft(unsigned int step);
  void turnRight(unsigned int step);
  void bodyShift(float delta);
};

#endif
