
#pragma once
#ifndef GRIPPER_H_
#define GRIPPER_H_

#include <Arduino.h>
#include <AccelStepper.h>
#include "Config/Config.h"

class Gripper {
public:
  Gripper();
  ~Gripper();

  void calibrate();
  void pickLiquid(int volume_uL);
  void dropLiquid(int volume_uL);
  void pickAir(int volume_uL);
  void dropTube();

  inline void enable(bool en){ digitalWrite(GRIPPER_EN_PIN, en ? LOW : HIGH); }

private:
  AccelStepper* motor;
  static constexpr long MAX_SPEED = 5000;
  static constexpr long ACCEL = 5;
  static constexpr float TUBE_DROP_MM = 22.0f;

  long volumeToSteps(int volume_uL) const;
  void runToDeltaSteps(long delta, long speed_abs);
};

#endif // GRIPPER_H_
