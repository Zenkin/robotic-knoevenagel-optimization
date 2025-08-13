
#pragma once
#ifndef ROBOT_H_
#define ROBOT_H_

#include <Arduino.h>
#include "Arm/Arm.h"
#include "Gripper/Gripper.h"

class Robot {
public:
  Robot(): gripper() {}

  void init(){
    Arm::init();
  }

  bool homeAll(){
    Arm::home();
    gripper.calibrate();
    return true;
  }

  bool moveTo(float x, float y, float z){
    return Arm::moveTo(x,y,z);
  }

  void pick_uL(int uL){ gripper.pickLiquid(uL); }
  void drop_uL(int uL){ gripper.dropLiquid(uL); }

  Gripper gripper;
};

#endif // ROBOT_H_
