
#include "Gripper.h"

static inline double piston_area_mm2(){
  return (3.14159265358979323846 * GRIPPER_PISTON_D_MM * GRIPPER_PISTON_D_MM) / 4.0;
}

Gripper::Gripper(){
  pinMode(GRIPPER_ENDSTOP, INPUT_PULLUP);
  pinMode(GRIPPER_EN_PIN, OUTPUT);
  enable(true);
  motor = new AccelStepper(AccelStepper::DRIVER, GRIPPER_STEP_PIN, GRIPPER_DIR_PIN);
  motor->setMaxSpeed(MAX_SPEED);
  motor->setAcceleration(ACCEL);
}

Gripper::~Gripper(){
  if(motor){ delete motor; motor=nullptr; }
}

void Gripper::calibrate(){
  // Simple approach with debounce
  unsigned long t0 = millis();
  int last = HIGH;
  bool stableLow = false;
  while(!stableLow){
    runToDeltaSteps(+10, MAX_SPEED);
    int lvl = digitalRead(GRIPPER_ENDSTOP);
    if(lvl==LOW){
      if(last==LOW && (millis()-t0)>=50) stableLow = true;
    } else {
      t0 = millis();
    }
    last = lvl;
  }
  motor->stop();
  motor->setCurrentPosition(0);
}

long Gripper::volumeToSteps(int volume_uL) const{
  double travel_mm = (double)volume_uL / piston_area_mm2();
  double steps = GRIPPER_STEPS_PER_MM * travel_mm;
  return (long)((steps>=0)?(steps+0.5):(steps-0.5));
}

void Gripper::runToDeltaSteps(long delta, long speed_abs){
  long spd = (speed_abs>MAX_SPEED)?MAX_SPEED:speed_abs;
  motor->move(delta);
  long dir = (delta>=0)?1:-1;
  motor->setSpeed(dir*spd);
  while(labs(motor->distanceToGo())>1) motor->runSpeed();
}

void Gripper::pickLiquid(int volume_uL){
  runToDeltaSteps(+volumeToSteps(volume_uL), MAX_SPEED);
  delay(100);
}
void Gripper::dropLiquid(int volume_uL){
  runToDeltaSteps(-volumeToSteps(volume_uL), MAX_SPEED);
  delay(100);
}
void Gripper::pickAir(int volume_uL){
  pickLiquid(volume_uL);
}
void Gripper::dropTube(){
  long steps = -(long)(GRIPPER_STEPS_PER_MM*TUBE_DROP_MM + 0.5);
  runToDeltaSteps(steps, MAX_SPEED);
  delay(100);
}
