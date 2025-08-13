
#pragma once
#ifndef ARM_H_
#define ARM_H_

#include <Arduino.h>
#include <AccelStepper.h>
#include <MultiStepper.h>
#include <GyverStepper.h>
#include "Config/Config.h"

namespace Arm {

// ----- Utility -----
static inline float clampf(float v, float lo, float hi){ return (v<lo)?lo:((v>hi)?hi:v); }

// ===== Z axis (1) =====
#define Z_SPLIT 32.0
#define Z_MAXS (470.0 * Z_SPLIT)
#define Z_ACCL (300.0 * Z_SPLIT)
#define Z_STEPS (200.0 * Z_SPLIT * 10.0)
static GStepper<STEPPER2WIRE> zAxis((long)Z_STEPS, ARM_Z_STEP, ARM_Z_DIR);

// ===== Y axis (2) =====
#define Y_SPLIT 32.0
#define Y_MAXS (3500.0 * Y_SPLIT)
#define Y_ACCL (100.0  * Y_SPLIT)
#define Y_STEPS (200.0 * Y_SPLIT * 5.5)
static GStepper<STEPPER2WIRE> yAxis((long)Y_STEPS, ARM_Y_STEP, ARM_Y_DIR);

// ===== X axis (3) =====
#define X_SPLIT 8.0
#define X_MAXS (20000.0 * X_SPLIT)
#define X_ACCL (750.0   * X_SPLIT)
#define X_STEPS (200.0 * X_SPLIT * 5.0 * (61.0/14.0))
static GStepper<STEPPER2WIRE> xAxis((long)X_STEPS, ARM_X_STEP, ARM_X_DIR);

// ===== E (tool rotate) (4) =====
#define E_SPLIT 32.0
#define E_MAXS (1000.0 * E_SPLIT)
#define E_ACCL (250.0  * E_SPLIT)
#define E_STEPS (200.0 * E_SPLIT * 4.5)
static GStepper<STEPPER2WIRE> eAxis((long)E_STEPS, ARM_E_STEP, ARM_E_DIR);

// ===== Mirror AccelSteppers for MultiStepper coordinated moves =====
#define MOTOR_TYPE 1
static AccelStepper joint1(MOTOR_TYPE, ARM_Z_STEP, ARM_Z_DIR);
static AccelStepper joint2(MOTOR_TYPE, ARM_Y_STEP, ARM_Y_DIR);
static AccelStepper joint3(MOTOR_TYPE, ARM_X_STEP, ARM_X_DIR);
static AccelStepper joint4(MOTOR_TYPE, ARM_E_STEP, ARM_E_DIR);
static MultiStepper steppers;

static inline void init() {
  // Endstops
  pinMode(JOINT_1_ENDSTOP, INPUT_PULLUP);
  pinMode(JOINT_2_ENDSTOP, INPUT_PULLUP);
  pinMode(JOINT_3_ENDSTOP, INPUT_PULLUP);
  pinMode(JOINT_4_ENDSTOP, INPUT_PULLUP);

  // Motion setup
  zAxis.setMaxSpeed(Z_MAXS);  zAxis.setAcceleration(Z_ACCL);
  yAxis.setMaxSpeed(Y_MAXS);  yAxis.setAcceleration(Y_ACCL);
  xAxis.setMaxSpeed(X_MAXS);  xAxis.setAcceleration(X_ACCL);
  eAxis.setMaxSpeed(E_MAXS);  eAxis.setAcceleration(E_ACCL);

  // Coordinate steppers
  steppers.addStepper(joint1);
  steppers.addStepper(joint2);
  steppers.addStepper(joint3);
  steppers.addStepper(joint4);
}

// ---- Kinematics ----
static float desired_angle[4] = {0,0,0,0};
static double x_cur=0, y_cur=0, z_cur=0;

// link lengths (m)
static const float l_12 = 0.2325f;
static const float l_3  = 0.2270f;
static const float l_4  = 0.1645f;
static const float l_5r = 0.0985f;
static const float l_5h = 0.1800f;

static const float limits[4][2] = {
  { -50.0f * PI/180.0f ,  90.0f * PI/180.0f },
  { -100.0f* PI/180.0f , 100.0f * PI/180.0f },
  { -105.0f* PI/180.0f , 105.0f * PI/180.0f },
  { -PI/2.0f , PI/2.0f }
};

static inline bool forward_kinematics(){
  float s01 = sinf(desired_angle[1]);
  float s012 = sinf(desired_angle[1]+desired_angle[2]);
  float s0123 = sinf(desired_angle[1]+desired_angle[2]+desired_angle[3]);
  float s0123p = sinf(desired_angle[1]+desired_angle[2]+desired_angle[3]+PI/2.0f);
  float c01 = cosf(desired_angle[1]);
  float c012 = cosf(desired_angle[1]+desired_angle[2]);
  float c0123 = cosf(desired_angle[1]+desired_angle[2]+desired_angle[3]);
  float c0123p = cosf(desired_angle[1]+desired_angle[2]+desired_angle[3]+PI/2.0f);
  float r = l_3*s01 + l_4*s012 + l_5r*s0123 + l_5h*s0123p;
  x_cur = r * cosf(desired_angle[0]);
  y_cur = r * sinf(desired_angle[0]);
  z_cur = l_12 + l_3*c01 + l_4*c012 + l_5r*c0123 + l_5h*c0123p;
  return true;
}

static inline bool inverse_kinematics(float x, float y, float z){
  desired_angle[0] = atan2f(y,x);
  float r_xy = sqrtf(x*x+y*y);
  float r_eff = r_xy - l_5r;
  float z_eff = z - l_12 + l_5h;
  float denom2 = 2.0f * l_3 * sqrtf(r_eff*r_eff + z_eff*z_eff);
  float denom3 = 2.0f * l_3 * l_4;
  if(denom2==0 || denom3==0) return false;
  float cos2 = (l_3*l_3 + (r_eff*r_eff + z_eff*z_eff) - l_4*l_4)/denom2;
  float cos3 = (l_3*l_3 + l_4*l_4 - (r_eff*r_eff + z_eff*z_eff))/denom3;
  cos2 = clampf(cos2, -1.0f, 1.0f);
  cos3 = clampf(cos3, -1.0f, 1.0f);
  float phi = atan2f(r_eff, z_eff);
  desired_angle[1] = phi - acosf(cos2);
  desired_angle[2] = PI - acosf(cos3);
  desired_angle[3] = acosf(cos2) - phi - PI/2.0f + acosf(cos3);
  for(int i=0;i<4;i++){ if(desired_angle[i]<limits[i][0] || desired_angle[i]>limits[i][1]) return false; }
  return true;
}

// steps per rev per axis
static const long STEPS[4] = { (long)Z_STEPS, (long)Y_STEPS, (long)X_STEPS, (long)E_STEPS };
static inline void angles_to_steps(long out[4]){
  out[0] = -(long)(desired_angle[0]*STEPS[0]/(2.0f*PI));
  out[1] =  (long)(desired_angle[1]*STEPS[1]/(2.0f*PI));
  out[2] = -(long)(desired_angle[2]*STEPS[2]/(2.0f*PI));
  out[3] =  (long)(desired_angle[3]*STEPS[3]/(2.0f*PI));
}

// Simple homing (fast to endstops then backoff)
static inline void home(){
  // Fast approach
  zAxis.setRunMode(KEEP_SPEED); yAxis.setRunMode(KEEP_SPEED);
  xAxis.setRunMode(KEEP_SPEED); eAxis.setRunMode(KEEP_SPEED);
  zAxis.setSpeed(-Z_MAXS/1.5);  // directions should be verified on hardware
  while(digitalRead(JOINT_1_ENDSTOP)) zAxis.tick();
  zAxis.brake();
  yAxis.setSpeed(-Y_MAXS/80.0); xAxis.setSpeed(+X_MAXS/40.0); eAxis.setSpeed(-E_MAXS/40.0);
  while(digitalRead(JOINT_2_ENDSTOP)||digitalRead(JOINT_3_ENDSTOP)||digitalRead(JOINT_4_ENDSTOP)){
    if(digitalRead(JOINT_2_ENDSTOP)) yAxis.tick(); else yAxis.brake();
    if(digitalRead(JOINT_3_ENDSTOP)) xAxis.tick(); else xAxis.brake();
    if(digitalRead(JOINT_4_ENDSTOP)) eAxis.tick(); else eAxis.brake();
  }
  yAxis.brake(); xAxis.brake(); eAxis.brake();

  // Back off a bit using FOLLOW_POS
  long pos[4];
  pos[0] = - (long)(0.05 * Z_STEPS);
  pos[1] = - (long)(0.05 * Y_STEPS);
  pos[2] = - (long)(0.05 * X_STEPS);
  pos[3] = - (long)(0.05 * E_STEPS);
  zAxis.setRunMode(FOLLOW_POS); yAxis.setRunMode(FOLLOW_POS); xAxis.setRunMode(FOLLOW_POS); eAxis.setRunMode(FOLLOW_POS);
  zAxis.setTarget(pos[0]); yAxis.setTarget(pos[1]); xAxis.setTarget(pos[2]); eAxis.setTarget(pos[3]);
  while(zAxis.tick() || yAxis.tick() || xAxis.tick() || eAxis.tick()) { delayMicroseconds(1); }
}

// Move to XYZ (meters)
static inline bool moveTo(float x, float y, float z){
  if(!inverse_kinematics(x,y,z)) return false;
  long steps[4]; angles_to_steps(steps);
  zAxis.setRunMode(FOLLOW_POS); yAxis.setRunMode(FOLLOW_POS);
  xAxis.setRunMode(FOLLOW_POS); eAxis.setRunMode(FOLLOW_POS);
  zAxis.setTarget(steps[0]); yAxis.setTarget(steps[1]); xAxis.setTarget(steps[2]); eAxis.setTarget(steps[3]);
  while(zAxis.tick() || yAxis.tick() || xAxis.tick() || eAxis.tick()) { delayMicroseconds(1); }
  forward_kinematics();
  return true;
}

} // namespace Arm

#endif // ARM_H_
