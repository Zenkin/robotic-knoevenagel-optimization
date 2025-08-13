
#pragma once
#ifndef CONFIG_H_
#define CONFIG_H_

#include <Arduino.h>

// ===== Serial =====
#define BAUD_RATE 115200

// ===== Endstops (Arm) =====
#define JOINT_1_ENDSTOP  3
#define JOINT_2_ENDSTOP  2
#define JOINT_3_ENDSTOP 14
#define JOINT_4_ENDSTOP 15

// ===== Arm drivers (GyverStepper pins) =====
#define ARM_Z_STEP  46
#define ARM_Z_DIR   48

#define ARM_Y_STEP  60
#define ARM_Y_DIR   61

#define ARM_X_STEP  54
#define ARM_X_DIR   55

#define ARM_E_STEP  36
#define ARM_E_DIR   34

// ===== Gripper (syringe) =====
#define GRIPPER_EN_PIN   24
#define GRIPPER_STEP_PIN 26
#define GRIPPER_DIR_PIN  28
#define GRIPPER_ENDSTOP  19

// ===== Mechanics =====
#define GRIPPER_PISTON_D_MM    19.0
#define GRIPPER_STEPS_PER_MM   1600.0

#endif // CONFIG_H_
