#pragma once

#include "main.h"
#include <cstdint>

// ---------------------------------------
// GLOBAL VARIABLES & CONSTANTS
// ---------------------------------------

#define PI 3.1415926

extern std::uint32_t frame_count;
extern const float ROBOT_SPEED;
extern const float WHEEL_DIAMETER_INCHES;
extern const float DRIVE_GEAR_RATIO;
extern const float DRIVE_TOLERANCE_INCHES;
extern const float TURN_TOLERANCE_DEGREES;

// Linear drive PID (error in inches)
extern const float DRIVE_PID_KP;
extern const float DRIVE_PID_KI;
extern const float DRIVE_PID_KD;
extern const float DRIVE_PID_MAX_POWER;
extern const float DRIVE_PID_MAX_INTEGRAL_OUTPUT;
extern const std::uint32_t DRIVE_PID_TIMEOUT_MS;
extern const std::uint32_t DRIVE_PID_SETTLE_TIME_MS;

// Heading-hold PID during straight drives (error in degrees)
extern const float HEADING_PID_KP;
extern const float HEADING_PID_KD;

// Point-turn PID (error in degrees)
extern const float TURN_PID_KP;
extern const float TURN_PID_KI;
extern const float TURN_PID_KD;
extern const float TURN_PID_MAX_POWER;
extern const float TURN_PID_MAX_INTEGRAL_OUTPUT;
extern const std::uint32_t TURN_PID_TIMEOUT_MS;
extern const std::uint32_t TURN_PID_SETTLE_TIME_MS;

extern const float ARM_GROUND_POSITION_DEGREES;
extern const float ARM_UPPER_POSITION_DEGREES;

extern const float LIFT_KP;
extern const int LIFT_MANUAL_POWER;
extern const int LIFT_AUTON_MAX_POWER;
// ---------------------------------------
// DEBUG PRINTS
// ---------------------------------------

extern const int DEBUG_TIMEOUT;

// ---------------------------------------
// ROBOT PARTS
// ---------------------------------------

extern pros::Controller master;
extern pros::MotorGroup lift;
extern pros::Motor claw_Motor;
extern pros::Motor support_left;
extern pros::Motor support_right;

extern pros::Motor intake;
extern pros::MotorGroup left_main_mg;
extern pros::MotorGroup right_main_mg;

extern pros::Imu imu_sensor;

extern pros::Rotation lift_rotation;
extern pros::adi::DigitalOut claw;
