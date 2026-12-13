#pragma once

#include "main.h"
#include <cstdint>

// ---------------------------------------
// GLOBAL VARIABLES & CONSTANTS
// All tuning values live in src/globals.cpp.
// ---------------------------------------

extern const float ROBOT_SPEED;
extern const float WHEEL_DIAMETER_INCHES;
extern const float DRIVE_GEAR_RATIO;
extern const float DRIVE_TRACK_WIDTH_INCHES;
extern const float DRIVE_TOLERANCE_INCHES;
extern const float TURN_TOLERANCE_DEGREES;
extern const float IMU_SCALE;
extern const int DRIVER_DEADBAND;
extern const float DRIVER_FORWARD_EXPO;
extern const float DRIVER_TURN_EXPO;
extern const float DRIVER_TURN_SCALE;
extern const float DRIVER_PRECISION_SPEED;

// Linear drive PID (error in inches)
extern const float DRIVE_PID_KP;
extern const float DRIVE_PID_KI;
extern const float DRIVE_PID_KD;
extern const float DRIVE_PID_MAX_POWER;
extern const float DRIVE_PID_MAX_INTEGRAL_OUTPUT;
extern const float DRIVE_PID_INTEGRAL_ZONE_INCHES;
extern const float DRIVE_MIN_POWER;
extern const float DRIVE_SLEW_PER_10MS;
extern const std::uint32_t DRIVE_PID_TIMEOUT_MS;
extern const std::uint32_t DRIVE_TIMEOUT_BASE_MS;
extern const float DRIVE_TIMEOUT_MS_PER_INCH;
extern const std::uint32_t DRIVE_PID_SETTLE_TIME_MS;

// Heading-hold PID during straight drives (error in degrees)
extern const float HEADING_PID_KP;
extern const float HEADING_PID_KD;
extern const float HEADING_MAX_CORRECTION;

// Point-turn PID (error in degrees)
extern const float TURN_PID_KP;
extern const float TURN_PID_KI;
extern const float TURN_PID_KD;
extern const float TURN_PID_MAX_POWER;
extern const float TURN_PID_MAX_INTEGRAL_OUTPUT;
extern const float TURN_PID_INTEGRAL_ZONE_DEGREES;
extern const float TURN_MIN_POWER;
extern const std::uint32_t TURN_PID_TIMEOUT_MS;
extern const std::uint32_t TURN_TIMEOUT_BASE_MS;
extern const float TURN_TIMEOUT_MS_PER_DEGREE;
extern const std::uint32_t TURN_PID_SETTLE_TIME_MS;

// Stall detection: a motion that stops making progress ends early instead of
// burning its whole timeout (e.g. pressed against a Goal or the perimeter).
extern const float STALL_SPEED_INCHES_PER_SEC;
extern const float STALL_SPEED_DEGREES_PER_SEC;
extern const std::uint32_t STALL_TIME_MS;

extern const float ARM_GROUND_POSITION_DEGREES;
extern const float ARM_UPPER_POSITION_DEGREES;

extern const float LIFT_KP;
extern const float LIFT_KG;
extern const float LIFT_MIN_POWER;
extern const int LIFT_MANUAL_POWER;
extern const float LIFT_MANUAL_SLOW_ZONE_DEGREES;
extern const int LIFT_MANUAL_SLOW_POWER;
extern const int LIFT_AUTON_MAX_POWER;

// ---------------------------------------
// DEBUG PRINTS
// ---------------------------------------

extern const int DEBUG_TIMEOUT;

// ---------------------------------------
// AUTONOMOUS (no selector: change the routine here)
// ---------------------------------------

extern const int AUTON_ROUTINE;                    // index into AUTON_NAMES (src/auton.cpp)
extern const std::uint32_t AUTON_PRACTICE_HOLD_MS; // practice: hold A this long to run it

// ---------------------------------------
// ROBOT PARTS
// ---------------------------------------

extern pros::Controller master;
extern pros::MotorGroup lift;
extern pros::Motor claw_Motor;
extern pros::Motor support_left;
extern pros::Motor support_right;

extern pros::MotorGroup left_main_mg;
extern pros::MotorGroup right_main_mg;

extern pros::Imu imu_sensor;

extern pros::Rotation lift_rotation;
extern pros::adi::DigitalOut claw;
