/*
 * GLOBAL OBJECTS (VARS, CONSTANTS, ROBOT PARTS, ETC.)
 * */

#include "globals.h"

// ---------------------------------------
// GLOABL VARIABLES & CONSTANTS
// ---------------------------------------

std::uint32_t frame_count = 0;
const float ROBOT_SPEED = 1.0f;
extern const float WHEEL_DIAMETER_INCHES = 2.75f;  // Diameter of the drive wheels in inches
extern const float ROTATE_TOLERANCE = 5.0f;  // Tolerance for rotation encoders in degrees
extern const float DRIVE_PID_KP = 1.0f;
extern const float DRIVE_PID_KI = 0.01f;
extern const float DRIVE_PID_KD = 0.015f;
extern const float DRIVE_PID_MAX_POWER = 100.0f;
extern const float DRIVE_PID_MAX_INTEGRAL_OUTPUT = 15.0f;
extern const std::uint32_t DRIVE_PID_TIMEOUT_MS = 5000;
extern const std::uint32_t DRIVE_PID_SETTLE_TIME_MS = 100;
// Measure both encoder positions from one reference before enabling arm movement.
extern const float ARM_GROUND_POSITION_DEGREES = 0.0f;
extern const float ARM_UPPER_POSITION_DEGREES = 9999.0f;


extern bool largeChange = true;
// ---------------------------------------
// DEBUG PRINTS
// ---------------------------------------

const int DEBUG_TIMEOUT = 1000;  // Timeout in milliseconds for debug prints

// ---------------------------------------
// ROBOT PARTS
// ---------------------------------------

// Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

// Chassis
pros::MotorGroup left_main_mg({-1, -10},pros::v5::MotorGears::blue);
pros::MotorGroup right_main_mg({11, 20},pros::v5::MotorGears::blue);

pros::Motor support_left(-2);
pros::Motor support_right(12);

pros::MotorGroup lift({-18,15});
pros::Motor intake(9);
// pros::MotorGroup left_main_mg({1, 10},pros::v5::MotorGears::blue);
// pros::MotorGroup right_main_mg({-11, -20},pros::v5::MotorGears::blue);


// pros::Motor support_left(2);
// pros::Motor support_right(-12);
// Sensors
pros::Imu imu_sensor(19);
