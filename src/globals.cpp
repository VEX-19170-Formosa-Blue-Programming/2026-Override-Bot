/*
 * GLOBAL OBJECTS (VARS, CONSTANTS, ROBOT PARTS, ETC.)
 * */

#include "globals.h"

// ---------------------------------------
// GLOBAL VARIABLES & CONSTANTS
// ---------------------------------------

std::uint32_t frame_count = 0;
const float ROBOT_SPEED = 1.0f;
extern const float WHEEL_DIAMETER_INCHES = 2.75f;  // Diameter of the drive wheels in inches
extern const float DRIVE_GEAR_RATIO = 1.1538f;       // External gear ratio (motor turns per wheel turn: 3/4 = 0.75)
extern const float DRIVE_TOLERANCE_INCHES = 0.5f;  // Stop tolerance for linear drive in inches
extern const float TURN_TOLERANCE_DEGREES = 1.5f;  // Stop tolerance for IMU turns in degrees

// Linear drive PID (error is in INCHES, output is motor power -127..127)
extern const float DRIVE_PID_KP = 8.0f;
extern const float DRIVE_PID_KI = 0.2f;
extern const float DRIVE_PID_KD = 0.6f;
extern const float DRIVE_PID_MAX_POWER = 100.0f;
extern const float DRIVE_PID_MAX_INTEGRAL_OUTPUT = 15.0f;
extern const std::uint32_t DRIVE_PID_TIMEOUT_MS = 3500; //3500
extern const std::uint32_t DRIVE_PID_SETTLE_TIME_MS = 50;

// Heading-hold PID while driving straight (fights drift using IMU)
extern const float HEADING_PID_KP = 2.2f;
extern const float HEADING_PID_KD = 0.15f;

// Point-turn PID (error is in DEGREES from IMU, output is motor power -127..127)
extern const float TURN_PID_KP = 3.0f;
extern const float TURN_PID_KI = 0.0f;
extern const float TURN_PID_KD = 0.15f;
extern const float TURN_PID_MAX_POWER = 90.0f;
extern const float TURN_PID_MAX_INTEGRAL_OUTPUT = 15.0f;
extern const std::uint32_t TURN_PID_TIMEOUT_MS = 1800;
extern const std::uint32_t TURN_PID_SETTLE_TIME_MS = 100;

// Measure both encoder positions from one reference before enabling arm movement.
// Lift configuration
extern const float ARM_GROUND_POSITION_DEGREES = 0.0f;
extern const float ARM_UPPER_POSITION_DEGREES = 72.0f;

// Lift proportional controller
extern const float LIFT_KP = 0.8f;

// Lift motor power limits
extern const int LIFT_MANUAL_POWER = 40;
extern const int LIFT_AUTON_MAX_POWER = 50;

// ---------------------------------------
// DEBUG PRINTS
// ---------------------------------------

const int DEBUG_TIMEOUT = 1000;  // Timeout in milliseconds for debug prints

// ---------------------------------------
// ROBOT PARTS
// ---------------------------------------

// Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

// Chassis (11W blue 600 RPM motors)
pros::MotorGroup left_main_mg({-1, -10}, pros::v5::MotorGears::blue);
pros::MotorGroup right_main_mg({11, 20}, pros::v5::MotorGears::blue);


// 5.5W support motors (fixed 200 RPM internal gearing; not used for PID encoder feedback)
pros::Motor support_left(-2);
pros::Motor support_right(12);

pros::MotorGroup lift({-18,6});
pros::Motor intake(9);
pros::Motor claw_Motor(17);
// pros::MotorGroup left_main_mg({1, 10},pros::v5::MotorGears::blue);
// pros::MotorGroup right_main_mg({-11, -20},pros::v5::MotorGears::blue);


// pros::Motor support_left(2);
// pros::Motor support_right(-12);
// Sensors
pros::Imu imu_sensor(19);
pros::Rotation lift_rotation(8);
pros::adi::DigitalOut claw('H', false);

