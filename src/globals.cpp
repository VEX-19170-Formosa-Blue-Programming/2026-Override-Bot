/*
 * GLOBAL OBJECTS (VARS, CONSTANTS, ROBOT PARTS, ETC.)
 * */

#include "globals.h"

// ---------------------------------------
// GLOBAL VARIABLES & CONSTANTS
// ---------------------------------------

const float ROBOT_SPEED = 1.0f;
extern const float WHEEL_DIAMETER_INCHES = 2.75f;  // Diameter of the drive wheels in inches
extern const float DRIVE_GEAR_RATIO = 1.1538f;       // External gear ratio (motor turns per wheel turn)
// MEASURE ON THE ROBOT: center of left wheels to center of right wheels. Only used
// when the IMU or one whole side of encoders drops out mid-match (fallback tracking).
extern const float DRIVE_TRACK_WIDTH_INCHES = 12.0f;
extern const float DRIVE_TOLERANCE_INCHES = 0.5f;  // Stop tolerance for linear drive in inches
extern const float TURN_TOLERANCE_DEGREES = 1.5f;  // Stop tolerance for IMU turns in degrees

// IMU gain correction. Calibrate: spin the robot exactly 10 full turns by hand,
// read the LCD "Rot" value R, then set IMU_SCALE = 3600 / R. (Most IMUs read 0.5-1.5% low.)
extern const float IMU_SCALE = 1.0f;

// Joystick values with magnitude at or below this are treated as zero (stops drift/creep).
extern const int DRIVER_DEADBAND = 5;
// Driver stick curves (0 = linear, 1 = full cubic). Higher = finer control near center;
// full stick is always full power. Tune with the driver.
extern const float DRIVER_FORWARD_EXPO = 0.3f;
extern const float DRIVER_TURN_EXPO = 0.5f;
// Full right stick turns at this fraction of full power (a 600 RPM base spins too fast to aim at 1.0).
extern const float DRIVER_TURN_SCALE = 0.85f;
// Drive speed when turbo is toggled off with Y.
extern const float DRIVER_PRECISION_SPEED = 0.75f;

// Linear drive PID (error is in INCHES, output is motor power -127..127)
extern const float DRIVE_PID_KP = 8.0f;
extern const float DRIVE_PID_KI = 0.2f;
extern const float DRIVE_PID_KD = 0.6f;
extern const float DRIVE_PID_MAX_POWER = 100.0f;
extern const float DRIVE_PID_MAX_INTEGRAL_OUTPUT = 15.0f;
extern const float DRIVE_PID_INTEGRAL_ZONE_INCHES = 3.0f;  // Integral only builds this close to target (no windup on long drives)
extern const float DRIVE_MIN_POWER = 8.0f;        // Static-friction floor: below this the robot cannot creep the last half inch
extern const float DRIVE_SLEW_PER_10MS = 10.0f;   // Max power increase per 10 ms (0 -> 100 in 0.1 s). Stops wheel slip at launch
extern const std::uint32_t DRIVE_PID_TIMEOUT_MS = 3500;  // Hard cap for any single drive
extern const std::uint32_t DRIVE_TIMEOUT_BASE_MS = 700;  // Per-drive timeout = base + inches * per-inch (capped above)
extern const float DRIVE_TIMEOUT_MS_PER_INCH = 45.0f;
extern const std::uint32_t DRIVE_PID_SETTLE_TIME_MS = 50;

// Heading-hold PID while driving straight (fights drift using IMU)
extern const float HEADING_PID_KP = 2.2f;
extern const float HEADING_PID_KD = 0.15f;
extern const float HEADING_MAX_CORRECTION = 30.0f;

// Point-turn PID (error is in DEGREES from IMU, output is motor power -127..127)
extern const float TURN_PID_KP = 3.0f;
extern const float TURN_PID_KI = 0.0f;
extern const float TURN_PID_KD = 0.15f;
extern const float TURN_PID_MAX_POWER = 90.0f;
extern const float TURN_PID_MAX_INTEGRAL_OUTPUT = 15.0f;
extern const float TURN_PID_INTEGRAL_ZONE_DEGREES = 5.0f;
extern const float TURN_MIN_POWER = 10.0f;        // Static-friction floor so turns never stall 2-3 deg short
extern const std::uint32_t TURN_PID_TIMEOUT_MS = 1800;   // Hard cap for any single turn
extern const std::uint32_t TURN_TIMEOUT_BASE_MS = 600;   // Per-turn timeout = base + degrees * per-degree (capped above)
extern const float TURN_TIMEOUT_MS_PER_DEGREE = 9.0f;
extern const std::uint32_t TURN_PID_SETTLE_TIME_MS = 100;

// Stall detection (ends a motion that has stopped moving, after the launch period)
extern const float STALL_SPEED_INCHES_PER_SEC = 1.0f;
extern const float STALL_SPEED_DEGREES_PER_SEC = 5.0f;
extern const std::uint32_t STALL_TIME_MS = 250;

// Measure both encoder positions from one reference before enabling arm movement.
// Lift configuration
extern const float ARM_GROUND_POSITION_DEGREES = 0.0f;
extern const float ARM_UPPER_POSITION_DEGREES = 72.0f;

// Lift proportional controller
extern const float LIFT_KP = 0.8f;
extern const float LIFT_KG = 6.0f;          // Gravity feedforward added to every automatic move (tune: smallest value that holds the arm level)
extern const float LIFT_MIN_POWER = 12.0f;  // Floor so the arm cannot hang just outside tolerance until timeout

// Lift motor power limits
extern const int LIFT_MANUAL_POWER = 127;
// Manual lowering (L1): below this arm angle the allowed power ramps down linearly to
// LIFT_MANUAL_SLOW_POWER at the ground, and the arm stops at the ground instead of grinding the motors into the hard stop.
// Only when the rotation sensor is calibrated; without it the driver has full power.
extern const float LIFT_MANUAL_SLOW_ZONE_DEGREES = 35.0f;
extern const int LIFT_MANUAL_SLOW_POWER = 25;
extern const int LIFT_AUTON_MAX_POWER = 60;

// ---------------------------------------
// DEBUG PRINTS
// ---------------------------------------

const int DEBUG_TIMEOUT = 1000;  // Timeout in milliseconds for debug prints

// ---------------------------------------
// AUTONOMOUS
// ---------------------------------------

// The one routine the robot runs. There is no menu: on a field it runs when
// autonomous starts; in practice, hold A on the controller for 1 s.
//   0 Safe Pre R    1 Safe Pre L
//   2 Quad+Tgl R    3 Quad+Tgl L
//   4 AWP 2Goal R   5 AWP 2Goal L
//   6 Skills 60s    7 Do Nothing  (use 7 when the partner's auton is better)
//   8 Wall Preload: start with the intake flat on the wall, claw out, Pin gripped;
//     drives straight out, scores the Pin, backs off. Set WALL_TO_GOAL_IN in auton.cpp.
// (Names and order: AUTON_NAMES in src/auton.cpp. An out-of-range value runs Do Nothing.)
extern const int AUTON_ROUTINE = 8;  // Wall Preload
extern const std::uint32_t AUTON_PRACTICE_HOLD_MS = 1000;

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
pros::Motor claw_Motor(17);
// pros::MotorGroup left_main_mg({1, 10},pros::v5::MotorGears::blue);
// pros::MotorGroup right_main_mg({-11, -20},pros::v5::MotorGears::blue);


// pros::Motor support_left(2);
// pros::Motor support_right(-12);
// Sensors
pros::Imu imu_sensor(19);
pros::Rotation lift_rotation(8);
pros::adi::DigitalOut claw('H', false);

