#pragma once

#include "globals.h"
#include "main.h"
#include <cstdint>
#include <functional>

// ---------------------------------------
// POSE (odometry from drive encoders + IMU)
// Field frame set by set_pose(): x = right, y = forward, heading 0 = +y,
// heading increases clockwise (same sign as the V5 IMU). Units: inches, degrees.
// ---------------------------------------
struct Pose {
	double x = 0.0;
	double y = 0.0;
	double heading = 0.0;  // continuous (not wrapped), degrees
};

void start_odometry();          // starts the background tracking task (call once in initialize)
void odom_step();               // one tracking update; the task calls this every 10 ms
void set_pose(double x, double y, double heading_deg);
Pose get_pose();

// ---------------------------------------
// MOTION OPTIONS
// ---------------------------------------
struct MotionOptions {
	double max_power = -1.0;       // <0 means use the default for the motion type
	std::uint32_t timeout_ms = 0;  // 0 means auto-scale with distance/angle
	// Motion chaining: if > 0, the motion returns as soon as the error is inside
	// this band WITHOUT braking, so the next motion starts with the robot rolling.
	double exit_early = 0.0;
	// Optional event: once `trigger_at` inches (drives) or degrees (turns) of
	// progress have been made, `on_trigger` runs once (e.g. start the lift).
	double trigger_at = -1.0;
	std::function<void()> on_trigger = nullptr;
};

// ---------------------------------------
// DRIVE API
// ---------------------------------------
// Driver arcade drive: stick values -127..127, speed = overall scale (1.0 = full).
void arcade_drive_offset(float dir, float turn, float speed);

// The mapping arcade_drive_offset uses, without touching the motors (sim tests).
// Per stick: deadband with the rest of the range rescaled (no jump at the edge),
// then an expo curve (fine control near center, still 127 at full stick). Turn is
// scaled by DRIVER_TURN_SCALE. If a side would exceed 127, BOTH sides are scaled
// down together, so a turn at full throttle still turns instead of clipping.
struct DrivePowers {
	int left = 0;
	int right = 0;
};
DrivePowers driver_arcade_powers(float dir, float turn, float speed);
// One stick through deadband + expo. Input -127..127, output -1..1.
double driver_curve(double stick, double expo);
void set_drive_power(int left_power, int right_power);
void stop_drive();

// Straight drive holding the robot's TARGET heading (not wherever it happens to point).
bool drive_forward_inches(double inches, double max_power = DRIVE_PID_MAX_POWER);
bool drive_distance(double inches, const MotionOptions &opts);

// Turns. The target heading is tracked, so small errors never accumulate.
bool turn_to_angle(double target_heading_deg, double max_power = TURN_PID_MAX_POWER);
bool turn_to_angle(double target_heading_deg, const MotionOptions &opts);
bool turn_relative(double delta_degrees, double max_power = TURN_PID_MAX_POWER);
bool turn_relative(double delta_degrees, const MotionOptions &opts);

// Point targeting with odometry.
bool turn_to_point(double x, double y, bool reverse = false,
                   const MotionOptions &opts = MotionOptions{});
bool drive_to_point(double x, double y, bool reverse = false,
                    const MotionOptions &opts = MotionOptions{});

// Open-loop drive (for pushing toggles / walls). Keeps the target heading unchanged.
void drive_timed(int left_power, int right_power, std::uint32_t duration_ms);

// The heading every straight drive holds. Turns update it; set_pose resets it.
double get_target_heading();
// Make the target heading equal the measured heading (call after the driver has
// moved the robot by hand, before running a test motion).
void sync_target_heading();

// ---------------------------------------
// PRACTICE CANCEL
// The hook is polled every motion loop. Once it returns true, the current motion
// stops and every later motion returns false at once, until clear_motion_cancel().
// opcontrol installs a hook that only fires off a competition switch, so a long
// test path can be stopped without the power button.
// ---------------------------------------
void set_motion_cancel_check(bool (*check)());
void clear_motion_cancel();
bool motion_cancelled();
