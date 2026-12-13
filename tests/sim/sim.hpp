// Simulated world: differential drive + lift arm, stepped in 1 ms increments by pros::delay().
#pragma once

#include <cstdint>
#include <functional>

namespace sim {

struct Config {
	// Drivetrain
	double max_speed_in_s = 60.0;      // wheel surface speed at command 127
	double drive_tau_s = 0.060;        // first-order lag when powered
	double brake_tau_s = 0.040;        // lag when braked (BRAKE/HOLD)
	double coast_tau_s = 0.250;        // lag when braked in COAST
	int deadband = 6;                  // |command| below this produces no motion
	double left_gain = 1.0;            // per-side output scaling (mismatch -> drift)
	double right_gain = 1.0;
	double track_width_in = 12.0;
	double wheel_diameter_in = 2.75;
	double encoder_tick_deg = 1.2;     // blue cartridge: 300 ticks / output rev
	double imu_scale = 1.0;            // IMU reports true rotation * this
	double wall_y = 1e9;               // field y (inches) the robot front cannot pass
	// Lift
	double lift_max_rate_deg_s = 250.0;  // arm speed at command 127
	double lift_tau_s = 0.050;
	double lift_gravity_deg_s = 15.0;    // sag rate (times cos(angle)) when powered / coasting
	double lift_max_deg = 90.0;          // hard stop
};

struct State {
	double x = 0.0, y = 0.0;      // inches, field frame (x right, y forward)
	double heading_deg = 0.0;     // clockwise positive, continuous
	double v_left = 0.0, v_right = 0.0;  // wheel surface speeds, in/s
	double left_wheel_in = 0.0, right_wheel_in = 0.0;  // cumulative wheel travel
	double imu_zero = 0.0;        // IMU rotation reported = imu_zero + heading*scale
	double lift_deg = 0.0, lift_rate = 0.0;
	double rotation_zero_cdeg = 0.0;
	bool imu_calibrating = false;
	std::uint32_t imu_cal_done_ms = 0;
};

Config &config();
State &state();
std::uint32_t now_ms();

// Called inside delay(): odom every 10 ms, lift every 20 ms (replaces the background tasks).
void set_hooks(std::function<void()> every_10ms, std::function<void()> every_20ms);

// Advance the world by `ms` without calling any hooks (pure physics).
void step_physics(double dt_s);

// Put the robot back at (0,0) heading 0 with wheels stopped. Encoders and the IMU
// reading stay continuous (like picking the robot up and placing it), so code that
// keeps previous-sample state is not disturbed.
void place_robot(double x = 0.0, double y = 0.0, double heading_deg = 0.0);
void reset_config();
// IMU static reboot: calibrating for 2 s, then rotation restarts from 0 at the current heading.
void imu_reboot();

}  // namespace sim
