// Physics model + the out-of-line parts of the mock PROS API.
#include "sim.hpp"

#include "api.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

// Robot objects and constants defined by the code under test (src/globals.cpp or the baseline copy).
extern pros::MotorGroup left_main_mg;
extern pros::MotorGroup right_main_mg;
extern pros::MotorGroup lift;
extern const float DRIVE_GEAR_RATIO;

namespace sim {
namespace {
Config g_config;
State g_state;
std::uint32_t g_clock = 1000;  // start away from 0 so "0 = unset" sentinels are not hit by accident
std::function<void()> g_hook10, g_hook20;
bool g_in_hook = false;
constexpr double DEG_PER_RAD = 180.0 / M_PI;

double lag(double v, double target, double tau, double dt) {
	return v + (target - v) * (1.0 - std::exp(-dt / tau));
}

double side_step(const pros::MotorGroup &g, double v, double gain, double dt) {
	const Config &c = g_config;
	double target = 0.0;
	double tau = c.drive_tau_s;
	if (g.braked) {
		tau = g.brake_mode == pros::E_MOTOR_BRAKE_COAST ? c.coast_tau_s : c.brake_tau_s;
	} else if (std::abs(g.command) >= c.deadband) {
		target = std::clamp(g.command, -127, 127) / 127.0 * c.max_speed_in_s * gain;
	}
	return lag(v, target, tau, dt);
}

double wheel_in_to_motor_deg(double in) {
	return in / (M_PI * g_config.wheel_diameter_in) * 360.0 * DRIVE_GEAR_RATIO;
}
}  // namespace

Config &config() { return g_config; }
State &state() { return g_state; }
std::uint32_t now_ms() { return g_clock; }
void reset_config() { g_config = Config{}; }

void set_hooks(std::function<void()> every_10ms, std::function<void()> every_20ms) {
	g_hook10 = std::move(every_10ms);
	g_hook20 = std::move(every_20ms);
}

void step_physics(double dt) {
	State &s = g_state;
	const Config &c = g_config;

	// ---- drivetrain
	s.v_left = side_step(left_main_mg, s.v_left, c.left_gain, dt);
	s.v_right = side_step(right_main_mg, s.v_right, c.right_gain, dt);

	double v = (s.v_left + s.v_right) / 2.0;
	const double h0 = s.heading_deg / DEG_PER_RAD;
	// Wall: the robot cannot move further +y once it touches; the wheels stall (encoders stop).
	if (s.y >= c.wall_y && v * std::cos(h0) > 0.0) {
		s.v_left = s.v_right = 0.0;
		v = 0.0;
	}
	const double omega_deg = (s.v_left - s.v_right) / c.track_width_in * DEG_PER_RAD;
	const double h_mid = (s.heading_deg + omega_deg * dt / 2.0) / DEG_PER_RAD;
	s.x += v * dt * std::sin(h_mid);
	s.y = std::min(s.y + v * dt * std::cos(h_mid), std::max(s.y, c.wall_y));
	s.heading_deg += omega_deg * dt;
	s.left_wheel_in += s.v_left * dt;
	s.right_wheel_in += s.v_right * dt;
	left_main_mg.sim_position_deg = wheel_in_to_motor_deg(s.left_wheel_in);
	right_main_mg.sim_position_deg = wheel_in_to_motor_deg(s.right_wheel_in);
	left_main_mg.sim_tick_deg = right_main_mg.sim_tick_deg = c.encoder_tick_deg;

	// ---- lift
	const double sag = c.lift_gravity_deg_s * std::cos(s.lift_deg / DEG_PER_RAD);
	double rate_target;
	double tau = c.lift_tau_s;
	if (lift.braked) {
		rate_target = lift.brake_mode == pros::E_MOTOR_BRAKE_COAST ? -sag : 0.0;
		if (lift.brake_mode != pros::E_MOTOR_BRAKE_COAST) tau = 0.02;
	} else {
		const double drive = std::abs(lift.command) >= c.deadband
			? std::clamp(lift.command, -127, 127) / 127.0 * c.lift_max_rate_deg_s : 0.0;
		rate_target = drive - sag;
	}
	s.lift_rate = lag(s.lift_rate, rate_target, tau, dt);
	s.lift_deg += s.lift_rate * dt;
	if (s.lift_deg < 0.0) { s.lift_deg = 0.0; s.lift_rate = std::max(s.lift_rate, 0.0); }
	if (s.lift_deg > c.lift_max_deg) { s.lift_deg = c.lift_max_deg; s.lift_rate = std::min(s.lift_rate, 0.0); }

	if (s.imu_calibrating && g_clock >= s.imu_cal_done_ms) s.imu_calibrating = false;
}

void place_robot(double x, double y, double heading_deg) {
	State &s = g_state;
	const double reported = s.imu_zero + s.heading_deg * g_config.imu_scale;
	s.x = x;
	s.y = y;
	s.heading_deg = heading_deg;
	s.imu_zero = reported - heading_deg * g_config.imu_scale;  // IMU reading does not jump
	s.v_left = s.v_right = 0.0;
}

void imu_reboot() {
	g_state.imu_zero = -g_state.heading_deg * g_config.imu_scale;
	g_state.imu_calibrating = true;
	g_state.imu_cal_done_ms = g_clock + 2000;
}

}  // namespace sim

// ======================================================================= mock PROS
namespace pros {

std::uint32_t millis() { return sim::g_clock; }

void delay(std::uint32_t ms) {
	for (std::uint32_t i = 0; i < ms; ++i) {
		++sim::g_clock;
		sim::step_physics(0.001);
		if (sim::g_in_hook) continue;
		sim::g_in_hook = true;
		pros::sim_current_task = 1;
		if (sim::g_clock % 10 == 0 && sim::g_hook10) sim::g_hook10();
		if (sim::g_clock % 20 == 0 && sim::g_hook20) sim::g_hook20();
		pros::sim_current_task = 0;
		sim::g_in_hook = false;
	}
}

std::int32_t Imu::reset(bool blocking) const {
	sim::g_state.imu_zero = -sim::g_state.heading_deg * sim::g_config.imu_scale;
	sim::g_state.imu_calibrating = true;
	sim::g_state.imu_cal_done_ms = sim::g_clock + 2000;
	if (blocking) delay(2000);
	return 1;
}
bool Imu::is_calibrating() const { return sim::g_state.imu_calibrating; }
double Imu::get_rotation() const {
	if (sim::g_state.imu_calibrating) return PROS_ERR_F;
	return sim::g_state.imu_zero + sim::g_state.heading_deg * sim::g_config.imu_scale;
}
double Imu::get_heading() const {
	if (sim::g_state.imu_calibrating) return PROS_ERR_F;
	double h = std::fmod(get_rotation(), 360.0);
	if (h < 0.0) h += 360.0;
	return h;
}
std::int32_t Imu::tare_rotation() const {
	sim::g_state.imu_zero = -sim::g_state.heading_deg * sim::g_config.imu_scale;
	return 1;
}

std::int32_t Rotation::get_position() const {
	return static_cast<std::int32_t>(std::lround(sim::g_state.lift_deg * 100.0 - sim::g_state.rotation_zero_cdeg));
}
std::int32_t Rotation::set_position(std::int32_t position) const {
	sim::g_state.rotation_zero_cdeg = sim::g_state.lift_deg * 100.0 - position;
	return 1;
}

namespace competition {
bool is_disabled() { return false; }
bool is_connected() { return false; }
}  // namespace competition

namespace lcd {
static bool verbose() { return std::getenv("SIM_VERBOSE") != nullptr; }
bool initialize() { return true; }
bool set_text(std::int16_t line, std::string text) {
	if (verbose()) std::printf("  [lcd %d] %s\n", line, text.c_str());
	return true;
}
bool print(std::int16_t line, const char *fmt, ...) {
	if (!verbose()) return true;
	std::printf("  [lcd %d] ", line);
	va_list ap;
	va_start(ap, fmt);
	std::vprintf(fmt, ap);
	va_end(ap);
	std::printf("\n");
	return true;
}
}  // namespace lcd

}  // namespace pros
