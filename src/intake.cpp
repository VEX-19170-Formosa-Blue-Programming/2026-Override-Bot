
#include "intake.h"
#include "globals.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

/*
 * The lift runs in its own background task. Autonomous calls lift_set_target()
 * and keeps driving; the arm gets there in parallel. lift_to_position() is the
 * old blocking call, kept for simple use: it is set_target + wait.
 */

namespace {

// Autonomous lift controller settings
constexpr double LIFT_TOLERANCE = 2.0;
constexpr double LIFT_STALL_ACCEPT_ERROR = 6.0;   // a stalled arm this close counts as "there"
constexpr std::uint32_t LIFT_TIMEOUT_MS = 2500;
constexpr std::uint32_t LIFT_SETTLE_MS = 100;
constexpr std::uint32_t LIFT_STALL_MS = 250;
constexpr std::uint32_t LIFT_UPDATE_MS = 20;

// Lift initialization status
std::atomic<bool> lift_initialized{false};

// Background controller state. lift_mutex guards everything below it that both
// the lift task (lift_step) and the main task (set_target / manual) touch.
pros::Mutex lift_mutex;
std::atomic<bool> auto_active{false};     // true while the task is driving the arm
std::atomic<bool> at_target{false};
std::atomic<bool> move_failed{false};
double auto_target = 0.0;                 // written only while auto_active is false
std::uint32_t move_started = 0;
std::uint32_t settled_since = 0;
std::uint32_t stalled_since = 0;
bool settling = false;
bool stalling = false;
double previous_position = NAN;

// Pneumatic claw state
bool claw_closed = false;

// Determine sensor direction.
double lift_direction() {
	return ARM_UPPER_POSITION_DEGREES > ARM_GROUND_POSITION_DEGREES ? 1.0 : -1.0;
}

// Calculate maximum permitted autonomous travel.
double lift_upper_limit() {
	return std::fabs(ARM_UPPER_POSITION_DEGREES - ARM_GROUND_POSITION_DEGREES);
}

// Only used during automatic movement: never drive past the calibrated range.
void apply_auton_lift_power(int power, double position) {
	if (!lift_initialized || !std::isfinite(position) || power == 0 ||
	    (position <= 0.0 && power < 0) ||
	    (position >= lift_upper_limit() && power > 0)) {
		lift.brake();
		return;
	}
	lift.move(std::clamp(power, -LIFT_AUTON_MAX_POWER, LIFT_AUTON_MAX_POWER));
}

void finish_move(bool success) {
	lift.brake();  // HOLD brake mode keeps the arm where it is
	at_target = success;
	move_failed = !success;
	auto_active = false;
}

}  // namespace

// Read cumulative rotation sensor position. Ground is normalized to 0 degrees.
double get_lift_position() {
	const auto raw = lift_rotation.get_position();
	if (raw == PROS_ERR) return NAN;
	return (raw / 100.0 - ARM_GROUND_POSITION_DEGREES) * lift_direction();
}

// =======================================
// LIFT INITIALIZATION
// =======================================

// The lift MUST be physically retracted when this function is called.
bool initialize_lift() {
	stop_lift();
	lift_initialized = false;

	// Started before any check, so a later re-init still has a running controller.
	static bool task_started = false;
	if (!task_started) {
		task_started = true;
		pros::Task lift_task([] {
			while (true) {
				lift_step();
				pros::delay(LIFT_UPDATE_MS);
			}
		}, "lift");
	}

	if (lift_rotation.set_position(0) != 1) return false;  // establish the ground reference
	pros::delay(20);

	const double position = get_lift_position();
	lift_initialized = std::isfinite(position) && std::fabs(position) <= LIFT_TOLERANCE;
	return lift_initialized;
}

// Validate autonomous lift configuration.
bool lift_limits_configured() {
	return lift_initialized && std::isfinite(ARM_GROUND_POSITION_DEGREES) &&
	       std::isfinite(ARM_UPPER_POSITION_DEGREES) && ARM_GROUND_POSITION_DEGREES == 0.0 &&
	       lift_upper_limit() > 2.0 * LIFT_TOLERANCE;
}

// =======================================
// INTAKE CONTROL
// =======================================

void control_intake(int power) {
	intake.move(std::clamp(power, -127, 127));
}

// =======================================
// MANUAL LIFT CONTROL
// =======================================

void stop_lift() {
	lift_mutex.take();
	auto_active = false;
	lift.brake();
	lift_mutex.give();
}

// Manual power has no sensor limits (driver is in charge). L2 (lower_to_ground)
// starts an automatic move to the ground that the driver can interrupt any time.
void control_lift(int power, bool lower_to_ground) {
	const int limited_power = std::clamp(power, -LIFT_MANUAL_POWER, LIFT_MANUAL_POWER);

	if (limited_power != 0) {
		lift_mutex.take();
		auto_active = false;  // driver override
		lift.move(limited_power);
		lift_mutex.give();
	} else if (lower_to_ground) {
		lift_set_target(0.0);
	} else {
		lift_mutex.take();
		if (!auto_active) lift.brake();
		lift_mutex.give();
	}
}

// =======================================
// AUTOMATIC LIFT (BACKGROUND P CONTROLLER)
// =======================================

void lift_set_target(double target_degrees) {
	lift_mutex.take();
	auto_active = false;
	at_target = false;
	if (!lift_limits_configured() || !std::isfinite(target_degrees)) {
		move_failed = true;
		lift.brake();
		lift_mutex.give();
		return;
	}
	auto_target = std::clamp(target_degrees, 0.0, lift_upper_limit());
	move_started = pros::millis();
	settling = false;
	stalling = false;
	previous_position = NAN;
	move_failed = false;
	auto_active = true;
	lift_mutex.give();
}

namespace {
void lift_step_locked();
}

void lift_step() {
	lift_mutex.take();
	lift_step_locked();
	lift_mutex.give();
}

namespace {
void lift_step_locked() {
	if (!auto_active) return;

	// Stop if the robot becomes disabled.
	if (pros::competition::is_disabled()) {
		finish_move(false);
		return;
	}

	const std::uint32_t now = pros::millis();
	const double position = get_lift_position();
	if (!std::isfinite(position)) {
		lift_initialized = false;
		finish_move(false);
		return;
	}

	const double error = auto_target - position;
	const double speed = std::isfinite(previous_position)
		? std::fabs(position - previous_position) * 1000.0 / LIFT_UPDATE_MS : 1e9;
	previous_position = position;

	if (std::fabs(error) <= LIFT_TOLERANCE) {
		lift.brake();
		if (!settling) {
			settled_since = now;
			settling = true;
		} else if (now - settled_since >= LIFT_SETTLE_MS) {
			finish_move(true);
		}
		return;
	}
	settling = false;

	if (now - move_started >= LIFT_TIMEOUT_MS) {
		finish_move(false);
		return;
	}

	// Stalled close to the target (gravity or a game element): accept it rather than
	// burning the whole 2.5 s timeout.
	if (now - move_started > 200 && speed < 5.0 && std::fabs(error) <= LIFT_STALL_ACCEPT_ERROR) {
		if (!stalling) {
			stalled_since = now;
			stalling = true;
		} else if (now - stalled_since >= LIFT_STALL_MS) {
			finish_move(true);
			return;
		}
	} else {
		stalling = false;
	}

	// Proportional control with a friction floor.
	double output = std::clamp(LIFT_KP * error, -static_cast<double>(LIFT_AUTON_MAX_POWER),
	                           static_cast<double>(LIFT_AUTON_MAX_POWER));
	if (std::fabs(output) < LIFT_MIN_POWER) output = error > 0.0 ? LIFT_MIN_POWER : -LIFT_MIN_POWER;
	apply_auton_lift_power(static_cast<int>(std::lround(output)), position);
}
}  // namespace

bool lift_at_target() {
	return at_target;
}

bool lift_moving() {
	return auto_active;
}

bool lift_wait(std::uint32_t timeout_ms) {
	const std::uint32_t start = pros::millis();
	while (auto_active && pros::millis() - start < timeout_ms) {
		pros::delay(10);
	}
	return at_target && !move_failed;
}

// Blocking move: returns true when the target is reached.
bool lift_to_position(double target_degrees) {
	if (!lift_limits_configured() || !std::isfinite(target_degrees) || target_degrees < 0.0 ||
	    target_degrees > lift_upper_limit()) {
		stop_lift();
		return false;
	}
	lift_set_target(target_degrees);
	return lift_wait(LIFT_TIMEOUT_MS + 100);
}

// =======================================
// PNEUMATIC CLAW CONTROL
// =======================================

void set_claw(bool closed) {
	claw.set_value(closed);
	claw_closed = closed;
}

void toggle_claw() {
	set_claw(!claw_closed);
}
