
#include "intake.h"
#include "globals.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

/*
 * The lift runs in its own background task, which is the ONLY code that drives the
 * lift motor. Everyone else posts a command through atomics:
 *   - lift_set_target(): automatic move (autonomous, L2). Non-blocking, so the arm
 *     moves while the robot drives. lift_wait() blocks until it is done.
 *   - control_lift(power): manual driver power; overrides any automatic move.
 * No lock is ever waited on: PROS deletes the autonomous/opcontrol task at each
 * mode change, and a lock held by a deleted task would freeze the lift for good.
 */

namespace {

// Automatic move settings
constexpr double LIFT_TOLERANCE = 2.0;
constexpr double LIFT_STALL_ACCEPT_ERROR = 6.0;   // a stalled arm this close counts as "there"
constexpr double LIFT_RUNAWAY_MARGIN = 8.0;       // outside [-8, top+8]: sensor/motor mismatch, stop
constexpr int LIFT_BAD_READS_TO_DISABLE = 5;      // consecutive sensor errors before giving up
constexpr std::uint32_t LIFT_TIMEOUT_MS = 2500;
constexpr std::uint32_t LIFT_SETTLE_MS = 100;
constexpr std::uint32_t LIFT_STALL_MS = 250;
constexpr std::uint32_t LIFT_UPDATE_MS = 10;

enum LiftMode : int { LIFT_IDLE = 0, LIFT_MANUAL = 1, LIFT_AUTO = 2 };

// Commands (written by any task, read by the lift task)
std::atomic<int> mode{LIFT_IDLE};
std::atomic<int> manual_power{0};
std::atomic<float> requested_target{0.0f};
std::atomic<std::uint32_t> request_seq{0};   // bumped for every new automatic move

// Results (written by the lift task)
std::atomic<std::uint32_t> done_seq{0};      // last request that finished
std::atomic<bool> last_move_ok{false};
std::atomic<bool> lift_initialized{false};

// Lift-task private
std::uint32_t active_seq = 0;
double auto_target = 0.0;
std::uint32_t move_started = 0;
std::uint32_t settled_since = 0;
std::uint32_t stalled_since = 0;
bool settling = false;
bool stalling = false;
bool braked = false;
int bad_reads = 0;
double previous_position = NAN;
std::uint32_t previous_ms = 0;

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

void hold() {
	if (!braked) lift.brake();  // HOLD brake mode keeps the arm where it is
	braked = true;
}

void drive_lift(int power) {
	lift.move(power);
	braked = false;
}

void finish_move(bool success) {
	hold();
	last_move_ok = success;
	done_seq = active_seq;
}

// One step of the automatic move `active_seq`.
void auto_step() {
	if (done_seq.load() == active_seq) {  // finished: hold position
		hold();
		return;
	}

	const std::uint32_t now = pros::millis();
	const double position = get_lift_position();
	if (!std::isfinite(position)) {
		// One bad read aborts this move; only a run of them disables the lift.
		if (++bad_reads >= LIFT_BAD_READS_TO_DISABLE) lift_initialized = false;
		finish_move(false);
		return;
	}
	bad_reads = 0;

	// Far outside the calibrated range: sensor reversed or slipped. Stop pushing.
	if (position < -LIFT_RUNAWAY_MARGIN || position > lift_upper_limit() + LIFT_RUNAWAY_MARGIN) {
		finish_move(false);
		return;
	}

	const double error = auto_target - position;
	const double speed = (std::isfinite(previous_position) && now > previous_ms)
		? std::fabs(position - previous_position) * 1000.0 / (now - previous_ms) : 1e9;
	previous_position = position;
	previous_ms = now;

	if (std::fabs(error) <= LIFT_TOLERANCE) {
		hold();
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
	// burning the whole timeout.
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

	// P control + gravity feedforward + friction floor, clamped to the auton limit.
	double output = LIFT_KP * error + LIFT_KG;
	if (std::fabs(output) < LIFT_MIN_POWER) output = error > 0.0 ? LIFT_MIN_POWER : -LIFT_MIN_POWER;
	output = std::clamp(output, -static_cast<double>(LIFT_AUTON_MAX_POWER),
	                    static_cast<double>(LIFT_AUTON_MAX_POWER));
	const int power = static_cast<int>(std::lround(output));

	// Never drive past the calibrated range.
	if ((position <= 0.0 && power < 0) || (position >= lift_upper_limit() && power > 0)) {
		hold();
		return;
	}
	drive_lift(power);
}

}  // namespace

// Manual lowering near the ground: slow down, then stop at 0 instead of stalling the
// motors against the hard stop. Raising is never limited, and with no calibrated
// sensor the driver keeps full power.
static int manual_power_limited(int power) {
	if (power >= 0 || !lift_limits_configured()) return power;
	const double position = get_lift_position();
	if (!std::isfinite(position)) return power;
	if (position <= 0.5) return 0;
	if (position >= LIFT_MANUAL_SLOW_ZONE_DEGREES) return power;
	// Linear ramp from full power at the top of the zone down to the slow power at 0,
	// so the arm has room to decelerate instead of hitting a sudden step.
	const double frac = position / LIFT_MANUAL_SLOW_ZONE_DEGREES;
	const int limit = static_cast<int>(std::lround(
		LIFT_MANUAL_SLOW_POWER + (LIFT_MANUAL_POWER - LIFT_MANUAL_SLOW_POWER) * frac));
	return std::max(power, -limit);
}

// Read cumulative rotation sensor position. Ground is normalized to 0 degrees.
double get_lift_position() {
	const auto raw = lift_rotation.get_position();
	if (raw == PROS_ERR) return NAN;
	return (raw / 100.0 - ARM_GROUND_POSITION_DEGREES) * lift_direction();
}

// =======================================
// LIFT TASK
// =======================================

void lift_step() {
	switch (mode.load()) {
		case LIFT_MANUAL: {
			const int p = manual_power_limited(manual_power.load());
			if (p == 0) hold();
			else drive_lift(p);
			break;
		}
		case LIFT_AUTO: {
			const std::uint32_t seq = request_seq.load();
			if (seq != active_seq) {  // latch a new request
				active_seq = seq;
				auto_target = requested_target.load();
				move_started = pros::millis();
				settling = stalling = false;
				previous_position = NAN;
			}
			if (pros::competition::is_disabled()) {
				finish_move(false);
				break;
			}
			auto_step();
			break;
		}
		default:
			hold();
			break;
	}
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
// COMMANDS
// =======================================

void stop_lift() {
	manual_power = 0;
	mode = LIFT_IDLE;
	done_seq = request_seq.load();  // any pending automatic move counts as ended
	last_move_ok = false;
}

// Manual power has no sensor limits (driver is in charge). L2 (lower_to_ground)
// starts an automatic move to the ground that the driver can interrupt any time.
void control_lift(int power, bool lower_to_ground) {
	const int limited_power = std::clamp(power, -LIFT_MANUAL_POWER, LIFT_MANUAL_POWER);
	if (limited_power != 0) {
		manual_power = limited_power;
		mode = LIFT_MANUAL;  // driver override
	} else if (lower_to_ground) {
		lift_set_target(0.0);
	} else if (mode.load() == LIFT_MANUAL) {
		manual_power = 0;  // released: hold position
	}
}

void lift_set_target(double target_degrees) {
	if (!lift_limits_configured() || !std::isfinite(target_degrees)) {
		last_move_ok = false;
		return;  // nothing pending: lift_wait()/lift_moving() return immediately
	}
	requested_target = static_cast<float>(std::clamp(target_degrees, 0.0, lift_upper_limit()));
	request_seq.fetch_add(1);
	mode = LIFT_AUTO;
}

bool lift_moving() {
	return mode.load() == LIFT_AUTO && done_seq.load() != request_seq.load();
}

bool lift_at_target() {
	return !lift_moving() && last_move_ok.load();
}

bool lift_wait(std::uint32_t timeout_ms) {
	const std::uint32_t start = pros::millis();
	while (lift_moving() && pros::millis() - start < timeout_ms) {
		pros::delay(10);
	}
	return lift_at_target();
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
