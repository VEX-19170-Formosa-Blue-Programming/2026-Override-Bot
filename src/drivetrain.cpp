/*
 * DRIVETRAIN FUNCTIONS
 *
 * Design notes (why the code looks like this):
 *  - The robot keeps one TARGET heading. Turns move it, straight drives hold it.
 *    A turn that finishes 1 deg short therefore does not make every later drive
 *    1 deg off: the next drive steers back onto the intended line.
 *  - The odometry task is the ONLY reader of the drive encoders and the IMU. It
 *    publishes per-side distance totals and one fused heading; motions read those.
 *    That one place handles every sensor fault: an unplugged or reconnecting motor,
 *    a whole side lost, an IMU dropout or reboot (encoder heading fills the gap,
 *    then the IMU is re-anchored so the heading never jumps).
 *  - Every motion ends on whichever comes first: settled, chained exit, stalled,
 *    or a timeout scaled to how far it has to go.
 * */

#include "drivetrain.h"
#include "globals.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <vector>

namespace {

constexpr std::uint32_t LOOP_MS = 10;
constexpr std::uint32_t STALL_GRACE_MS = 300;  // ignore stall checks while the robot launches
constexpr std::uint32_t DRIVE_HEADING_ONLY_LIMIT_MS = 250;  // max time spent fixing heading after distance is done
constexpr double RAD_PER_DEG = M_PI / 180.0;
constexpr double IMU_JUMP_DEGREES = 45.0;  // the robot cannot turn this far in one ~10 ms sample
constexpr double MAX_MOTOR_DEG_PER_SAMPLE = 90.0;  // blue motor max is ~36 deg per 10 ms

// ---------------------------------------
// SHARED STATE
// No task ever WAITS on a lock here. PROS deletes the autonomous/opcontrol task
// at every mode change, and a mutex held by a deleted task is never released.
// Instead the odometry task is the only writer and publishes a snapshot with a
// sequence counter (seqlock); readers retry if they caught it mid-write.
// ---------------------------------------
struct Snapshot {
	Pose pose;
	double total_left_in = 0.0;   // per-side travel totals
	double total_right_in = 0.0;
	bool sides_valid = false;     // false when both sides lost every encoder
	bool pose_valid = false;      // false until the first good heading
};
Snapshot published;                       // written only by the odometry task
std::atomic<std::uint32_t> snapshot_seq{0};  // odd while a write is in progress

// set_pose() request, applied by the odometry task
std::atomic<bool> pose_request_pending{false};
Pose pose_request;

// Odometry-task private
Snapshot odom;                 // working copy
double heading_offset = 0.0;   // IMU frame -> field frame: heading = rot * scale + offset
bool rebase_pending = true;    // next good IMU sample re-anchors heading_offset to odom.pose.heading
bool imu_was_lost = true;
std::vector<double> prev_motor_left, prev_motor_right;

// Main-task private
bool (*cancel_check)() = nullptr;           // set_motion_cancel_check(); polled in motion loops
std::atomic<bool> cancel_latched{false};

// True if motions should stop. Latches, so the rest of a test path is skipped too.
bool cancel_requested() {
	if (!cancel_latched.load() && cancel_check != nullptr && cancel_check()) cancel_latched = true;
	return cancel_latched.load();
}

double target_heading = 0.0;   // the heading straight drives hold
double last_forward = 0.0;     // last forward command, so slew carries across chained motions

void publish(const Snapshot &snap) {
	snapshot_seq.fetch_add(1);  // odd: write in progress
	std::atomic_thread_fence(std::memory_order_seq_cst);
	published = snap;
	std::atomic_thread_fence(std::memory_order_seq_cst);
	snapshot_seq.fetch_add(1);  // even: consistent
}

Snapshot read_snapshot() {
	for (int attempt = 0;; ++attempt) {
		const std::uint32_t before = snapshot_seq.load();
		if ((before & 1u) == 0u) {
			std::atomic_thread_fence(std::memory_order_seq_cst);
			const Snapshot copy = published;
			std::atomic_thread_fence(std::memory_order_seq_cst);
			if (snapshot_seq.load() == before) return copy;
		}
		if (attempt > 3) pros::delay(1);  // let the writer finish
	}
}

double motor_degrees_to_inches(double motor_degrees) {
	return (motor_degrees / (360.0 * DRIVE_GEAR_RATIO)) * (M_PI * WHEEL_DIAMETER_INCHES);
}

// Travel of one side since the last sample, from per-motor changes. A motor that
// is unplugged is skipped; one that reconnects (its encoder restarts at 0) gives an
// impossible jump that is rejected and simply re-seeds. Returns NAN if no motor on
// the side can be read.
double side_delta_inches(pros::MotorGroup &group, std::vector<double> &prev) {
	const std::vector<double> positions = group.get_position_all();
	if (prev.size() != positions.size()) prev.assign(positions.size(), NAN);
	double sum = 0.0;
	int count = 0;
	bool any_valid = false;
	for (std::size_t i = 0; i < positions.size(); ++i) {
		const double p = positions[i];
		const bool valid = std::isfinite(p) && p != PROS_ERR_F;
		if (valid) {
			any_valid = true;
			if (std::isfinite(prev[i]) && std::fabs(p - prev[i]) <= MAX_MOTOR_DEG_PER_SAMPLE) {
				sum += p - prev[i];
				++count;
			}
		}
		prev[i] = valid ? p : NAN;
	}
	if (!any_valid) return NAN;
	return count > 0 ? motor_degrees_to_inches(sum / count) : 0.0;
}

// Raw IMU heading in the field frame, or NAN when the IMU is unusable.
// Odometry task only (heading_offset is its private state).
double imu_heading() {
	if (imu_sensor.is_calibrating()) return NAN;
	const double rot = imu_sensor.get_rotation();
	if (!std::isfinite(rot) || rot == PROS_ERR_F) return NAN;
	return rot * IMU_SCALE + heading_offset;
}

struct SideReading {
	double left, right;
};

SideReading read_sides() {
	const Snapshot snap = read_snapshot();
	return snap.sides_valid ? SideReading{snap.total_left_in, snap.total_right_in}
	                        : SideReading{NAN, NAN};
}

double travel_since(const SideReading &start, const SideReading &now) {
	if (!std::isfinite(start.left) || !std::isfinite(now.left)) return NAN;
	return ((now.left - start.left) + (now.right - start.right)) / 2.0;
}

// Fused heading published by the odometry task (NAN if nothing usable).
double current_heading() {
	const Snapshot snap = read_snapshot();
	return snap.pose_valid ? snap.pose.heading : NAN;
}

double wrap_angle_180(double angle_deg) {
	double wrapped = std::fmod(angle_deg + 180.0, 360.0);
	if (wrapped < 0.0) wrapped += 360.0;
	return wrapped - 180.0;
}

// Continuous field heading (degrees, clockwise positive).

struct Pid {
	double kp, ki, kd, max_integral_output, integral_zone;
	double integral = 0.0;
	double previous_error;
	double filtered_derivative = 0.0;

	Pid(double kp_, double ki_, double kd_, double max_i_out, double izone, double first_error)
		: kp(kp_), ki(ki_), kd(kd_), max_integral_output(max_i_out), integral_zone(izone),
		  previous_error(first_error) {}  // first_error avoids a derivative kick on loop 1

	double step(double error, double dt) {
		// Integral only near the target, and cleared when the error crosses zero
		// (so it cannot push the robot past the target after an overshoot).
		if ((error > 0.0 && previous_error < 0.0) || (error < 0.0 && previous_error > 0.0) ||
		    std::fabs(error) > integral_zone) {
			integral = 0.0;
		} else if (ki != 0.0) {
			const double max_integral = max_integral_output / std::fabs(ki);
			integral = std::clamp(integral + error * dt, -max_integral, max_integral);
		}
		// Sensors update every ~10 ms like this loop, so raw differences alternate
		// between 0 and double; a light low-pass removes that chatter.
		filtered_derivative = 0.5 * filtered_derivative + 0.5 * (error - previous_error) / dt;
		previous_error = error;
		return kp * error + ki * integral + kd * filtered_derivative;
	}
};

// Raise a non-zero command to at least `floor` so friction cannot stall the robot.
double apply_min_power(double output, double floor) {
	if (output == 0.0 || std::fabs(output) >= floor) return output;
	return output > 0.0 ? floor : -floor;
}

std::uint32_t scaled_timeout(std::uint32_t requested, std::uint32_t base, double per_unit,
                             double amount, std::uint32_t cap) {
	if (requested > 0) return requested;
	const double t = base + per_unit * std::fabs(amount);
	return static_cast<std::uint32_t>(std::min<double>(t, cap));
}

// Speed measured over 100 ms windows: a 10 ms encoder delta is below one tick at
// creep speed, which makes per-loop speed too noisy for stall detection.
struct SpeedWindow {
	std::uint32_t start_ms;
	double start_value;
	double speed = 1e9;  // "fast" until the first window completes
	SpeedWindow(std::uint32_t now, double value) : start_ms(now), start_value(value) {}
	// Returns true when a new speed value was computed.
	bool update(std::uint32_t now, double value) {
		if (now - start_ms < 100) return false;
		speed = std::fabs(value - start_value) * 1000.0 / (now - start_ms);
		start_ms = now;
		start_value = value;
		return true;
	}
};

void maybe_trigger(const MotionOptions &opts, double progress, bool &fired) {
	if (!fired && opts.on_trigger && opts.trigger_at >= 0.0 && progress >= opts.trigger_at) {
		fired = true;
		opts.on_trigger();
	}
}

// Runs the trigger if the motion ended before reaching it, so a required action
// (e.g. "raise the lift") is never silently skipped.
void flush_trigger(const MotionOptions &opts, bool &fired) {
	if (!fired && opts.on_trigger && opts.trigger_at >= 0.0) {
		fired = true;
		opts.on_trigger();
	}
}

// Core turn: drive the continuous heading to `target` (degrees).
bool turn_to_continuous(double target, double default_power, const MotionOptions &opts) {
	target_heading = target;  // even if the turn fails, later drives aim at the intended heading

	const double start = current_heading();
	bool fired = false;
	if (!std::isfinite(start)) {
		stop_drive();
		flush_trigger(opts, fired);
		return false;
	}

	const double max_power = std::clamp(opts.max_power > 0.0 ? opts.max_power : default_power, 1.0, 127.0);
	const std::uint32_t timeout = scaled_timeout(opts.timeout_ms, TURN_TIMEOUT_BASE_MS,
	                                             TURN_TIMEOUT_MS_PER_DEGREE, target - start,
	                                             TURN_PID_TIMEOUT_MS);

	Pid pid(TURN_PID_KP, TURN_PID_KI, TURN_PID_KD, TURN_PID_MAX_INTEGRAL_OUTPUT,
	        TURN_PID_INTEGRAL_ZONE_DEGREES, target - start);

	const std::uint32_t start_time = pros::millis();
	std::uint32_t previous_time = start_time;
	std::uint32_t settled_since = 0, stalled_since = 0;
	bool settling = false, stalling = false;
	SpeedWindow rate_window(start_time, start);
	last_forward = 0.0;

	while (pros::millis() - start_time < timeout) {
		if (cancel_requested()) {
			stop_drive();
			return false;
		}
		const std::uint32_t now = pros::millis();
		const double dt = std::max((now - previous_time) / 1000.0, 0.001);
		previous_time = now;

		const double heading = current_heading();
		if (!std::isfinite(heading)) {
			stop_drive();
			flush_trigger(opts, fired);
			return false;
		}
		const double error = target - heading;
		rate_window.update(now, heading);
		maybe_trigger(opts, std::fabs(heading - start), fired);

		// Chained exit: hand off to the next motion while still rotating.
		if (opts.exit_early > 0.0 && std::fabs(error) <= opts.exit_early) {
			flush_trigger(opts, fired);
			return true;
		}

		if (std::fabs(error) <= TURN_TOLERANCE_DEGREES) {
			stop_drive();
			pid.previous_error = error;
			if (!settling) {
				settled_since = now;
				settling = true;
			} else if (now - settled_since >= TURN_PID_SETTLE_TIME_MS) {
				flush_trigger(opts, fired);
				return true;
			}
		} else {
			settling = false;
			double out = std::clamp(pid.step(error, dt), -max_power, max_power);
			out = apply_min_power(out, TURN_MIN_POWER);
			const int power = static_cast<int>(std::lround(out));
			set_drive_power(power, -power);

			// Stall: not rotating although we are commanding it to.
			if (now - start_time > STALL_GRACE_MS && rate_window.speed < STALL_SPEED_DEGREES_PER_SEC) {
				if (!stalling) {
					stalled_since = now;
					stalling = true;
				} else if (now - stalled_since >= STALL_TIME_MS) {
					break;
				}
			} else {
				stalling = false;
			}
		}
		pros::delay(LOOP_MS);
	}

	stop_drive();
	flush_trigger(opts, fired);
	return false;
}

}  // namespace

// =======================================
// ODOMETRY
// =======================================

void odom_step() {
	if (pose_request_pending.load(std::memory_order_acquire)) {
		odom.pose = pose_request;
		rebase_pending = true;  // re-anchor the IMU to the requested heading
		pose_request_pending.store(false, std::memory_order_release);
	}

	double dl = side_delta_inches(left_main_mg, prev_motor_left);
	double dr = side_delta_inches(right_main_mg, prev_motor_right);
	const double imu_h = imu_heading();
	const double prev_h = odom.pose.heading;

	// Heading change this step: from the IMU, or from the wheels while it is out.
	double h;
	if (std::isfinite(imu_h)) {
		if (rebase_pending || imu_was_lost || std::fabs(imu_h - prev_h) > IMU_JUMP_DEGREES) {
			// set_pose(), first sample, IMU back after a dropout/reboot (any size), or an
			// impossible jump: re-anchor the IMU so it continues from the current heading.
			heading_offset += prev_h - imu_h;
			h = prev_h;
			rebase_pending = false;
		} else {
			h = imu_h;
		}
		imu_was_lost = false;
		odom.pose_valid = true;
	} else {
		imu_was_lost = true;
		h = (odom.pose_valid && std::isfinite(dl) && std::isfinite(dr))
			? prev_h + (dl - dr) / DRIVE_TRACK_WIDTH_INCHES / RAD_PER_DEG  // clockwise positive
			: prev_h;
	}
	const double dtheta_rad = (h - prev_h) * RAD_PER_DEG;

	// A side with no readable encoder is rebuilt from the other side and the turn:
	// left - right = track_width * dtheta (clockwise positive).
	if (!std::isfinite(dl) && std::isfinite(dr)) dl = dr + DRIVE_TRACK_WIDTH_INCHES * dtheta_rad;
	if (!std::isfinite(dr) && std::isfinite(dl)) dr = dl - DRIVE_TRACK_WIDTH_INCHES * dtheta_rad;
	odom.sides_valid = std::isfinite(dl) && std::isfinite(dr);

	if (odom.sides_valid) {
		odom.total_left_in += dl;
		odom.total_right_in += dr;
		const double d_center = (dl + dr) / 2.0;
		// Average heading over the step (second-order accurate on arcs).
		const double mid = (prev_h + h) / 2.0 * RAD_PER_DEG;
		odom.pose.x += d_center * std::sin(mid);
		odom.pose.y += d_center * std::cos(mid);
	}
	odom.pose.heading = h;
	publish(odom);
}

void start_odometry() {
	static bool started = false;
	if (started) return;
	started = true;
	pros::Task odom_task([] {
		while (true) {
			odom_step();
			pros::delay(LOOP_MS);
		}
	}, "odometry");
}

// Handed to the odometry task (the only writer). Waits briefly until it has been
// applied, so the next motion already sees the new pose. If the IMU cannot be read
// right now, the heading frame re-anchors on its next good sample.
void set_pose(double x, double y, double heading_deg) {
	pose_request = Pose{x, y, heading_deg};
	pose_request_pending.store(true, std::memory_order_release);
	target_heading = heading_deg;
	const std::uint32_t start = pros::millis();
	while (pose_request_pending.load(std::memory_order_acquire) && pros::millis() - start < 50) {
		pros::delay(1);
	}
}

Pose get_pose() {
	return read_snapshot().pose;
}

double get_target_heading() {
	return target_heading;
}

void sync_target_heading() {
	const double h = current_heading();
	if (std::isfinite(h)) target_heading = h;
}

// =======================================
// LOW LEVEL
// =======================================

void set_drive_power(int left_power, int right_power) {
	const int clamped_left = std::clamp(left_power, -127, 127);
	const int clamped_right = std::clamp(right_power, -127, 127);

	left_main_mg.move(clamped_left);
	support_left.move(clamped_left);

	right_main_mg.move(clamped_right);
	support_right.move(clamped_right);
}

// =======================================
// DRIVER CONTROL
// =======================================

double driver_curve(double stick, double expo) {
	const double deadband = std::clamp(static_cast<double>(DRIVER_DEADBAND), 0.0, 126.0);
	const double magnitude = std::fabs(stick);
	if (!std::isfinite(stick) || magnitude <= deadband) return 0.0;
	// Rescale what is left after the deadband to 0..1, so output starts at 0 instead of jumping.
	const double s = std::min((magnitude - deadband) / (127.0 - deadband), 1.0);
	// Blend of linear and cubic: slope (1 - k) at center for fine aiming, 1.0 at full stick.
	const double k = std::clamp(expo, 0.0, 1.0);
	const double out = (1.0 - k) * s + k * s * s * s;
	return stick < 0.0 ? -out : out;
}

DrivePowers driver_arcade_powers(float dir, float turn, float speed) {
	const double forward = driver_curve(dir, DRIVER_FORWARD_EXPO);
	const double rotate = driver_curve(turn, DRIVER_TURN_EXPO) * DRIVER_TURN_SCALE;
	double left = forward + rotate;
	double right = forward - rotate;
	// Desaturate: keep the left/right ratio instead of clipping one side at full power.
	const double peak = std::max(std::fabs(left), std::fabs(right));
	if (peak > 1.0) {
		left /= peak;
		right /= peak;
	}
	const double scale = 127.0 * std::clamp(static_cast<double>(speed), 0.0, 1.0);
	return DrivePowers{static_cast<int>(std::lround(left * scale)),
	                   static_cast<int>(std::lround(right * scale))};
}

void arcade_drive_offset(float dir, float turn, float speed) {
	const DrivePowers p = driver_arcade_powers(dir, turn, speed);
	set_drive_power(p.left, p.right);
}

void stop_drive() {
	last_forward = 0.0;
	left_main_mg.brake();
	right_main_mg.brake();
	support_left.brake();
	support_right.brake();
}

void drive_timed(int left_power, int right_power, std::uint32_t duration_ms) {
	const std::uint32_t start = pros::millis();
	while (!cancel_requested() && pros::millis() - start < duration_ms) {
		set_drive_power(left_power, right_power);
		pros::delay(LOOP_MS);
	}
	stop_drive();
}

void set_motion_cancel_check(bool (*check)()) {
	cancel_check = check;
}

void clear_motion_cancel() {
	cancel_latched = false;
}

bool motion_cancelled() {
	return cancel_latched.load();
}

// =======================================
// TURNS
// =======================================

bool turn_to_angle(double target_heading_deg, const MotionOptions &opts) {
	const double current = current_heading();
	if (!std::isfinite(current)) {
		stop_drive();
		bool fired = false;
		flush_trigger(opts, fired);
		return false;
	}
	// Shortest way round to the requested field heading.
	return turn_to_continuous(current + wrap_angle_180(target_heading_deg - current),
	                          TURN_PID_MAX_POWER, opts);
}

bool turn_to_angle(double target_heading_deg, double max_power) {
	MotionOptions opts;
	opts.max_power = max_power;
	return turn_to_angle(target_heading_deg, opts);
}

// Relative to the TARGET heading, not the measured one, so turn errors do not add up.
bool turn_relative(double delta_degrees, const MotionOptions &opts) {
	return turn_to_continuous(target_heading + delta_degrees, TURN_PID_MAX_POWER, opts);
}

bool turn_relative(double delta_degrees, double max_power) {
	MotionOptions opts;
	opts.max_power = max_power;
	return turn_relative(delta_degrees, opts);
}

bool turn_to_point(double x, double y, bool reverse, const MotionOptions &opts) {
	const Pose p = get_pose();
	double angle = std::atan2(x - p.x, y - p.y) / RAD_PER_DEG;
	if (reverse) angle += 180.0;
	return turn_to_angle(angle, opts);
}

// =======================================
// STRAIGHT DRIVE
// =======================================

bool drive_distance(double inches, const MotionOptions &opts) {
	const double max_power_in = opts.max_power > 0.0 ? opts.max_power : DRIVE_PID_MAX_POWER;
	const SideReading start_sides = read_sides();
	const double hold_heading = target_heading;

	if (!std::isfinite(inches) || !std::isfinite(max_power_in) ||
	    !std::isfinite(travel_since(start_sides, start_sides)) || !std::isfinite(current_heading())) {
		stop_drive();
		bool fired = false;
		flush_trigger(opts, fired);
		return false;
	}

	const double power_limit = std::clamp(max_power_in, 1.0, 127.0);
	const std::uint32_t timeout = scaled_timeout(opts.timeout_ms, DRIVE_TIMEOUT_BASE_MS,
	                                             DRIVE_TIMEOUT_MS_PER_INCH, inches,
	                                             DRIVE_PID_TIMEOUT_MS);
	const double direction = inches >= 0.0 ? 1.0 : -1.0;

	Pid pid(DRIVE_PID_KP, DRIVE_PID_KI, DRIVE_PID_KD, DRIVE_PID_MAX_INTEGRAL_OUTPUT,
	        DRIVE_PID_INTEGRAL_ZONE_INCHES, inches);
	double previous_heading_error = 0.0;
	double heading_derivative = 0.0;
	bool first_loop = true;

	const std::uint32_t start_time = pros::millis();
	std::uint32_t previous_time = start_time;
	std::uint32_t settled_since = 0, stalled_since = 0;
	bool settling = false, stalling = false, fired = false;
	SpeedWindow speed_window(start_time, 0.0);
	std::uint32_t distance_settled_since = 0;
	bool in_distance_band = false;

	while (pros::millis() - start_time < timeout) {
		if (cancel_requested()) {
			stop_drive();
			return false;
		}
		const std::uint32_t now = pros::millis();
		const double dt = std::max((now - previous_time) / 1000.0, 0.001);
		previous_time = now;

		const double position = travel_since(start_sides, read_sides());
		const double heading = current_heading();
		if (!std::isfinite(position) || !std::isfinite(heading)) {
			stop_drive();
			flush_trigger(opts, fired);
			return false;
		}

		const double error = inches - position;
		const double heading_error = hold_heading - heading;
		speed_window.update(now, position);
		maybe_trigger(opts, position * direction, fired);

		// Chained exit: within the band, or already past the target.
		if (opts.exit_early > 0.0 &&
		    (std::fabs(error) <= opts.exit_early || error * direction < 0.0)) {
			flush_trigger(opts, fired);
			return true;
		}

		const bool distance_settled = std::fabs(error) <= DRIVE_TOLERANCE_INCHES;
		const bool heading_settled = std::fabs(heading_error) <= 2.0;
		if (distance_settled && !in_distance_band) distance_settled_since = now;
		in_distance_band = distance_settled;

		// Distance is done but the heading is still a little off: give the in-place
		// correction a short window, then finish anyway. The next motion aims at the
		// target heading, so nothing is lost, and the drive never sits until timeout.
		if (distance_settled && !heading_settled &&
		    now - distance_settled_since >= DRIVE_HEADING_ONLY_LIMIT_MS) {
			stop_drive();
			flush_trigger(opts, fired);
			return true;
		}

		if (distance_settled && heading_settled) {
			stop_drive();
			pid.integral = 0.0;
			pid.previous_error = error;
			previous_heading_error = heading_error;
			if (!settling) {
				settled_since = now;
				settling = true;
			}
			if (now - settled_since >= DRIVE_PID_SETTLE_TIME_MS) {
				flush_trigger(opts, fired);
				return true;
			}
			pros::delay(LOOP_MS);
			continue;
		}
		settling = false;

		// Distance PID (+ friction floor + launch slew)
		double forward = 0.0;
		if (!distance_settled) {
			forward = apply_min_power(pid.step(error, dt), DRIVE_MIN_POWER);
			forward = std::clamp(forward, -power_limit, power_limit);
			// Slew from the current command, or from 0 when reversing direction.
			const double base = forward * last_forward > 0.0 ? last_forward : 0.0;
			if (std::fabs(forward) > std::fabs(base)) {
				forward = std::clamp(forward, base - DRIVE_SLEW_PER_10MS, base + DRIVE_SLEW_PER_10MS);
			}
		} else {
			pid.integral = 0.0;
			pid.previous_error = error;
		}
		last_forward = forward;

		// Heading PD (no derivative on the first loop: there is no previous sample yet)
		heading_derivative = first_loop ? 0.0
			: 0.5 * heading_derivative + 0.5 * (heading_error - previous_heading_error) / dt;
		previous_heading_error = heading_error;
		first_loop = false;
		const double correction_limit = std::min<double>(HEADING_MAX_CORRECTION, power_limit);
		double correction = std::clamp(
			HEADING_PID_KP * heading_error + HEADING_PID_KD * heading_derivative,
			-correction_limit, correction_limit);
		// Pivoting in place needs at least the turn friction floor, or it cannot move.
		if (distance_settled) correction = apply_min_power(correction, TURN_MIN_POWER);

		double left_power = forward + correction;
		double right_power = forward - correction;
		const double peak = std::max(std::fabs(left_power), std::fabs(right_power));
		if (peak > power_limit) {
			const double scale = power_limit / peak;
			left_power *= scale;
			right_power *= scale;
		}
		set_drive_power(static_cast<int>(std::lround(left_power)),
		                static_cast<int>(std::lround(right_power)));

		// Stall: pushing but not moving (wall, Goal, another robot).
		// Not counted in the final creep near the target, so it cannot cut accuracy.
		if (now - start_time > STALL_GRACE_MS &&
		    std::fabs(error) > 2.0 * DRIVE_TOLERANCE_INCHES &&
		    speed_window.speed < STALL_SPEED_INCHES_PER_SEC) {
			if (!stalling) {
				stalled_since = now;
				stalling = true;
			} else if (now - stalled_since >= STALL_TIME_MS) {
				break;
			}
		} else {
			stalling = false;
		}

		pros::delay(LOOP_MS);
	}

	stop_drive();
	flush_trigger(opts, fired);
	return false;
}

bool drive_forward_inches(double inches, double max_power) {
	MotionOptions opts;
	opts.max_power = max_power;
	return drive_distance(inches, opts);
}

bool drive_to_point(double x, double y, bool reverse, const MotionOptions &opts) {
	const Pose start = get_pose();
	// Very close targets: atan2 of a tiny offset is noise, so just drive the distance.
	if (std::hypot(x - start.x, y - start.y) > 2.0) {
		MotionOptions turn_opts;
		turn_opts.max_power = TURN_PID_MAX_POWER;
		turn_to_point(x, y, reverse, turn_opts);  // a turn that ends a little short is still worth driving
	}
	const Pose p = get_pose();
	const double distance = std::hypot(x - p.x, y - p.y);
	return drive_distance(reverse ? -distance : distance, opts);
}
