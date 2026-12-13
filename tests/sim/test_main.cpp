// Simulation tests for the CURRENT code in src/ (drivetrain, intake/lift, auton, globals).
#include <cstring>
#include "check.hpp"
#include "sim.hpp"

#include "auton.h"
#include "drivetrain.h"
#include "globals.h"
#include "intake.h"
#include "motor_temp.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

using check::expect;

namespace {

double true_lateral() { return sim::state().x; }

// Fresh world for a test: tuned physics, robot placed at the origin, motion state synced.
void fresh(double left_gain = 1.0, double right_gain = 1.0) {
	stop_drive();
	sim::reset_config();
	sim::config().left_gain = left_gain;
	sim::config().right_gain = right_gain;
	pros::delay(300);  // let the robot stop
	sim::place_robot(0.0, 0.0, 0.0);
	pros::delay(20);
	set_pose(0.0, 0.0, 0.0);
}

void lift_home() {
	lift_set_target(0.0);
	lift_wait(3000);
}

void robot_init() {
	lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	left_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	right_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	support_left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	support_right.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	const bool lift_ok = initialize_lift();
	imu_sensor.reset(true);
	imu_sensor.tare_rotation();
	set_pose(0.0, 0.0, 0.0);
	start_odometry();
	// The background tasks are replaced by hooks inside pros::delay().
	sim::set_hooks([] { odom_step(); lift_step(); }, [] {});
	expect(lift_ok && lift_limits_configured(), "init: lift initialised", "tasks created=%d",
	       pros::Task::created_count);
}

// ------------------------------------------------------------------------- tests

void test_drive_24() {
	std::printf("\n1. drive_forward_inches(24)\n");
	fresh();
	const std::uint32_t t0 = pros::millis();
	const bool ok = drive_forward_inches(24.0);
	const std::uint32_t dt = pros::millis() - t0;
	const double at_return = sim::state().y;
	pros::delay(300);
	const double at_rest = sim::state().y;
	expect(ok, "returns true", "ok=%d", ok);
	expect(std::fabs(at_return - 24.0) <= DRIVE_TOLERANCE_INCHES, "within DRIVE_TOLERANCE_INCHES at return",
	       "y=%.3f (rest %.3f, tol %.2f)", at_return, at_rest, DRIVE_TOLERANCE_INCHES);
	expect(dt < 2000, "time < 2000 ms", "%u ms", dt);
}

void test_turn_accumulation() {
	std::printf("\n2. 4 x turn_relative(90) with left side 3%% weak\n");
	fresh(0.97, 1.0);
	bool all_ok = true;
	const std::uint32_t t0 = pros::millis();
	for (int i = 0; i < 4; ++i) {
		const bool ok = turn_relative(90.0);
		all_ok = all_ok && ok;
		std::printf("     turn %d: true heading %.2f, returned %d\n", i + 1, sim::state().heading_deg, ok);
	}
	const std::uint32_t dt = pros::millis() - t0;
	pros::delay(300);
	const double err = sim::state().heading_deg - 360.0;
	expect(all_ok, "all turns return true", "total %u ms", dt);
	expect(std::fabs(err) < 3.0, "final heading error vs 360 < 3 deg", "err=%.2f deg", err);
}

void test_straight_drift() {
	std::printf("\n3. 48\" straight drive, left side 3%% weak\n");
	fresh(0.97, 1.0);
	double max_lat = 0.0;
	// Sample the lateral offset during the drive via a temporary 10 ms hook.
	sim::set_hooks([&] { odom_step(); lift_step(); max_lat = std::max(max_lat, std::fabs(true_lateral())); },
	               [] {});
	const std::uint32_t t0 = pros::millis();
	const bool ok = drive_forward_inches(48.0);
	const std::uint32_t dt = pros::millis() - t0;
	sim::set_hooks([] { odom_step(); lift_step(); }, [] {});
	pros::delay(300);
	expect(ok, "returns true", "%u ms, y=%.2f", dt, sim::state().y);
	expect(std::fabs(true_lateral()) < 1.0, "final lateral drift < 1\"", "x=%.3f in (max during %.3f), heading %.2f",
	       true_lateral(), max_lat, sim::state().heading_deg);
}

void test_chained() {
	std::printf("\n4. chained drive (exit_early) vs settled drive\n");
	fresh();
	std::uint32_t t0 = pros::millis();
	MotionOptions settled;
	settled.max_power = 80.0;
	drive_distance(24.0, settled);
	const std::uint32_t t_settled = pros::millis() - t0;

	fresh();
	MotionOptions chained;
	chained.max_power = 80.0;
	chained.exit_early = 1.5;
	const int brakes_before = left_main_mg.brake_count + right_main_mg.brake_count;
	t0 = pros::millis();
	const bool ok = drive_distance(24.0, chained);
	const std::uint32_t t_chained = pros::millis() - t0;
	const int brakes = left_main_mg.brake_count + right_main_mg.brake_count - brakes_before;
	const double speed = (sim::state().v_left + sim::state().v_right) / 2.0;
	const bool still_powered = !left_main_mg.braked && !right_main_mg.braked;
	stop_drive();
	expect(ok, "chained returns true", "y=%.2f at return", sim::state().y);
	expect(still_powered && brakes == 0, "no brake on chained exit", "brake calls=%d, speed=%.1f in/s", brakes, speed);
	expect(speed > 5.0, "robot still rolling at hand-off", "%.1f in/s", speed);
	expect(t_chained < t_settled, "chained faster than settled", "chained %u ms vs settled %u ms", t_chained, t_settled);
}

void test_stall() {
	std::printf("\n5. drive 24\" into a wall at 10\"\n");
	fresh();
	sim::config().wall_y = 10.0;
	const std::uint32_t t0 = pros::millis();
	const bool ok = drive_forward_inches(24.0);
	const std::uint32_t dt = pros::millis() - t0;
	const std::uint32_t scaled = static_cast<std::uint32_t>(DRIVE_TIMEOUT_BASE_MS + DRIVE_TIMEOUT_MS_PER_INCH * 24.0);
	expect(!ok, "returns false", "ok=%d, y=%.2f", ok, sim::state().y);
	expect(dt + 150 < std::min<std::uint32_t>(scaled, DRIVE_PID_TIMEOUT_MS),
	       "ends by stall detection, well before timeout", "%u ms (scaled timeout %u, cap %u)", dt, scaled,
	       DRIVE_PID_TIMEOUT_MS);
	sim::config().wall_y = 1e9;
}

void test_odometry() {
	std::printf("\n6. odometry vs true pose (left side 3%% weak)\n");
	fresh(0.97, 1.0);
	for (int i = 0; i < 4; ++i) {
		drive_forward_inches(24.0, 90.0);
		turn_relative(90.0, 90.0);
	}
	pros::delay(200);
	Pose p = get_pose();
	double err = std::hypot(p.x - sim::state().x, p.y - sim::state().y);
	expect(err < 1.0, "square 24\": odom matches truth < 1\"", "odom (%.2f,%.2f) true (%.2f,%.2f) err %.3f", p.x,
	       p.y, sim::state().x, sim::state().y, err);

	fresh(0.97, 1.0);
	odom_out_and_back_test();
	pros::delay(200);
	p = get_pose();
	err = std::hypot(p.x - sim::state().x, p.y - sim::state().y);
	expect(err < 1.0, "out-and-back: odom matches truth < 1\"", "odom (%.2f,%.2f) true (%.2f,%.2f) err %.3f", p.x,
	       p.y, sim::state().x, sim::state().y, err);
	std::printf("     out-and-back true end distance from start: %.2f in\n",
	            std::hypot(sim::state().x, sim::state().y));
}

void test_lift() {
	std::printf("\n7. lift\n");
	lift_home();
	std::uint32_t t0 = pros::millis();
	const bool ok = lift_to_position(45.0);
	const std::uint32_t dt = pros::millis() - t0;
	pros::delay(300);
	expect(ok, "lift_to_position(45) returns true", "%u ms, pos %.2f (rest %.2f true)", dt, get_lift_position(),
	       sim::state().lift_deg);
	expect(std::fabs(sim::state().lift_deg - 45.0) <= 3.0, "lift at rest within 3 deg of 45", "%.2f deg",
	       sim::state().lift_deg);

	t0 = pros::millis();
	lift_set_target(10.0);
	const std::uint32_t call_ms = pros::millis() - t0;
	expect(call_ms == 0 && !lift_at_target(), "lift_set_target is non-blocking", "call took %u ms", call_ms);
	pros::delay(100);
	expect(sim::state().lift_deg < 44.0, "arm moves while caller does other work", "%.2f deg after 100 ms",
	       sim::state().lift_deg);
	const bool waited = lift_wait(3000);
	expect(waited && std::fabs(sim::state().lift_deg - 10.0) <= 3.0, "lift_wait settles at 10", "%.2f deg, %u ms",
	       sim::state().lift_deg, pros::millis() - t0);
}

void test_autons() {
	std::printf("\n8. auton routines end-to-end\n");
	for (int i = 0; i < NUM_AUTONS; ++i) {
		fresh();
		lift_home();
		sim::place_robot(0.0, 0.0, 0.0);
		const std::uint32_t t = run_auton_routine(i);
		const Pose p = get_pose();
		const bool skills = std::strstr(AUTON_NAMES[i], "Skills") != nullptr;
		const std::uint32_t limit = skills ? 60000 : 15000;
		expect(t < limit, AUTON_NAMES[i], "%u ms (limit %u); true end (%.1f,%.1f,%.1f) odom (%.1f,%.1f)", t, limit,
		       sim::state().x, sim::state().y, sim::state().heading_deg, p.x, p.y);
		std::printf("TIMING new %d %u %.2f %.2f %.2f\n", i, t, sim::state().x, sim::state().y,
		            sim::state().heading_deg);
	}
}

// The fixed match routine (no selector): it must be a real routine that ends inside
// the 15 s autonomous period, since nothing on the robot can change it at an event.
void test_fixed_routine() {
	std::printf("\n8b. fixed match routine (AUTON_ROUTINE)\n");
	expect(AUTON_ROUTINE >= 0 && AUTON_ROUTINE < NUM_AUTONS, "AUTON_ROUTINE in range", "%d", AUTON_ROUTINE);
	if (AUTON_ROUTINE < 0 || AUTON_ROUTINE >= NUM_AUTONS) return;
	fresh();
	lift_home();
	sim::place_robot(0.0, 0.0, 0.0);
	const std::uint32_t t = run_auton_routine(AUTON_ROUTINE);
	const bool skills = std::strstr(AUTON_NAMES[AUTON_ROUTINE], "Skills") != nullptr;
	expect(skills || t < 15000, "AUTON_ROUTINE finishes in the 15 s period", "%s: %u ms",
	       AUTON_NAMES[AUTON_ROUTINE], t);
}

// Routine 8 (Wall Preload) is a straight line: it must end square to where it zeroed
// at the wall, the scoring distance minus the back-off out (22 - 8 = 14 in, claw-first
// is -y), even with mismatched sides. Update -14.0 if WALL_TO_GOAL_IN changes.
// (The sim has no wall, so the squaring push itself is not modelled.)
void test_wall_preload() {
	std::printf("\n8c. wall preload (routine 8)\n");
	for (const double gain : {1.0, 0.94}) {
		fresh(gain, 1.0);
		lift_home();
		sim::place_robot(0.0, 0.0, 0.0);
		const std::uint32_t t = run_auton_routine(8);
		const Pose p = get_pose();  // relative to the zero taken after the wall push
		char name[64];
		std::snprintf(name, sizeof name, "wall preload straight (left gain %.2f)", gain);
		expect(std::fabs(p.x) < 0.5 && std::fabs(p.heading) < 1.5 && std::fabs(p.y - -14.0) < 1.0 && t < 15000, name,
		       "end (%.2f,%.2f) h %.2f, %u ms", p.x, p.y, p.heading, t);
	}
}

// Extra probes beyond the brief: harsher conditions the robot will meet.
void test_robustness() {
	std::printf("\n9. robustness probes\n");

	// Short and reverse drives must settle too (min-power floor vs deadband).
	for (const double d : {3.0, -10.0}) {
		fresh();
		const std::uint32_t t0 = pros::millis();
		const bool ok = drive_forward_inches(d);
		const std::uint32_t dt = pros::millis() - t0;
		char name[64];
		std::snprintf(name, sizeof name, "drive %.0f\" settles", d);
		expect(ok && std::fabs(sim::state().y - d) <= DRIVE_TOLERANCE_INCHES + 0.1, name, "y=%.2f, %u ms",
		       sim::state().y, dt);
	}

	// Small turn (just above tolerance) must not stall below the friction floor.
	fresh();
	{
		const bool ok = turn_relative(4.0);
		expect(ok && std::fabs(sim::state().heading_deg - 4.0) <= TURN_TOLERANCE_DEGREES + 0.5,
		       "turn_relative(4) settles", "heading %.2f", sim::state().heading_deg);
	}

	// 6% mismatch: heading still does not accumulate over 8 quarter turns.
	fresh(0.94, 1.0);
	for (int i = 0; i < 8; ++i) turn_relative(i % 2 ? -90.0 : 90.0);
	pros::delay(300);
	expect(std::fabs(sim::state().heading_deg) < 3.0, "8 alternating turns, 6% mismatch", "end heading %.2f",
	       sim::state().heading_deg);

	// One left drive motor unplugged mid-run: drive still completes on the rest.
	fresh();
	left_main_mg.fault_ = {true, false};
	{
		const bool ok = drive_forward_inches(24.0);
		expect(ok && std::fabs(sim::state().y - 24.0) <= 1.0, "drive with one encoder unplugged", "y=%.2f ok=%d",
		       sim::state().y, ok);
	}
	left_main_mg.fault_.clear();

	// Heavier arm (double gravity sag): lift_to_position(45) still finishes before its timeout.
	lift_home();
	sim::config().lift_gravity_deg_s = 30.0;
	{
		const std::uint32_t t0 = pros::millis();
		const bool ok = lift_to_position(45.0);
		const std::uint32_t dt = pros::millis() - t0;
		// Sensitivity probe (gravity value is a guess): a P-only lift with a 12-power floor
		// cannot out-pull a heavy arm, so it times out instead of settling.
		check::probe(ok, "lift_to_position(45) with 2x gravity", "%u ms, at %.2f deg", dt, sim::state().lift_deg);
	}
	sim::config().lift_gravity_deg_s = 15.0;
	lift_home();

	// turn_to_angle takes the short way across 0/360.
	fresh();
	turn_relative(-10.0);
	{
		const double before = sim::state().heading_deg;
		turn_to_angle(10.0);
		expect(std::fabs(sim::state().heading_deg - 10.0) <= 2.0 && std::fabs(sim::state().heading_deg - before) < 30.0,
		       "turn_to_angle(10) from -10 goes the short way", "%.2f -> %.2f", before, sim::state().heading_deg);
	}

	// drive_to_point / turn_to_point use the odometry frame (x right, y forward, cw heading).
	fresh(0.97, 1.0);
	{
		const bool ok = drive_to_point(24.0, 24.0);
		const double err = std::hypot(sim::state().x - 24.0, sim::state().y - 24.0);
		expect(ok && err < 1.0, "drive_to_point(24,24)", "true (%.2f,%.2f) h %.1f err %.2f", sim::state().x,
		       sim::state().y, sim::state().heading_deg, err);
		const bool back = drive_to_point(0.0, 0.0, true);
		const double err2 = std::hypot(sim::state().x, sim::state().y);
		expect(back && err2 < 1.0, "drive_to_point(0,0, reverse)", "true (%.2f,%.2f) h %.1f err %.2f",
		       sim::state().x, sim::state().y, sim::state().heading_deg, err2);
	}

	// set_pose with a non-zero heading: the field frame follows it.
	fresh();
	set_pose(10.0, 5.0, 90.0);
	drive_forward_inches(12.0);
	pros::delay(200);
	{
		const Pose p = get_pose();
		expect(std::fabs(p.x - 22.0) < 0.6 && std::fabs(p.y - 5.0) < 0.6, "set_pose(10,5,90) then 12\" forward",
		       "odom (%.2f,%.2f,%.1f)", p.x, p.y, p.heading);
	}

	// trigger_at fires exactly once, near the requested progress.
	fresh();
	{
		int fired = 0;
		double fired_at = -1.0;
		MotionOptions o;
		o.trigger_at = 12.0;
		o.on_trigger = [&] { ++fired; fired_at = sim::state().y; };
		drive_distance(24.0, o);
		expect(fired == 1 && fired_at >= 12.0 && fired_at < 13.5, "trigger_at=12 fires once at ~12\"",
		       "fired %d times at y=%.2f", fired, fired_at);
	}

	// IMU static reboot while the robot faces 90 (raw rotation far from 0): later turns must still land on field headings.
	fresh();
	turn_relative(90.0);
	sim::imu_reboot();
	{
		const bool during = drive_forward_inches(6.0);  // IMU unavailable: should refuse safely
		pros::delay(2100);                              // calibration finishes, rotation restarts at 0
		const bool after = turn_relative(90.0);         // target heading 180
		pros::delay(200);
		check::probe(!during && after && std::fabs(sim::state().heading_deg - 180.0) <= 3.0,
		             "IMU reboot at 90 deg, then turn_relative(90)", "drive during=%d, turn ok=%d, true heading %.2f",
		             during, after, sim::state().heading_deg);
	}

	// Same reboot at a small heading (30 deg < IMU_JUMP_DEGREES): the jump is not detected.
	fresh();
	sim::state().imu_zero = -sim::state().heading_deg * sim::config().imu_scale;  // IMU reads ~0 here, like a match start
	pros::delay(20);
	set_pose(0.0, 0.0, 0.0);
	turn_relative(30.0);
	sim::imu_reboot();
	pros::delay(2100);
	{
		const bool ok = turn_relative(30.0);  // target heading 60
		pros::delay(200);
		check::probe(ok && std::fabs(sim::state().heading_deg - 60.0) <= 3.0,
		             "IMU reboot at 30 deg, then turn_relative(30)", "turn ok=%d, true heading %.2f (want 60)", ok,
		             sim::state().heading_deg);
	}

	expect(pros::Mutex::reentry_count == 0, "no mutex re-taken by its owner", "reentries=%d (contention %d)",
	       pros::Mutex::reentry_count, pros::Mutex::contention_count);
}

// Practice cancel (B in opcontrol): stops the running motion, latches so the rest
// of a test path is skipped, and clears for the next test.
std::uint32_t cancel_at_ms = 0;
void test_motion_cancel() {
	std::printf("\n10. practice cancel\n");
	fresh();
	cancel_at_ms = pros::millis() + 400;
	set_motion_cancel_check([] { return pros::millis() >= cancel_at_ms; });
	clear_motion_cancel();
	const bool ok = drive_forward_inches(48.0);
	const double y_at_cancel = sim::state().y;
	expect(!ok && motion_cancelled() && y_at_cancel < 30.0, "cancel stops a 48\" drive early",
	       "ok=%d y=%.2f", ok, y_at_cancel);
	const std::uint32_t t0 = pros::millis();
	const bool turned = turn_relative(90.0);
	drive_timed(80, 80, 500);
	expect(!turned && pros::millis() - t0 < 30, "latched: later motions return at once", "%u ms",
	       pros::millis() - t0);
	set_motion_cancel_check(nullptr);
	clear_motion_cancel();
	fresh();
	expect(drive_forward_inches(12.0) && !motion_cancelled(), "cleared: next drive runs normally", "y=%.2f",
	       sim::state().y);
}

// Driver mapping: deadband, expo curve, turn scale, desaturation.
void test_driver_controls() {
	std::printf("\n11. driver controls\n");
	const DrivePowers rest = driver_arcade_powers(static_cast<float>(DRIVER_DEADBAND), 0.0f, 1.0f);
	const DrivePowers edge = driver_arcade_powers(static_cast<float>(DRIVER_DEADBAND + 1), 0.0f, 1.0f);
	expect(rest.left == 0 && rest.right == 0 && std::abs(edge.left) <= 2, "deadband: no jump at its edge",
	       "at db %d, just past %d", rest.left, edge.left);
	const DrivePowers full = driver_arcade_powers(127.0f, 0.0f, 1.0f);
	const DrivePowers back = driver_arcade_powers(-127.0f, 0.0f, 1.0f);
	expect(full.left == 127 && full.right == 127 && back.left == -127, "full stick = full power",
	       "fwd %d/%d back %d", full.left, full.right, back.left);
	// Monotonic and finer than linear near center.
	bool monotonic = true;
	int prev = -1;
	for (int x = 0; x <= 127; ++x) {
		const int out = driver_arcade_powers(static_cast<float>(x), 0.0f, 1.0f).left;
		if (out < prev) monotonic = false;
		prev = out;
	}
	const int half = driver_arcade_powers(64.0f, 0.0f, 1.0f).left;
	expect(monotonic && half < 64 && half > 30, "curve monotonic, softer than linear mid-stick",
	       "half stick -> %d", half);
	const DrivePowers spin = driver_arcade_powers(0.0f, 127.0f, 1.0f);
	expect(spin.left == -spin.right && spin.left < 127 && spin.left > 90, "full turn scaled by DRIVER_TURN_SCALE",
	       "%d/%d", spin.left, spin.right);
	// Full throttle + part turn: clipping would give 127 / (127 - 2t), a much wider arc than asked.
	// Desaturated, the right/left ratio is the one the sticks asked for.
	const double t = driver_curve(80.0, DRIVER_TURN_EXPO) * DRIVER_TURN_SCALE;
	const DrivePowers arc = driver_arcade_powers(127.0f, 80.0f, 1.0f);
	const double want_ratio = (1.0 - t) / (1.0 + t);
	const double got_ratio = static_cast<double>(arc.right) / arc.left;
	expect(arc.left == 127 && std::fabs(got_ratio - want_ratio) < 0.02, "full throttle + turn keeps its ratio",
	       "%d/%d ratio %.3f (want %.3f)", arc.left, arc.right, got_ratio, want_ratio);
	const DrivePowers slow = driver_arcade_powers(127.0f, 0.0f, DRIVER_PRECISION_SPEED);
	expect(slow.left == static_cast<int>(std::lround(127.0 * DRIVER_PRECISION_SPEED)), "precision speed scale",
	       "%d", slow.left);
	expect(driver_arcade_powers(NAN, NAN, 1.0f).left == 0, "NaN sticks give zero", "ok");

	// Manual lowering stops at the ground and is slowed near it.
	lift_to_position(40.0);
	pros::delay(200);
	control_lift(-127);
	double peak_rate_low = 0.0;
	for (int i = 0; i < 150; ++i) {  // 1.5 s, far longer than the drop takes
		pros::delay(10);
		if (sim::state().lift_deg < 3.0)
			peak_rate_low = std::max(peak_rate_low, std::fabs(sim::state().lift_rate));
	}
	const double rest_deg = sim::state().lift_deg;
	control_lift(0);
	expect(rest_deg > -1.0 && rest_deg < 2.0, "manual lower stops at the ground", "%.2f deg", rest_deg);
	expect(peak_rate_low < 130.0, "manual lower slowed near the ground (vs 250 unlimited)",
	       "peak %.0f deg/s in the last 3 deg", peak_rate_low);
	control_lift(127);
	pros::delay(150);
	control_lift(0);
	expect(sim::state().lift_deg > 10.0, "raising from the ground is never limited", "%.2f deg",
	       sim::state().lift_deg);
	lift_home();
}

}  // namespace

void test_motor_temp() {
	std::printf("\n12. motor temperature readout\n");
	expect(classify_temp(44.0, false) == TempLevel::Ok && classify_temp(45.0, false) == TempLevel::Warm &&
	           classify_temp(55.0, false) == TempLevel::Hot && classify_temp(30.0, true) == TempLevel::Over &&
	           classify_temp(NAN, false) == TempLevel::NoData,
	       "temperature levels", "ok<45 warm<55 HOT, flag=OVER, no reading=--");

	const int r0 = master.rumbles;
	motor_temp_update(100000, true);  // first call: sample + first motor
	const std::string first = master.rows[2];
	motor_temp_update(101300, true);
	const std::string second = master.rows[2];
	expect(first == "LDrv1 30C ok   " && second == "LDrv2 30C ok   ", "cool motors cycle on row 2",
	       "'%s' then '%s'", first.c_str(), second.c_str());

	lift.sim_temp_c = {40.0, 57.0};  // arm motor 2 (port 6) overheats
	motor_temp_update(102400, true);  // samples, buzzes the driver
	motor_temp_update(103700, true);
	const std::string hot1 = master.rows[2];
	motor_temp_update(105000, true);
	const std::string hot2 = master.rows[2];
	expect(master.rumbles == r0 + 1 && hot1 == "Lift2 57C HOT! " && hot2 == hot1,
	       "hot motor pinned on row 2 + one rumble", "'%s' '%s', rumbles %d", hot1.c_str(), hot2.c_str(),
	       master.rumbles - r0);

	std::string line;
	for (int i = 0; i < 15; ++i) {
		motor_temp_update(106300 + 1300 * i, true);
		if (master.rows[2].size() > line.size()) line = master.rows[2];
	}
	expect(line.size() <= 15, "row fits the 15-char controller line", "'%s'", line.c_str());
	lift.sim_temp_c = {};
}

int main() {
	std::printf("=== sim tests: current src/ ===\n");
	robot_init();
	test_drive_24();
	test_turn_accumulation();
	test_straight_drift();
	test_chained();
	test_stall();
	test_odometry();
	test_lift();
	test_autons();
	test_fixed_routine();
	test_wall_preload();
	test_robustness();
	test_motion_cancel();
	test_driver_controls();
	test_motor_temp();
	return check::summary("current src");
}
