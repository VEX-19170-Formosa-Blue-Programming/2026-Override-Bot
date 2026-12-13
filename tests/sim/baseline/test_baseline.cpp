// Same physics, ORIGINAL code (snapshot of branch main in tests/sim/baseline/src).
// Informational only: probes print PASS/WARN and never fail the build.
#include "../check.hpp"
#include "../sim.hpp"

#include "drivetrain.h"
#include "globals.h"
#include "intake.h"

#include <cmath>
#include <cstdio>

// The original routines and their helpers, extracted verbatim from main.cpp.
#include "main_routines.inc"

// main_routines.inc's LCD callback refers to autonomous(); never called here.
extern "C" void autonomous(void) {}

using check::probe;

namespace {

void fresh(double left_gain = 1.0, double right_gain = 1.0) {
	stop_drive();
	sim::reset_config();
	sim::config().left_gain = left_gain;
	sim::config().right_gain = right_gain;
	pros::delay(300);
	sim::place_robot(0.0, 0.0, 0.0);
	pros::delay(20);
}

std::uint32_t run_routine(int i) {
	const std::uint32_t t0 = pros::millis();
	switch (i) {  // same switch as main's autonomous()
		case 0: auton_safe_preload(); break;
		case 1: auton_quadrant_goal_and_toggle(1.0); break;
		case 2: auton_quadrant_goal_and_toggle(-1.0); break;
		case 3: auton_awp_two_goal_split(); break;
		case 4: auton_skills(); break;
		default: break;
	}
	stop_drive();
	control_intake(0);
	return pros::millis() - t0;
}

}  // namespace

int main() {
	std::printf("=== sim baseline: original code (main) ===\n");
	lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	initialize_lift();
	left_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	right_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	imu_sensor.reset(true);
	imu_sensor.tare_rotation();

	std::printf("\n1. drive_forward_inches(24)\n");
	fresh();
	std::uint32_t t0 = pros::millis();
	bool ok = drive_forward_inches(24.0);
	probe(ok && std::fabs(sim::state().y - 24.0) <= DRIVE_TOLERANCE_INCHES, "drive 24", "ok=%d y=%.3f %u ms", ok,
	      sim::state().y, pros::millis() - t0);
	std::printf("TIMING_T old drive24 %u\n", pros::millis() - t0);

	std::printf("\n2. 4 x turn_relative(90), left 3%% weak\n");
	fresh(0.97, 1.0);
	t0 = pros::millis();
	for (int i = 0; i < 4; ++i) turn_relative(90.0);
	const std::uint32_t t_turns = pros::millis() - t0;
	pros::delay(300);
	probe(std::fabs(sim::state().heading_deg - 360.0) < 3.0, "heading error vs 360", "err=%.2f deg, %u ms",
	      sim::state().heading_deg - 360.0, t_turns);

	std::printf("\n3. 48\" straight, left 3%% weak\n");
	fresh(0.97, 1.0);
	t0 = pros::millis();
	ok = drive_forward_inches(48.0);
	pros::delay(300);
	probe(std::fabs(sim::state().x) < 1.0, "lateral drift", "x=%.3f, ok=%d, %u ms", sim::state().x, ok,
	      pros::millis() - t0 - 300);

	std::printf("\n5. drive 24\" into a wall at 10\"\n");
	fresh();
	sim::config().wall_y = 10.0;
	t0 = pros::millis();
	ok = drive_forward_inches(24.0);
	probe(!ok && pros::millis() - t0 < 1500, "stall exits early", "ok=%d, %u ms", ok, pros::millis() - t0);
	sim::config().wall_y = 1e9;

	std::printf("\n7. lift\n");
	lift_to_position(0.0);
	t0 = pros::millis();
	ok = lift_to_position(45.0);
	probe(ok, "lift_to_position(45)", "ok=%d, %u ms, at %.2f deg", ok, pros::millis() - t0, sim::state().lift_deg);
	t0 = pros::millis();
	ok = lift_to_position(12.0);
	probe(ok, "lift_to_position(12) from 45", "ok=%d, %u ms, at %.2f deg", ok, pros::millis() - t0,
	      sim::state().lift_deg);

	std::printf("\n8. auton routines end-to-end\n");
	for (int i = 0; i < 5; ++i) {
		fresh();
		lift_to_position(0.0);
		sim::place_robot(0.0, 0.0, 0.0);
		const std::uint32_t t = run_routine(i);
		std::printf("  routine %d: %u ms, true end (%.1f,%.1f,%.1f)\n", i, t, sim::state().x, sim::state().y,
		            sim::state().heading_deg);
		std::printf("TIMING old %d %u %.2f %.2f %.2f\n", i, t, sim::state().x, sim::state().y,
		            sim::state().heading_deg);
	}
	check::summary("baseline (informational)");
	return 0;
}
