/*
 * TO ADJUST ROBOT SETTINGS, GO TO globals.cpp
 * */

/*
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 * */

// Framework files
#include "main.h"

// Headers
#include "drivetrain.h"
#include "globals.h"
#include "intake.h"
#include "auton.h"
#include "motor_temp.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace {

// ---------------------------------------
// AUTONOMOUS: one fixed routine, no selector.
// The routine is AUTON_ROUTINE in globals.cpp. On a field or competition switch it
// runs when autonomous is enabled. In practice (nothing connected), hold A for
// AUTON_PRACTICE_HOLD_MS to run it once; nothing moves at power-on.
// ---------------------------------------
std::uint32_t last_auton_ms = 0;

int auton_routine() {
	return (AUTON_ROUTINE >= 0 && AUTON_ROUTINE < NUM_AUTONS) ? AUTON_ROUTINE : AUTON_DO_NOTHING;
}

void show_auton_on_lcd() {
	pros::lcd::set_text(0, "VEX V5 Override");
	pros::lcd::print(1, "Auton: %s", AUTON_NAMES[auton_routine()]);
	pros::lcd::set_text(2, "Practice: hold A 1s to run");
}

}  // namespace

/*
 * Runs initialization code
 *
 * All other competition modes are blocked by initialize
 */
void initialize() {

	// MotorGroup::set_brake_mode(mode) only sets motor index 0; *_all sets every motor.
	lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	const bool lift_ok = initialize_lift();
	left_main_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
	right_main_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
	support_left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	support_right.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);

	pros::lcd::initialize();
	pros::lcd::set_text(0, "Calibrating IMU...");

	// Blocking reset ensures full ~2s IMU calibration before auton/opcontrol starts
	const bool imu_ok = imu_sensor.reset(true) == 1;
	imu_sensor.tare_rotation();
	set_pose(0.0, 0.0, 0.0);
	start_odometry();

	show_auton_on_lcd();
	if (!imu_ok) {
		pros::lcd::set_text(6, "IMU FAIL: check port/cable");
	}
	if (!lift_ok) {
		pros::lcd::set_text(4, "LIFT INIT FAILED: arm down?");
		pros::lcd::set_text(5, "Check rotation sensor");
	}
}

void disabled() {
	stop_drive();
	stop_lift();
}

// Runs while disabled on a field/competition switch. Nothing to choose any more:
// the routine is fixed in globals.cpp.
void competition_initialize() {
	show_auton_on_lcd();
}

void autonomous() {
	// Wait briefly if the IMU is still calibrating. get_status() is a bit field and
	// reads 0xFF on error (which also has the CALIBRATING bit set), so a missing or
	// faulted IMU must not count as "calibrating" or auton would idle for 2.5 s.
	std::uint32_t cal_wait = 0;
	while (cal_wait < 2500) {
		const auto status = static_cast<std::uint32_t>(imu_sensor.get_status());
		if (status == static_cast<std::uint32_t>(pros::E_IMU_STATUS_ERROR) ||
		    (status & static_cast<std::uint32_t>(pros::E_IMU_STATUS_CALIBRATING)) == 0) {
			break;
		}
		pros::delay(20);
		cal_wait += 20;
	}

	pros::lcd::set_text(3, "Auton running...");
	last_auton_ms = run_auton_routine(auton_routine());
	pros::lcd::print(3, "Auton complete: %lu ms", static_cast<unsigned long>(last_auton_ms));
}

void opcontrol() {
	pros::lcd::set_text(3, "User-controlled mode initialized");
	constexpr std::uint32_t CONTROLLER_PRINT_GAP_MS = 60;
	std::uint32_t last_lcd_update = 0;
	std::uint32_t last_controller_print = 0;
	bool arm_calibration_warning_shown = false;
	bool rumble_pending = false;
	bool turbo_boost = true;
	std::uint32_t a_held_since = 0;  // when A was first held (0 = not held); practice auton trigger
	stop_lift();  // driver takes over from any automatic lift move

	// Hold B to cancel a running test path (practice only: never fires on a
	// competition switch). B is free since the intake was removed.
	set_motion_cancel_check([] {
		return !pros::competition::is_connected() && master.get_digital(DIGITAL_B);
	});
	clear_motion_cancel();
	// Runs after every test: if B cancelled it, also stop the arm, which the
	// routine may have left moving.
	const auto after_test = [] {
		if (motion_cancelled()) {
			stop_lift();
			pros::lcd::set_text(3, "Test cancelled (B)");
		}
		clear_motion_cancel();
	};

	while (true) {
		// PID testing using D-pad buttons (disabled when connected to competition switch)
		if (!pros::competition::is_connected()) {
			// Each test first aims at the current heading: the driver may have turned the robot.
			if (master.get_digital_new_press(DIGITAL_RIGHT)) {
				sync_target_heading();
				turn_relative(90.0, 90.0);
				after_test();
			}
			else if (master.get_digital_new_press(DIGITAL_LEFT)) {
				sync_target_heading();
				turn_relative(-90.0, 90.0);
				after_test();
			}
			else if (master.get_digital_new_press(DIGITAL_UP)) {
				odom_out_and_back_test();
				after_test();
			}
			else if (master.get_digital_new_press(DIGITAL_DOWN)) {
				sync_target_heading();
				drive_forward_inches(-20.0, 90.0);
				after_test();
			}
		}
		if (master.get_digital_new_press(DIGITAL_Y)) {
			turbo_boost = !turbo_boost;
			rumble_pending = true;  // sent below, through the controller rate limit: "." turbo, "-" precision
		}

		// Handle controller connection status
		if (!master.is_connected()) {
			// Stop everything, not just the drive: the last lift command would
			// otherwise keep running until the radio link comes back.
			stop_drive();
			control_lift(0);
			pros::delay(20);
			continue;
		}

		// Practice auton (never on a field or competition switch): hold A for
		// AUTON_PRACTICE_HOLD_MS. A hold, not a tap, so a bumped button never moves
		// the robot. Hold B to cancel it mid-run. Driver control resumes afterwards.
		if (!pros::competition::is_connected() && master.get_digital(DIGITAL_A)) {
			if (a_held_since == 0) a_held_since = pros::millis();
			if (pros::millis() - a_held_since >= AUTON_PRACTICE_HOLD_MS) {
				a_held_since = 0;
				pros::lcd::set_text(3, "Practice auton running...");
				master.rumble("-");
				clear_motion_cancel();
				last_auton_ms = run_auton_routine(auton_routine());
				pros::lcd::print(3, "Auton done: %lu ms", static_cast<unsigned long>(last_auton_ms));
				after_test();
				while (master.get_digital(DIGITAL_A)) pros::delay(10);  // one run per hold
				last_controller_print = pros::millis();
			}
		} else {
			a_held_since = 0;
		}

		// Get user input
		int dir = master.get_analog(ANALOG_LEFT_Y);
		int turn = master.get_analog(ANALOG_RIGHT_X);
		arcade_drive_offset(dir, turn, turbo_boost ? ROBOT_SPEED : ROBOT_SPEED * DRIVER_PRECISION_SPEED);

		const int lift_power = master.get_digital(DIGITAL_R1) ? 127 :
			master.get_digital(DIGITAL_L1) ? -127 : 0;

		if (master.get_digital_new_press(DIGITAL_R2)) {
			toggle_claw();
		}

		const bool lower_arm = master.get_digital_new_press(DIGITAL_L2);
		// X: automatic raise to the scoring height (the mirror of L2). R1/L1 interrupt it.
		if (master.get_digital_new_press(DIGITAL_X) && lift_power == 0 && !lower_arm) {
			lift_set_target(ARM_UPPER_POSITION_DEGREES - ARM_GROUND_POSITION_DEGREES);
		}

		control_lift(lift_power, lower_arm);

		// The controller accepts one print per ~50 ms and silently drops the rest, so
		// every controller print goes through this gap check.
		const std::uint32_t now = pros::millis();
		const bool controller_free = now - last_controller_print >= CONTROLLER_PRINT_GAP_MS;
		if (controller_free && rumble_pending) {
			master.rumble(turbo_boost ? "." : "-");
			rumble_pending = false;
			last_controller_print = now;
		}
		else if (controller_free && !arm_calibration_warning_shown && !lift_limits_configured()) {
			// Only mark it shown once the controller actually accepted it.
			arm_calibration_warning_shown = master.print(1, 0, "LIFT SENSOR ERR") == 1;
			last_controller_print = now;
		}
		// Update diagnostics less often so LCD and controller radio are not flooded.
		else if (controller_free && now - last_lcd_update >= static_cast<std::uint32_t>(DEBUG_TIMEOUT)) {
			// Calibrated arm angle (0 = ground), the same value the lift controller uses.
			const double lift_deg = get_lift_position();
			if (std::isfinite(lift_deg)) master.print(0, 0, "Lift: %6.1f deg", lift_deg);
			else master.print(0, 0, "Lift: SENSOR ERR  ");
			last_controller_print = now;

			pros::lcd::print(4, "IMU Hdg: %.1f  Rot: %.1f",
			                 imu_sensor.get_heading(), imu_sensor.get_rotation());
			const Pose p = get_pose();
			pros::lcd::print(5, "Odom x: %.1f  y: %.1f", p.x, p.y);
			last_lcd_update = now;
		}
		// Motor temperatures on controller row 2 + brain line 7 (overheat alarm).
		else if (motor_temp_update(now, controller_free)) {
			last_controller_print = now;
		}

		pros::delay(10);  // stick-to-motor latency; prints are time-gated above
	}
}
