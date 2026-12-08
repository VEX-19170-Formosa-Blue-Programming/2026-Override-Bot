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

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace {

// ---------------------------------------
// AUTONOMOUS SELECTOR
// ---------------------------------------
constexpr int NUM_AUTONS = 5;
int selected_auton = 1;  // Default: Red Quadrant Goal + Toggle

const std::array<const char *, NUM_AUTONS> AUTON_NAMES = {
	"0: Safe Preload",
	"1: Red Goal+Toggle",
	"2: Blue Goal+Toggle",
	"3: AWP 2-Goal Split",
	"4: Skills (60s)"
};

void update_auton_lcd() {
	pros::lcd::set_text(0, "VEX V5 Override Auton");
	pros::lcd::set_text(1, AUTON_NAMES[selected_auton]);
	pros::lcd::set_text(2, "< Prev | Test | Next >");
}

void on_left_button() {
	selected_auton = (selected_auton - 1 + NUM_AUTONS) % NUM_AUTONS;
	update_auton_lcd();
}

void on_right_button() {
	selected_auton = (selected_auton + 1) % NUM_AUTONS;
	update_auton_lcd();
}

void on_center_button() {
	if (!pros::competition::is_connected()) {
		autonomous();
	}
}

// Helper: safely pulse lift during auton only if arm limits are calibrated
void auton_lift_to(int power, std::uint32_t duration_ms) {
	if (!lift_limits_configured()) {
		return;
	}
	const std::uint32_t start = pros::millis();
	while (pros::millis() - start < duration_ms) {
		control_lift(power, false);
		pros::delay(20);
	}
	control_lift(0, false);
}

// Routine 0: Guaranteed safe Preload score on Alliance Goal & clear perimeter
void auton_safe_preload() {
	// Drive forward from Alliance Station into Alliance Goal, release Preload, back off perimeter
	drive_forward_inches(24.0, 80.0);
	auton_lift_to(-100, 350);
	drive_forward_inches(-10.0, 80.0);
}

// Routine 1 & 2: Quadrant Alliance Goal + Flip Quadrant Toggle (mirrored by side_sign)
// side_sign = +1.0 for Red, -1.0 for Blue
void auton_quadrant_goal_and_toggle(double side_sign) {
	// 1. Score Preload Pin onto Alliance Goal (5-10 pts)
	drive_forward_inches(24.0, 85.0);
	auton_lift_to(-100, 350);
	drive_forward_inches(-10.0, 85.0);

	// 2. Turn toward nearby yellow/alliance Pin in our Quadrant (staying well behind Auto Line)
	turn_relative(45.0 * side_sign);
	drive_forward_inches(18.0, 80.0);
	auton_lift_to(100, 350);

	// 3. Place second Pin on Quadrant Short Neutral Goal
	turn_relative(45.0 * side_sign);
	drive_forward_inches(16.0, 80.0);
	auton_lift_to(-100, 350);
	drive_forward_inches(-8.0, 80.0);

	// 4. Flip Quadrant Toggle to our Alliance color (turns yellow halves into 10 pts each)
	//    and pull back so no robot touches the Toggle or Field Perimeter at end of auton.
	turn_relative(-90.0 * side_sign);
	drive_forward_inches(20.0, 85.0);
	drive_timed(60, 60, 250);  // Gentle push to seat Toggle
	drive_forward_inches(-8.0, 80.0);  // Clear Toggle & Field Perimeter for AWP eligibility
}

// Routine 3: AWP 2-Goal Split (places Pins on 2 separate Goals on your side, clears perimeter)
void auton_awp_two_goal_split() {
	// Goal 1: Alliance Goal with Preload
	drive_forward_inches(24.0, 85.0);
	auton_lift_to(-100, 350);
	drive_forward_inches(-12.0, 85.0);

	// Goal 2: Rotate to nearby Neutral Short Goal in Quadrant, grab Pin, and place
	turn_relative(55.0);
	drive_forward_inches(22.0, 85.0);
	auton_lift_to(100, 350);
	drive_forward_inches(12.0, 80.0);
	auton_lift_to(-100, 350);

	// Back clear of Goal and Field Perimeter (AWP requires 0 perimeter contact)
	drive_forward_inches(-10.0, 80.0);
}

// Routine 4: 60-second Driver/Programming Skills starter (Goals + Toggle + Midfield finish)
void auton_skills() {
	auton_quadrant_goal_and_toggle(1.0);
	// Reposition toward Midfield for +8 pt Endgame parking & Midfield Goal ownership
	turn_relative(-135.0);
	drive_forward_inches(36.0, 90.0);
}

}  // namespace

/*
 * Runs initialization code
 *
 * All other competition modes are blocked by initialize
 */
void initialize() {
	lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	left_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	right_main_mg.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	support_left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	support_right.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);

	pros::lcd::initialize();
	pros::lcd::set_text(0, "Calibrating IMU...");

	// Blocking reset ensures full ~2s IMU calibration before auton/opcontrol starts
	imu_sensor.reset(true);
	imu_sensor.tare_rotation();

	pros::lcd::register_btn0_cb(on_left_button);
	pros::lcd::register_btn1_cb(on_center_button);
	pros::lcd::register_btn2_cb(on_right_button);
	update_auton_lcd();
}

void disabled() {
	stop_drive();
}

void competition_initialize() {
	update_auton_lcd();
}

// Entry point for manual/testing invocation from opcontrol
void run_autonomous() {
	autonomous();
}

void autonomous() {
	// Wait briefly if IMU is still calibrating (safety guard)
	std::uint32_t cal_wait = 0;
	while (imu_sensor.is_calibrating() && cal_wait < 2500) {
		pros::delay(20);
		cal_wait += 20;
	}

	pros::lcd::set_text(3, "Auton running...");

	switch (selected_auton) {
		case 0:
			auton_safe_preload();
			break;
		case 1:
			auton_quadrant_goal_and_toggle(1.0);
			break;
		case 2:
			auton_quadrant_goal_and_toggle(-1.0);
			break;
		case 3:
			auton_awp_two_goal_split();
			break;
		case 4:
			auton_skills();
			break;
		default:
			auton_safe_preload();
			break;
	}

	stop_drive();
	pros::lcd::set_text(3, "Auton complete");
}

void opcontrol() {
	
	// User-controlled mode
	pros::lcd::set_text(3, "User-controlled mode initialized");
	std::uint32_t last_lcd_update = 0;
	bool arm_calibration_warning_shown = false;
	

	while (true) {
		if(master.get_digital(DIGITAL_Y)){
			master.rumble(".");
			largeChange = !largeChange;
		}
		printf("Hello World!\n");
		// Handle controller connection status
		if (!master.is_connected()) {
			stop_drive();
			pros::delay(20);
			continue;
		}

		// Allow quick auton test from controller when NOT on a competition switch
		if (!pros::competition::is_connected() &&
		    master.get_digital_new_press(DIGITAL_X)) {
			run_autonomous();
			pros::lcd::set_text(3, "User-controlled mode initialized");
		}

		// Get user input
		int dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		int turn = master.get_analog(ANALOG_RIGHT_X);  // Gets the turn left/right from right joystick
		arcade_drive_offset(dir, turn, largeChange ? ROBOT_SPEED : ROBOT_SPEED * 0.75);

		const int intake_power = master.get_digital(DIGITAL_X) ? 127 :
			master.get_digital(DIGITAL_B) ? -127 : 0;

		const int lift_power = master.get_digital(DIGITAL_R1) ? 127 :
			master.get_digital(DIGITAL_L1) ? -127 : 0;
		const bool lower_arm = master.get_digital_new_press(DIGITAL_L2);

		control_intake(intake_power);
		control_lift(lift_power, lower_arm);

		if (!arm_calibration_warning_shown && !lift_limits_configured()) {
			master.print(1, 0, "ARM DISABLED");
			master.print(2, 0, "Set arm limits");
			arm_calibration_warning_shown = true;
		}
		double arm_position = lift.get_position();


        master.print(0, 0, "Turbo Boost Status: %d ", largeChange);
		// Update diagnostics less often so LCD and sensor reads cannot delay control.
		if (pros::millis() - last_lcd_update >= DEBUG_TIMEOUT) {
			pros::lcd::print(4, "IMU Hdg: %.1f  Rot: %.1f",
			                 imu_sensor.get_heading(), imu_sensor.get_rotation());
			pros::lcd::print(5, "L Pos: %.1f  R Pos: %.1f",
			                 left_main_mg.get_position(), right_main_mg.get_position());
			last_lcd_update = pros::millis();
		}

		pros::delay(20);
	}
}
