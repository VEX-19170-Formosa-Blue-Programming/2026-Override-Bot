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
// VEX V5 OVERRIDE (2026-2027) AUTON TUNING
// Adjust these distances (inches) and angles (degrees) for your starting tile.
// All routines stay strictly on your side of the Autonomous Line (<SG7>)
// and back clear of the Field Perimeter at the end (<SC8>, <SC4>).
// ---------------------------------------
namespace AutonTuning {
	// Step 1: Alliance Goal (Preload score)
	constexpr double TO_ALLIANCE_GOAL_IN        = 22.0;
	constexpr double BACK_FROM_ALLIANCE_GOAL_IN = -10.0;

	// Step 2: Pickup nearby Quadrant Pin (Red/Yellow or Blue/Yellow)
	constexpr double TURN_TO_QUADRANT_PIN_DEG   = 48.0;
	constexpr double TO_QUADRANT_PIN_IN         = 18.0;

	// Step 3: Quadrant Short Neutral Goal
	constexpr double TURN_TO_SHORT_GOAL_DEG     = 42.0;
	constexpr double TO_SHORT_GOAL_IN           = 16.0;
	constexpr double BACK_FROM_SHORT_GOAL_IN    = -10.0;

	// Step 4: Second Quadrant Pin -> Short Neutral Goal (for 2+ Pins per Goal <SC8>)
	constexpr double TURN_TO_SECOND_PIN_DEG     = -65.0;
	constexpr double TO_SECOND_PIN_IN           = 16.0;
	constexpr double TO_SHORT_GOAL_RETURN_IN    = 14.0;

	// Step 5: Quadrant Toggle on Field Perimeter
	constexpr double TURN_TO_TOGGLE_DEG         = -90.0;
	constexpr double TO_TOGGLE_IN               = 20.0;
	constexpr std::uint32_t TOGGLE_PUSH_MS      = 250;
	constexpr double CLEAR_PERIMETER_IN         = -9.0;  // Must end clear of Toggle & Perimeter

	// Manipulator timings (ms)
	constexpr std::uint32_t INTAKE_SPIN_MS      = 450;
	constexpr std::uint32_t OUTTAKE_PLACE_MS    = 350;
	constexpr std::uint32_t LIFT_STEP_MS        = 320;
}  // namespace AutonTuning

// ---------------------------------------
// AUTONOMOUS SELECTOR
// ---------------------------------------
constexpr int NUM_AUTONS = 5;
int selected_auton = 0;  // Default: Red Quadrant AWP + Toggle

const std::array<const char *, NUM_AUTONS> AUTON_NAMES = {
	"0: Safe Preload",
	"1: Red Quad+Toggle",
	"2: Blue Quad+Toggle",
	"3: AWP 2-Goal Fast",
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

// ---------------------------------------
// AUTON MANIPULATOR HELPERS
// ---------------------------------------
void auton_lift_ms(int power, std::uint32_t duration_ms) {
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

void auton_place_pin() {
	// Lower slightly onto Goal/Cup, outtake to release cleanly, then lift clear
	auton_lift_ms(-100, AutonTuning::LIFT_STEP_MS);
	control_intake(-127);
	pros::delay(AutonTuning::OUTTAKE_PLACE_MS);
	control_intake(0);
	auton_lift_ms(100, 180);
}

void auton_grab_pin(double drive_in, double max_power = 75.0) {
	control_intake(127);
	drive_forward_inches(drive_in, max_power);
	pros::delay(AutonTuning::INTAKE_SPIN_MS);
	control_intake(30);  // Light hold power so Pin stays seated (<SG6>: max 1 Pin + 1 Cup)
	auton_lift_ms(100, AutonTuning::LIFT_STEP_MS);
}

// ---------------------------------------
// OVERRIDE AUTONOMOUS ROUTINES
// ---------------------------------------

// Routine 0: Guaranteed 0-violation Preload score + Perimeter clear (<SC8>)
// void auton_safe_preload() {
// 	drive_forward_inches(AutonTuning::TO_ALLIANCE_GOAL_IN, 80.0);
// 	auton_place_pin();
// 	drive_forward_inches(AutonTuning::CLEAR_PERIMETER_IN, 80.0);
// }
void auton_safe_preload() {
    // Turn towards the alliance goal
    turn_relative(45.0, 90.0);

    // Approach the alliance goal
    drive_forward_inches(AutonTuning::TO_ALLIANCE_GOAL_IN, 80.0);

    // // Score the preloaded pin
    // auton_place_pin();

    // Reverse away from the goal
    drive_forward_inches(AutonTuning::CLEAR_PERIMETER_IN, 80.0);

    // Return to original orientation
    turn_relative(-45.0, 90.0);
}



void greenerWorking(){
	// Outbound route
	drive_forward_inches(30.0, 90.0);
	turn_relative(-45.0, 90.0);
	drive_forward_inches(50.0, 90.0);
	turn_relative(90.0, 90.0);
	drive_forward_inches(25.0, 90.0);

	// Return route
	drive_forward_inches(-25.0, 90.0);
	turn_relative(-90.0, 90.0);
	drive_forward_inches(-50.0, 90.0);
	turn_relative(45.0, 90.0);
	drive_forward_inches(-30.0, 90.0);

}

void auton_flip_toggle(){
	// Bump the toggle
    drive_timed(75, 75, 300);

    // Maintain pressure to complete the flip
    drive_timed(40, 40, 150);

    // Back away from the toggle
    drive_forward_inches(-6.0, 80.0);

    stop_drive();
}
// Routine 1 & 2: Quadrant 2-Goal + Toggle Flip (mirrored by side_sign: +1 Red, -1 Blue)
// Scores Preload on Alliance Goal, stacks a Quadrant Pin on Short Neutral Goal,
// flips the Quadrant Toggle to your Alliance color (+10 pts per yellow half <SC5>),
// and backs clear of Toggle & Field Perimeter (<SC4>, <SC8>).
void auton_quadrant_goal_and_toggle(double side_sign) {
	// 1. Score Preload Pin (Alliance/Yellow) onto Alliance Goal
	drive_forward_inches(AutonTuning::TO_ALLIANCE_GOAL_IN, 85.0);
	auton_place_pin();
	drive_forward_inches(AutonTuning::BACK_FROM_ALLIANCE_GOAL_IN, 85.0);

	// 2. Collect nearby Quadrant Pin (staying behind Autonomous Line <SG7>)
	turn_relative(AutonTuning::TURN_TO_QUADRANT_PIN_DEG * side_sign);
	auton_grab_pin(AutonTuning::TO_QUADRANT_PIN_IN, 75.0);

	// 3. Place Pin onto Quadrant Short Neutral Goal (Goal #2)
	turn_relative(AutonTuning::TURN_TO_SHORT_GOAL_DEG * side_sign);
	drive_forward_inches(AutonTuning::TO_SHORT_GOAL_IN, 80.0);
	auton_place_pin();
	drive_forward_inches(AutonTuning::BACK_FROM_SHORT_GOAL_IN, 80.0);

	// 4. Flip Quadrant Toggle to Alliance color, then pull back so Toggle is uncontacted (<SC4>)
	//    and robot is off the Field Perimeter (<SC8>)
	turn_relative(AutonTuning::TURN_TO_TOGGLE_DEG * side_sign);
	drive_forward_inches(AutonTuning::TO_TOGGLE_IN, 85.0);
	drive_timed(55, 55, AutonTuning::TOGGLE_PUSH_MS);
	drive_forward_inches(AutonTuning::CLEAR_PERIMETER_IN, 80.0);
}

// Routine 3: AWP 2-Goal Split (2+ Pin Halves on each of 2 Goals in your Quadrant <SC8>)
void auton_awp_two_goal_split() {
	// Goal 1 (Alliance Goal): Preload = 1 Alliance + 1 Yellow Pin Half (2 halves if Toggle set)
	drive_forward_inches(AutonTuning::TO_ALLIANCE_GOAL_IN, 85.0);
	auton_place_pin();
	drive_forward_inches(AutonTuning::BACK_FROM_ALLIANCE_GOAL_IN, 85.0);

	// Goal 2 (Short Neutral Goal): Grab Pin #1 and place
	turn_relative(AutonTuning::TURN_TO_QUADRANT_PIN_DEG);
	auton_grab_pin(AutonTuning::TO_QUADRANT_PIN_IN, 75.0);
	turn_relative(AutonTuning::TURN_TO_SHORT_GOAL_DEG);
	drive_forward_inches(AutonTuning::TO_SHORT_GOAL_IN, 80.0);
	auton_place_pin();
	drive_forward_inches(AutonTuning::BACK_FROM_SHORT_GOAL_IN, 80.0);

	// Goal 2 Stack (Pin #2): Grab second Quadrant Pin and stack on Short Neutral Goal
	turn_relative(AutonTuning::TURN_TO_SECOND_PIN_DEG);
	auton_grab_pin(AutonTuning::TO_SECOND_PIN_IN, 75.0);
	turn_relative(-AutonTuning::TURN_TO_SECOND_PIN_DEG);
	drive_forward_inches(AutonTuning::TO_SHORT_GOAL_RETURN_IN, 80.0);
	auton_place_pin();

	// Back clear of Goal and Field Perimeter (<SC8>)
	drive_forward_inches(AutonTuning::CLEAR_PERIMETER_IN, 80.0);
}

// Routine 4: 60-second Skills (Quadrant 1 + Quadrant 2 + Midfield Endgame Park)
void auton_skills() {
	// Clear & score Quadrant 1 (Alliance Goal + Short Neutral Goal + Toggle)
	auton_quadrant_goal_and_toggle(1.0);

	// Cross to second Red Quadrant, score Short Neutral Goal + Toggle
	turn_relative(-90.0);
	drive_forward_inches(48.0, 90.0);
	auton_grab_pin(18.0, 80.0);
	turn_relative(90.0);
	drive_forward_inches(16.0, 80.0);
	auton_place_pin();
	drive_forward_inches(-10.0, 80.0);

	// Finish in Midfield for +8 pt Endgame bonus & Midfield Goal ownership (<SC5>, <SC6>)
	turn_relative(-135.0);
	drive_forward_inches(34.0, 90.0);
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
	control_intake(0);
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
			//auton_safe_preload();
			greenerWorking();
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
	control_intake(0);
	pros::lcd::set_text(3, "Auton complete");
}

void opcontrol() {
	pros::lcd::set_text(3, "User-controlled mode initialized");
	std::uint32_t last_lcd_update = 0;
	bool arm_calibration_warning_shown = false;
	bool turbo_boost = true;

	while (true) {
		// PID testing using D-pad buttons
		if (master.get_digital_new_press(DIGITAL_RIGHT)) {
			turn_relative(90.0, 90.0);
		}
		else if (master.get_digital_new_press(DIGITAL_LEFT)) {
			turn_relative(-90.0, 90.0);
		}
		else if (master.get_digital_new_press(DIGITAL_UP)) {
			// drive_forward_inches(20.0, 50.0);
			greenerWorking();
		}
		else if (master.get_digital_new_press(DIGITAL_DOWN)) {
			drive_forward_inches(-20.0, 90.0);
		}
		if (master.get_digital_new_press(DIGITAL_Y)) {
			master.rumble(".");
			turbo_boost = !turbo_boost;
		}

		// Handle controller connection status
		if (!master.is_connected()) {
			stop_drive();
			pros::delay(20);
			continue;
		}

		// Allow quick auton test from controller when NOT on a competition switch (DIGITAL_A)
		if (!pros::competition::is_connected() &&
		    master.get_digital_new_press(DIGITAL_A)) {
			run_autonomous();
			pros::lcd::set_text(3, "User-controlled mode initialized");
		}

		// Get user input
		int dir = master.get_analog(ANALOG_LEFT_Y);
		int turn = master.get_analog(ANALOG_RIGHT_X);
		arcade_drive_offset(dir, turn, turbo_boost ? ROBOT_SPEED : ROBOT_SPEED * 0.75f);

		const int intake_power = master.get_digital(DIGITAL_X) ? 127 :
			master.get_digital(DIGITAL_B) ? -127 : 0;

		const int lift_power = master.get_digital(DIGITAL_R1) ? 127 :
			master.get_digital(DIGITAL_L1) ? -127 : 0;
			
		const bool lower_arm = master.get_digital_new_press(DIGITAL_L2);

		control_intake(intake_power);
		control_lift(lift_power, lower_arm);

		if (!arm_calibration_warning_shown && !lift_limits_configured()) {
			// master.print(1, 0, "ARM DISABLED");
			// master.print(2, 0, "Set arm limits");
			arm_calibration_warning_shown = true;
		}

		// Update diagnostics less often so LCD and controller radio are not flooded.
		if (pros::millis() - last_lcd_update >= DEBUG_TIMEOUT) {
			master.print(0, 0,"Lift: %.2f deg",lift_rotation.get_position() / 100.0);
			//master.print(0, 0, "Turbo: %s", turbo_boost ? "ON " : "OFF");
			

			pros::lcd::print(4, "IMU Hdg: %.1f  Rot: %.1f",
			                 imu_sensor.get_heading(), imu_sensor.get_rotation());
			pros::lcd::print(5, "L Pos: %.1f  R Pos: %.1f",
			                 left_main_mg.get_position(), right_main_mg.get_position());
			last_lcd_update = pros::millis();
			
		}

		pros::delay(20);
	}
}
