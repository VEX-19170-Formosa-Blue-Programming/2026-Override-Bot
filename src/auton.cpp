/*
 * AUTONOMOUS ROUTINES (VEX V5RC OVERRIDE 2026-2027)
 *
 * Rules that shape these routines (manual v2.2):
 *  <SC8> AWP: >= 6 Pin Halves scored, >= 2 Goals with >= 2 Halves each (own side of
 *        the Autonomous Line), NEITHER robot touching the Field Perimeter at the end.
 *  <SC4> A Toggle only counts if no robot is touching it when auton ends.
 *  <SG7> Never touch tiles / objects / elements on the opponent's side of the line.
 *  <SG6> Possess at most 1 Pin + 1 Cup.
 *
 * Speed-ups compared with the old routines:
 *  - The lift moves in the background while the robot drives and turns.
 *  - The robot backs away as soon as the claw has cleared the Pin, instead of
 *    waiting for the arm to reach the top.
 *  - Back-off moves are chained (no brake + settle) straight into the next turn.
 *  - Turns are measured from the intended heading, so errors no longer add up.
 *  - Motions that are blocked end early (stall detection) instead of timing out.
 *
 * CLAW ON THE BACK, NO INTAKE:
 *  The floor intake roller was removed (it did not work). The claw is on the BACK of
 *  the robot and only grips Pins that are STANDING UP. So every routine drives
 *  claw-first, which means backwards: START THE ROBOT WITH ITS CLAW (BACK) FACING
 *  THE FIRST GOAL. Relative to the old front-first routines the robot is placed
 *  turned 180 deg; every drive is reversed and every turn is unchanged, so the
 *  robot covers exactly the same path over the field and all distances/angles
 *  below keep their meaning ("inches toward the Goal/Pin").
 *  Pins are taken precisely: the arm is fully down and the claw open BEFORE the
 *  last few inches, which are driven slowly so the Pin is not knocked over.
 * */

#include "auton.h"
#include "drivetrain.h"
#include "globals.h"
#include "intake.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

// Field symmetry (manual Fig. FO-2): Red and Blue map onto each other by a 180 deg
// rotation about the field centre, NOT a mirror. A routine therefore runs unchanged
// for either alliance colour from the matching start tile. What does change is
// WHICH of the two quadrants on your side you start in; those two are mirror
// images, so every routine comes as a pair:
//   "R" = first turn is to the right (clockwise, positive heading)
//   "L" = same routine mirrored (every turn negated)
// Pick by start tile, not by alliance colour.
// Names stay <= 15 chars so they fit on one controller line.
const std::array<const char *, NUM_AUTONS> AUTON_NAMES = {
	"0 Safe Pre R",
	"1 Safe Pre L",
	"2 Quad+Tgl R",
	"3 Quad+Tgl L",
	"4 AWP 2Goal R",
	"5 AWP 2Goal L",
	"6 Skills 60s",
	"7 Do Nothing",
	"8 Wall Preload"
};

namespace {

// ---------------------------------------
// TUNING: distances (inches), angles (degrees), lift heights (degrees), times (ms)
// ---------------------------------------
namespace AutonTuning {
	// Step 1: Alliance Goal (Preload score)
	constexpr double TO_ALLIANCE_GOAL_IN        = 22.0;
	constexpr double BACK_FROM_ALLIANCE_GOAL_IN = -10.0;

	// Step 2: Pickup nearby Quadrant Pin
	constexpr double TURN_TO_QUADRANT_PIN_DEG   = 48.0;
	constexpr double TO_QUADRANT_PIN_IN         = 18.0;

	// Step 3: Quadrant Short Neutral Goal
	constexpr double TURN_TO_SHORT_GOAL_DEG     = 42.0;
	constexpr double TO_SHORT_GOAL_IN           = 16.0;
	constexpr double BACK_FROM_SHORT_GOAL_IN    = -10.0;

	// Step 4: Second Quadrant Pin -> back to the Short Neutral Goal by odometry (2+ Pin Halves per Goal <SC8>)
	constexpr double TURN_TO_SECOND_PIN_DEG     = -65.0;
	constexpr double TO_SECOND_PIN_IN           = 16.0;

	// Step 5: Quadrant Toggle on Field Perimeter
	constexpr double TURN_TO_TOGGLE_DEG         = -90.0;
	constexpr double TO_TOGGLE_IN               = 20.0;
	constexpr double CLEAR_PERIMETER_IN         = -9.0;  // Must end clear of Toggle & Perimeter

	// Lift heights
	constexpr double LIFT_GROUND_DEG            = 0.0;
	constexpr double LIFT_PLACE_DEG             = 12.0;  // height the Pin is released at
	constexpr double LIFT_CARRY_DEG             = 45.0;  // travel height with a Pin
	constexpr double LIFT_CLEAR_DEG             = 25.0;  // claw is off the Pin above this: safe to back away
	constexpr double LOWER_BEFORE_GOAL_IN       = 4.0;   // start lowering this far before the Goal (0 = lower on arrival)

	// Precise claw pickup of a standing Pin (claw is on the back)
	constexpr double PIN_SLOW_ZONE_IN           = 6.0;   // last inches into a Pin are driven slowly
	constexpr double PIN_APPROACH_POWER         = 35.0;  // slow enough not to knock the Pin over
	constexpr std::uint32_t ARM_DOWN_WAIT_MS    = 700;   // arm must be down before the slow zone

	// Claw timings (pneumatic)
	constexpr std::uint32_t CLAW_CLOSE_MS       = 200;   // grip fully closed before lifting
	constexpr std::uint32_t CLAW_RELEASE_MS     = 250;   // claw fully open before lifting off the Goal
	// Going from a Goal straight to a Pin: start lowering this far into the back-off,
	// so the arm is already down when the pickup starts and the robot need not stop.
	constexpr double LOWER_AFTER_BACKOFF_IN     = 4.0;
	// Arm within this of the ground at pickup start => roll into the slow zone without
	// stopping. If Pins tip over on the robot, set this to -1.0 to always stop first.
	constexpr double ARM_DOWN_TOL_DEG           = 3.0;
	constexpr std::uint32_t LIFT_CLEAR_TIMEOUT_MS = 800;

	// Chaining: back-offs hand over to the next turn this close to their target
	constexpr double CHAIN_EXIT_IN              = 1.5;

	// Routine 8 "Wall Preload". Start: intake (front) pressed flat on the Field
	// Perimeter, claw facing out into the field, Preload Pin gripped, claw closed.
	// MEASURE WALL_TO_GOAL_IN on the field: with the robot in that start position,
	// the floor distance from the Pin in the claw to the centre of the Goal.
	// 22 in = the Alliance Goal distance the team's earlier auton used (TO_ALLIANCE_GOAL_IN,
	// c1b3d60 / 7102c1c). It was set for a starting tile, not this wall start: treat it
	// as a starting point and check it on the field (practice: hold A for 1 s).
	constexpr double WALL_TO_GOAL_IN            = 22.0;
	constexpr double WALL_GOAL_POWER            = 60.0;  // moderate: accuracy over speed
	constexpr double WALL_BACK_OFF_IN           = 8.0;   // pull this far back toward the wall after scoring
	constexpr int    WALL_SQUARE_POWER          = 30;    // gentle push into the wall to square up
	constexpr std::uint32_t WALL_SQUARE_MS      = 300;
	constexpr std::uint32_t WALL_SETTLE_MS      = 150;   // let the robot stop rocking before zeroing

	// Skills safety: leave this much time to drive to the Midfield
	constexpr std::uint32_t SKILLS_PARK_DEADLINE_MS = 52000;
}  // namespace AutonTuning

using namespace AutonTuning;

std::uint32_t auton_start_ms = 0;

std::uint32_t elapsed_ms() {
	return pros::millis() - auton_start_ms;
}

// Wait until the arm is above `deg` (or timeout). Lets the robot leave a Goal the
// moment the claw is clear, instead of waiting for the whole lift move.
void wait_lift_above(double deg, std::uint32_t timeout_ms) {
	const std::uint32_t start = pros::millis();
	while (pros::millis() - start < timeout_ms) {
		const double p = get_lift_position();
		// Done, sensor gone, or the move already ended (failed / unconfigured lift):
		// nothing more will happen, so do not burn the timeout.
		if (!std::isfinite(p) || p >= deg || !lift_moving()) return;
		pros::delay(10);
	}
}

MotionOptions power(double max_power) {
	MotionOptions o;
	o.max_power = max_power;
	return o;
}

MotionOptions chained(double max_power) {
	MotionOptions o;
	o.max_power = max_power;
	o.exit_early = CHAIN_EXIT_IN;
	return o;
}

// ---------------------------------------
// MANIPULATOR HELPERS
// ---------------------------------------

// The claw is on the back: "toward" the claw is reverse. These keep every routine
// written as "inches toward the Goal/Pin" (positive) or "away from it" (negative).
bool drive_claw_first(double inches, const MotionOptions &opts) {
	return drive_distance(-inches, opts);
}

// Robot is at the Goal (claw over it). Lower to release height, open the claw and
// let the Pin drop, then start raising. Returns once the claw is clear of the Pin,
// with the arm still rising.
void place_pin(double raise_to = LIFT_CARRY_DEG) {
	lift_to_position(LIFT_PLACE_DEG);  // usually already there (set during the approach)
	set_claw(false);
	pros::delay(CLAW_RELEASE_MS);
	lift_set_target(raise_to);
	wait_lift_above(LIFT_CLEAR_DEG, LIFT_CLEAR_TIMEOUT_MS);
}

// place_pin + back off, when the next thing is a Pin pickup: the arm drops to the
// ground during the back-off (after LOWER_AFTER_BACKOFF_IN, clear of the Goal).
void place_and_back_off_for_pickup(double back_in, double max_power) {
	place_pin();  // aim for carry height: the arm passes LIFT_CLEAR_DEG at full speed
	MotionOptions o = chained(max_power);
	o.trigger_at = std::min(LOWER_AFTER_BACKOFF_IN, std::fabs(back_in));
	o.on_trigger = [] { lift_set_target(LIFT_GROUND_DEG); };
	drive_claw_first(back_in, o);
}

// Back the claw `drive_in` inches into a STANDING Pin and grip it. Precise on
// purpose: the arm is all the way down and the claw open before the last
// PIN_SLOW_ZONE_IN inches, which are driven slowly so the Pin stays upright.
// The arm starts rising to carry height in the background.
void grab_pin(double drive_in, double max_power = 75.0) {
	set_claw(false);
	const double pos = get_lift_position();
	const bool arm_down = !lift_moving() && std::isfinite(pos) && std::fabs(pos - LIFT_GROUND_DEG) <= ARM_DOWN_TOL_DEG;
	lift_set_target(LIFT_GROUND_DEG);
	const double fast_in = drive_in - PIN_SLOW_ZONE_IN;
	// If the arm is still lowering, the fast segment must stop (not chain) so the
	// robot waits while stopped, not rolling toward the Pin. If the arm is already
	// down (place_and_back_off_for_pickup), roll straight into the slow zone.
	if (fast_in > 0.0) drive_claw_first(fast_in, arm_down ? chained(max_power) : power(max_power));
	lift_wait(ARM_DOWN_WAIT_MS);  // normally already down: the arm lowered during the drive
	drive_claw_first(std::min(drive_in, PIN_SLOW_ZONE_IN), power(PIN_APPROACH_POWER));
	set_claw(true);
	pros::delay(CLAW_CLOSE_MS);
	lift_set_target(LIFT_CARRY_DEG);
}

// Drive to a Goal; the arm moves to release height on the way.
// Drive to a Goal at carry height and start lowering to release height only in the
// last few inches, so the Pin cannot catch the Goal's rim on the way in.
void approach_goal(double drive_in, double max_power) {
	MotionOptions o = power(max_power);
	const double arm = get_lift_position();
	if (std::isfinite(arm) && arm < LIFT_PLACE_DEG) {
		// Arm below release height (e.g. at rest holding the Preload): raise now.
		// Lifting early can't make the Pin catch the rim, and waiting for it at the
		// Goal cost ~0.5 s.
		lift_set_target(LIFT_PLACE_DEG);
	} else {
		o.trigger_at = std::max(0.0, std::fabs(drive_in) - LOWER_BEFORE_GOAL_IN);
		o.on_trigger = [] { lift_set_target(LIFT_PLACE_DEG); };
	}
	drive_claw_first(drive_in, o);
}

// Push the Toggle over, then back off so neither the Toggle (<SC4>) nor the
// Perimeter (<SC8>) is touched when auton ends.
// The robot arrives back-first, so the push is backwards with the arm raised to
// carry height (claw clear of the Toggle).
void flip_toggle() {
	lift_set_target(LIFT_CARRY_DEG);
	drive_timed(-75, -75, 300);  // bump the toggle
	drive_timed(-40, -40, 150);  // keep pressure to finish the flip
	drive_claw_first(CLEAR_PERIMETER_IN, power(80.0));  // same clearance as the other routine ends
}

// ---------------------------------------
// ROUTINES
// ---------------------------------------

// Routines 0 & 1: preload only. Lowest risk.
// side_sign mirrors every turn: +1 = "R" start tile, -1 = "L" start tile.
void auton_safe_preload(double side_sign) {
	turn_relative(45.0 * side_sign, 90.0);
	approach_goal(TO_ALLIANCE_GOAL_IN, 80.0);
	place_pin();
	drive_claw_first(CLEAR_PERIMETER_IN, chained(80.0));
	turn_relative(-45.0 * side_sign, 90.0);
}

// Routine 8: Wall Preload. One straight line, no turns, every move settles
// before the next (no chaining), so nothing can wander.
//  1. Push the intake gently into the wall: the robot is now square to it, so a
//     crooked placement is removed. Zero heading and position HERE.
//  2. Drive claw-first straight out to the Goal, holding that heading; the arm
//     rises to release height on the way.
//  3. Open the claw (Pin drops onto the Goal), lift the arm clear.
//  4. Pull back toward the wall and stop, touching neither the Goal nor the wall.
void auton_wall_preload() {
	drive_timed(WALL_SQUARE_POWER, WALL_SQUARE_POWER, WALL_SQUARE_MS);  // front (intake) into the wall
	pros::delay(WALL_SETTLE_MS);
	set_pose(0.0, 0.0, 0.0);  // heading 0 = square to the wall

	approach_goal(WALL_TO_GOAL_IN, WALL_GOAL_POWER);
	place_pin();

	// Never back further than the robot came out (it must not reach the wall again).
	const double back = std::min(WALL_BACK_OFF_IN, std::max(0.0, WALL_TO_GOAL_IN - 2.0));
	drive_claw_first(-back, power(WALL_GOAL_POWER));
}

// Routines 2 & 3: Alliance Goal + Short Neutral Goal + Toggle.
// side_sign mirrors every turn: +1 = "R" start tile, -1 = "L" start tile.
void auton_quadrant_goal_and_toggle(double side_sign) {
	// 1. Preload onto the Alliance Goal
	approach_goal(TO_ALLIANCE_GOAL_IN, 85.0);
	place_and_back_off_for_pickup(BACK_FROM_ALLIANCE_GOAL_IN, 85.0);

	// 2. Collect the nearby Quadrant Pin (staying behind the Autonomous Line <SG7>)
	turn_relative(TURN_TO_QUADRANT_PIN_DEG * side_sign);
	grab_pin(TO_QUADRANT_PIN_IN, 75.0);

	// 3. Short Neutral Goal
	turn_relative(TURN_TO_SHORT_GOAL_DEG * side_sign);
	approach_goal(TO_SHORT_GOAL_IN, 80.0);
	place_pin();
	drive_claw_first(BACK_FROM_SHORT_GOAL_IN, chained(80.0));

	// 4. Flip the Quadrant Toggle, then pull clear
	turn_relative(TURN_TO_TOGGLE_DEG * side_sign);
	drive_claw_first(TO_TOGGLE_IN, chained(85.0));
	flip_toggle();
}

// Routines 4 & 5: AWP. Preload on Alliance Goal (2 halves) + 2 Pins on Short Goal (4 halves)
// = 6 halves on 2 Goals, then off the Perimeter (<SC8>).
// side_sign mirrors every turn: +1 = "R" start tile, -1 = "L" start tile.
void auton_awp_two_goal_split(double side_sign) {
	approach_goal(TO_ALLIANCE_GOAL_IN, 85.0);
	place_and_back_off_for_pickup(BACK_FROM_ALLIANCE_GOAL_IN, 85.0);

	// Pin #1 -> Short Neutral Goal
	turn_relative(TURN_TO_QUADRANT_PIN_DEG * side_sign);
	grab_pin(TO_QUADRANT_PIN_IN, 75.0);
	turn_relative(TURN_TO_SHORT_GOAL_DEG * side_sign);
	approach_goal(TO_SHORT_GOAL_IN, 80.0);
	// Remember where the robot was when it scored, so Pin #2 can come straight back
	// here. (Undoing the -65 deg turn would only restore the heading: the robot would
	// drive parallel to its first approach and pass ~14 in beside the Goal.)
	const Pose short_goal = get_pose();
	place_and_back_off_for_pickup(BACK_FROM_SHORT_GOAL_IN, 80.0);

	// Pin #2 -> stack on the Short Neutral Goal
	turn_relative(TURN_TO_SECOND_PIN_DEG * side_sign);
	grab_pin(TO_SECOND_PIN_IN, 75.0);
	turn_to_point(short_goal.x, short_goal.y, true);  // claw (back) toward the Goal
	const Pose here = get_pose();
	approach_goal(std::hypot(short_goal.x - here.x, short_goal.y - here.y), 80.0);  // lowers near the Goal
	place_pin();

	// Back clear of the Goal and the Field Perimeter (<SC8>)
	drive_claw_first(CLEAR_PERIMETER_IN, power(80.0));
}

// Routine 6: 60 s Programming Skills. Quadrant 1, then quadrant 2, then park in
// the Midfield (+8). If anything runs slow, skip straight to the park.
void auton_skills() {
	auton_quadrant_goal_and_toggle(1.0);

	if (elapsed_ms() < SKILLS_PARK_DEADLINE_MS - 8000) {
		turn_relative(-90.0);
		drive_claw_first(48.0, power(90.0));
		grab_pin(18.0, 80.0);
		turn_relative(90.0);
		approach_goal(16.0, 80.0);
		place_pin();
		drive_claw_first(-10.0, chained(80.0));
	}

	// Pins touching the robot at the end score 0: make sure nothing is held.
	set_claw(false);
	turn_relative(-135.0);
	drive_claw_first(34.0, power(90.0));
}

}  // namespace

std::uint32_t run_auton_routine(int index) {
	auton_start_ms = pros::millis();
	set_pose(0.0, 0.0, 0.0);  // the robot may have been rotated since the IMU calibrated

	// Without a calibrated lift every lift target is refused, so the routines would
	// open the claw / clamp at an unknown arm height. The arm is at rest at the start
	// of auton, so retry once; if it still fails, don't move.
	if (index != AUTON_DO_NOTHING && !lift_limits_configured() && !initialize_lift()) {
		std::printf("[auton] lift not calibrated: skipping routine %d\n", index);
		pros::lcd::set_text(4, "AUTON SKIPPED: lift not init");
		return elapsed_ms();
	}

	// The claw output starts open (DigitalOut 'H', false), and ADI output while
	// disabled isn't guaranteed, so grip the Preload now: every routine's first move
	// drives it ~22 in to a Goal.
	if (index != AUTON_DO_NOTHING) {
		set_claw(true);
		pros::delay(CLAW_CLOSE_MS);
	}

	switch (index) {
		case 0: auton_safe_preload(1.0); break;
		case 1: auton_safe_preload(-1.0); break;
		case 2: auton_quadrant_goal_and_toggle(1.0); break;
		case 3: auton_quadrant_goal_and_toggle(-1.0); break;
		case 4: auton_awp_two_goal_split(1.0); break;
		case 5: auton_awp_two_goal_split(-1.0); break;
		case 6: auton_skills(); break;
		case AUTON_DO_NOTHING: break;
		case 8: auton_wall_preload(); break;
		default: auton_safe_preload(1.0); break;
	}

	stop_drive();
	const std::uint32_t t = elapsed_ms();
	std::printf("[auton] %s finished in %lu ms\n", AUTON_NAMES[(index >= 0 && index < NUM_AUTONS) ? index : 0],
	            static_cast<unsigned long>(t));
	return t;
}

void odom_out_and_back_test() {
	set_pose(0.0, 0.0, 0.0);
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

	const Pose p = get_pose();
	std::printf("[odom test] end x=%.2f y=%.2f h=%.2f (ideal 0,0,0)\n", p.x, p.y, p.heading);
	pros::lcd::print(6, "Odom end: x%.1f y%.1f h%.1f", p.x, p.y, p.heading);
}
