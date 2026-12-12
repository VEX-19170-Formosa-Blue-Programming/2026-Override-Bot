
#include "intake.h"
#include "globals.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {

// Autonomous lift controller settings
constexpr double LIFT_TOLERANCE = 2.0;
constexpr std::uint32_t LIFT_TIMEOUT_MS = 2500;
constexpr std::uint32_t LIFT_SETTLE_MS = 100;
constexpr std::uint32_t LIFT_UPDATE_MS = 20;

// Lift initialization status
bool lift_initialized = false;

// Pneumatic claw state
bool claw_closed = false;


// =======================================
// ROTATION SENSOR
// =======================================

// Determine sensor direction.
double lift_direction() {
    return ARM_UPPER_POSITION_DEGREES >
           ARM_GROUND_POSITION_DEGREES
           ? 1.0 : -1.0;
}


// Calculate maximum permitted autonomous travel.
double lift_upper_limit() {
    return std::fabs(
        ARM_UPPER_POSITION_DEGREES -
        ARM_GROUND_POSITION_DEGREES
    );
}


// Read cumulative rotation sensor position.
// Ground is normalized to 0 degrees.
double get_lift_position() {
    const auto raw = lift_rotation.get_position();

    if (raw == PROS_ERR) {
        return NAN;
    }

    const double position = raw / 100.0;

    return (position - ARM_GROUND_POSITION_DEGREES)
           * lift_direction();
}


// =======================================
// AUTONOMOUS LIMIT PROTECTION
// =======================================

// Only used during autonomous movement.
void apply_auton_lift_power(int power, double position) {

    if (!lift_initialized ||
        !std::isfinite(position)) {
        lift.brake();
        return;
    }

    // Lower limit
    if (position <= 0.0 && power < 0) {
        lift.brake();
        return;
    }

    // Upper limit
    if (position >= lift_upper_limit() && power > 0) {
        lift.brake();
        return;
    }

    if (power == 0) {
        lift.brake();
        return;
    }

    lift.move(std::clamp(
        power,
        -LIFT_AUTON_MAX_POWER,
         LIFT_AUTON_MAX_POWER
    ));
}

}  // namespace


// =======================================
// LIFT INITIALIZATION
// =======================================

// The lift MUST be physically retracted
// when this function is called.
bool initialize_lift() {

    lift.brake();
    lift_initialized = false;

    // Establish the ground reference.
    if (lift_rotation.set_position(0) != 1) {
        return false;
    }

    pros::delay(20);

    const double position = get_lift_position();

    lift_initialized =
        std::isfinite(position) &&
        std::fabs(position) <= LIFT_TOLERANCE;

    return lift_initialized;
}


// Validate autonomous lift configuration.
bool lift_limits_configured() {
    return lift_initialized &&
        std::isfinite(ARM_GROUND_POSITION_DEGREES) &&
        std::isfinite(ARM_UPPER_POSITION_DEGREES) &&
        ARM_GROUND_POSITION_DEGREES == 0.0 &&
        lift_upper_limit() > 2.0 * LIFT_TOLERANCE;
}


// =======================================
// INTAKE CONTROL
// =======================================

void control_intake(int power) {
    intake.move(std::clamp(power, -127, 127));
}


// =======================================
// STOP LIFT
// =======================================

void stop_lift() {
    lift.brake();
}


// =======================================
// MANUAL LIFT CONTROL
// =======================================

// No rotation sensor dependency.
// No upper or lower position limits.
// No automatic positioning.
void control_lift(int power, bool lower_to_ground) {

    // Retained for compatibility with old code.
    (void)lower_to_ground;

    const int limited_power = std::clamp(
        power,
        -LIFT_MANUAL_POWER,
         LIFT_MANUAL_POWER
    );

    if (limited_power == 0) {
        stop_lift();
    } else {
        lift.move(limited_power);
    }
}


// =======================================
// AUTONOMOUS LIFT P CONTROLLER
// =======================================

// target_degrees is the cumulative sensor
// position relative to the retracted lift.
//
// Returns true when the target is reached.
// Returns false on timeout or sensor failure.
bool lift_to_position(double target_degrees) {

    // Validate the target and calibration.
    if (!lift_limits_configured() ||
        !std::isfinite(target_degrees) ||
        target_degrees < 0.0 ||
        target_degrees > lift_upper_limit()) {

        stop_lift();
        return false;
    }

    const std::uint32_t start = pros::millis();

    std::uint32_t settled_since = 0;
    bool settling = false;

    while (pros::millis() - start < LIFT_TIMEOUT_MS) {

        // Stop if the robot becomes disabled.
        if (pros::competition::is_disabled()) {
            stop_lift();
            return false;
        }

        // Read the rotation sensor.
        const double position = get_lift_position();

        // Handle invalid sensor readings.
        if (!std::isfinite(position)) {
            lift_initialized = false;
            stop_lift();
            return false;
        }

        // Calculate remaining position error.
        const double error = target_degrees - position;

        // Check whether target has been reached.
        if (std::fabs(error) <= LIFT_TOLERANCE) {

            stop_lift();

            if (!settling) {
                settled_since = pros::millis();
                settling = true;
            }

            if (pros::millis() - settled_since >=
                LIFT_SETTLE_MS) {

                return true;
            }

        } else {

            settling = false;

            // Proportional control:
            // Motor power = Kp * error
            const double output = LIFT_KP * error;

            const int power = static_cast<int>(
                std::clamp(
                    output,
                    -static_cast<double>(
                        LIFT_AUTON_MAX_POWER),
                     static_cast<double>(
                        LIFT_AUTON_MAX_POWER)
                )
            );

            // Autonomous-only limit protection.
            apply_auton_lift_power(power, position);
        }

        pros::delay(LIFT_UPDATE_MS);
    }

    // Timeout protection.
    stop_lift();
    return false;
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
