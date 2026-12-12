
#include "intake.h"
#include "globals.h"

#include <algorithm>
#include <cmath>

namespace {

// Lift settings
constexpr double ARM_POSITION_TOLERANCE_DEGREES = 2.0;
constexpr int ARM_AUTO_LOWER_POWER = 50;

// Enable only after calibration.
constexpr bool LIFT_SENSOR_CALIBRATED = false;

// Lift state machine
enum class LiftState {
    HOLD,
    MANUAL,
    MOVING_TO_TARGET,
    FAULT
};

LiftState lift_state = LiftState::HOLD;

// Pneumatic claw state
bool claw_closed = false;

// Determine the direction of the rotation sensor.
double lift_direction() {
    return ARM_UPPER_POSITION_DEGREES >
           ARM_GROUND_POSITION_DEGREES
           ? 1.0 : -1.0;
}

// Calculate the total lift travel.
double lift_upper_limit() {
    return std::fabs(
        ARM_UPPER_POSITION_DEGREES -
        ARM_GROUND_POSITION_DEGREES
    );
}

// Read cumulative rotation sensor position.
double get_lift_position() {
    const auto raw = lift_rotation.get_position();

    // Detect sensor errors.
    if (raw == PROS_ERR) {
        return NAN;
    }

    // Convert centidegrees to degrees.
    const double position = raw / 100.0;

    // Normalize position relative to ground.
    return (position - ARM_GROUND_POSITION_DEGREES)
           * lift_direction();
}

// Universal upper and lower limit protection.
int limit_lift_power(int power, double position) {
    if (!std::isfinite(position)) {
        return 0;
    }

    const double lower_limit = 0.0;
    const double upper_limit = lift_upper_limit();

    // Prevent movement beyond the limits.
    if ((position <= lower_limit && power < 0) ||
        (position >= upper_limit && power > 0)) {
        return 0;
    }

    return std::clamp(power, -127, 127);
}

// Apply motor power with limit protection.
void apply_lift_power(int power, double position) {
    const int limited_power =
        limit_lift_power(power, position);

    if (limited_power == 0) {
        lift.brake();
    } else {
        lift.move(limited_power);
    }
}

}  // namespace


// Check whether lift limits are configured.
bool lift_limits_configured() {
    return LIFT_SENSOR_CALIBRATED &&
        std::isfinite(ARM_GROUND_POSITION_DEGREES) &&
        std::isfinite(ARM_UPPER_POSITION_DEGREES) &&
        lift_upper_limit() >
            2.0 * ARM_POSITION_TOLERANCE_DEGREES;
}


// Intake control
void control_intake(int power) {
    intake.move(power);
}


// Stop lift and cancel automatic movement.
void stop_lift() {
    lift_state = LiftState::HOLD;
    lift.brake();
}


// Main lift controller
void control_lift(int power, bool lower_to_ground) {

    // Validate calibration.
    if (!lift_limits_configured()) {
        lift_state = LiftState::FAULT;
        lift.brake();
        return;
    }

    // Read rotation sensor position.
    const double position = get_lift_position();

    // Validate sensor reading.
    if (!std::isfinite(position)) {
        lift_state = LiftState::FAULT;
        lift.brake();
        return;
    }

    // Recover from sensor fault.
    if (lift_state == LiftState::FAULT) {
        lift_state = LiftState::HOLD;
    }

    // Manual input has priority.
    if (power != 0) {
        lift_state = LiftState::MANUAL;
    }
    else if (lower_to_ground) {
        lift_state = LiftState::MOVING_TO_TARGET;
    }
    else if (lift_state == LiftState::MANUAL) {
        lift_state = LiftState::HOLD;
    }

    // Execute the current state.
    switch (lift_state) {

        case LiftState::MANUAL:
            apply_lift_power(power, position);
            break;

        case LiftState::MOVING_TO_TARGET: {
            const double error = -position;

            // Check whether ground has been reached.
            if (std::fabs(error) <=
                ARM_POSITION_TOLERANCE_DEGREES) {

                stop_lift();
                break;
            }

            const int lower_power = error > 0
                ? ARM_AUTO_LOWER_POWER
                : -ARM_AUTO_LOWER_POWER;

            // Check movement limits.
            if (limit_lift_power(
                    lower_power, position) == 0) {

                stop_lift();
                break;
            }

            apply_lift_power(lower_power, position);
            break;
        }

        case LiftState::HOLD:
        case LiftState::FAULT:
            lift.brake();
            break;
    }
}


// Pneumatic claw control
void set_claw(bool closed) {
    claw.set_value(closed);
    claw_closed = closed;
}


// Toggle pneumatic claw
void toggle_claw() {
    set_claw(!claw_closed);
}
