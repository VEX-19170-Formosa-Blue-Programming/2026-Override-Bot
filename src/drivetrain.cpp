/*
 * DRIVETRAIN FUNCTIONS
 * */

#include "drivetrain.h"
#include "globals.h"
#include <algorithm>
#include <cmath>

namespace {

double motor_degrees_to_inches(double motor_degrees) {
	return (motor_degrees / (360.0 * DRIVE_GEAR_RATIO)) *
		(M_PI * WHEEL_DIAMETER_INCHES);
}

double average_drive_inches() {
	// Use only the 11W blue-cartridge main motor groups for encoder feedback
	// so the 5.5W support motors' 200 RPM internal gearing cannot skew distance.
	const double avg_deg =
		(left_main_mg.get_position() + right_main_mg.get_position()) / 2.0;
	return motor_degrees_to_inches(avg_deg);
}

double wrap_angle_180(double angle_deg) {
	double wrapped = std::fmod(angle_deg + 180.0, 360.0);
	if (wrapped < 0.0) {
		wrapped += 360.0;
	}
	return wrapped - 180.0;
}

bool imu_ready() {
	if (imu_sensor.is_calibrating()) {
		return false;
	}
	const double rot = imu_sensor.get_rotation();
	return std::isfinite(rot);
}

double compute_pid(double error, double dt, double kp, double ki, double kd,
                   double max_integral_output, double &integral,
                   double &previous_error, bool reset_integral_on_zero_cross = true) {
	if (reset_integral_on_zero_cross &&
		((error > 0.0 && previous_error < 0.0) || (error < 0.0 && previous_error > 0.0))) {
		integral = 0.0;
	}

	if (ki != 0.0) {
		const double max_integral = max_integral_output / std::fabs(ki);
		integral = std::clamp(integral + error * dt, -max_integral, max_integral);
	}

	const double derivative = (error - previous_error) / dt;
	previous_error = error;
	return kp * error + ki * integral + kd * derivative;
}

}  // namespace

void set_drive_power(int left_power, int right_power) {
	const int clamped_left = std::clamp(left_power, -127, 127);
	const int clamped_right = std::clamp(right_power, -127, 127);

	left_main_mg.move(clamped_left);
	support_left.move(clamped_left);

	right_main_mg.move(clamped_right);
	support_right.move(clamped_right);
}

// Arcade control scheme
void arcade_drive_offset(float dir, float turn, float speed) {
	const float left_power = std::clamp((dir + turn) * speed, -127.0f, 127.0f);
	const float right_power = std::clamp((dir - turn) * speed, -127.0f, 127.0f);
	set_drive_power(static_cast<int>(std::lround(left_power)),
	                static_cast<int>(std::lround(right_power)));
}

void stop_drive() {
	left_main_mg.brake();
	right_main_mg.brake();
	support_left.brake();
	support_right.brake();
}

bool drive_forward_inches(double inches, double max_power) {
	left_main_mg.tare_position();
	right_main_mg.tare_position();

	const bool use_imu = imu_ready();
	const double target_heading = use_imu ? imu_sensor.get_rotation() : 0.0;

	double integral = 0.0;
	double previous_error = inches;
	double previous_heading_error = 0.0;

	std::uint32_t previous_time = pros::millis();
	const std::uint32_t start_time = previous_time;
	std::uint32_t settled_since = 0;
	bool settling = false;

	while (pros::millis() - start_time < DRIVE_PID_TIMEOUT_MS) {
		const std::uint32_t now = pros::millis();
		const double dt = std::max((now - previous_time) / 1000.0, 0.001);
		previous_time = now;

		const double error = inches - average_drive_inches();
		const bool in_tolerance = std::fabs(error) <= DRIVE_TOLERANCE_INCHES;

		if (in_tolerance) {
			stop_drive();
			previous_error = error;
			if (!settling) {
				settled_since = now;
				settling = true;
			} else if (now - settled_since >= DRIVE_PID_SETTLE_TIME_MS) {
				stop_drive();
				return true;
			}
		} else {
			settling = false;
			const double linear_output = compute_pid(
				error, dt, DRIVE_PID_KP, DRIVE_PID_KI, DRIVE_PID_KD,
				DRIVE_PID_MAX_INTEGRAL_OUTPUT, integral, previous_error);

			double heading_output = 0.0;
			if (use_imu) {
				const double current_heading = imu_sensor.get_rotation();
				if (std::isfinite(current_heading)) {
					const double heading_error = target_heading - current_heading;
					const double heading_derivative =
						(heading_error - previous_heading_error) / dt;
					previous_heading_error = heading_error;
					heading_output = HEADING_PID_KP * heading_error +
						HEADING_PID_KD * heading_derivative;
				}
			}

			double left_cmd = linear_output + heading_output;
			double right_cmd = linear_output - heading_output;

			// Scale both sides proportionally if either exceeds max_power so heading correction stays intact
			const double peak = std::max(std::fabs(left_cmd), std::fabs(right_cmd));
			if (peak > max_power && peak > 0.0) {
				const double scale = max_power / peak;
				left_cmd *= scale;
				right_cmd *= scale;
			}

			set_drive_power(static_cast<int>(std::lround(left_cmd)),
			                static_cast<int>(std::lround(right_cmd)));
		}

		pros::delay(10);
	}

	stop_drive();
	return false;
}

bool turn_to_angle(double target_heading_deg, double max_power) {
	if (!imu_ready()) {
		stop_drive();
		return false;
	}

	double integral = 0.0;
	double previous_error = wrap_angle_180(target_heading_deg - imu_sensor.get_heading());

	std::uint32_t previous_time = pros::millis();
	const std::uint32_t start_time = previous_time;
	std::uint32_t settled_since = 0;
	bool settling = false;

	while (pros::millis() - start_time < TURN_PID_TIMEOUT_MS) {
		const std::uint32_t now = pros::millis();
		const double dt = std::max((now - previous_time) / 1000.0, 0.001);
		previous_time = now;

		const double current_heading = imu_sensor.get_heading();
		if (!std::isfinite(current_heading)) {
			stop_drive();
			return false;
		}

		const double error = wrap_angle_180(target_heading_deg - current_heading);
		if (std::fabs(error) <= TURN_TOLERANCE_DEGREES) {
			stop_drive();
			previous_error = error;
			if (!settling) {
				settled_since = now;
				settling = true;
			} else if (now - settled_since >= TURN_PID_SETTLE_TIME_MS) {
				stop_drive();
				return true;
			}
		} else {
			settling = false;
			const double turn_output = std::clamp(
				compute_pid(error, dt, TURN_PID_KP, TURN_PID_KI, TURN_PID_KD,
				            TURN_PID_MAX_INTEGRAL_OUTPUT, integral, previous_error),
				-max_power, max_power);

			const int power = static_cast<int>(std::lround(turn_output));
			set_drive_power(power, -power);
		}

		pros::delay(10);
	}

	stop_drive();
	return false;
}

bool turn_relative(double delta_degrees, double max_power) {
	if (!imu_ready()) {
		stop_drive();
		return false;
	}

	const double target_rotation = imu_sensor.get_rotation() + delta_degrees;
	double integral = 0.0;
	double previous_error = delta_degrees;

	std::uint32_t previous_time = pros::millis();
	const std::uint32_t start_time = previous_time;
	std::uint32_t settled_since = 0;
	bool settling = false;

	while (pros::millis() - start_time < TURN_PID_TIMEOUT_MS) {
		const std::uint32_t now = pros::millis();
		const double dt = std::max((now - previous_time) / 1000.0, 0.001);
		previous_time = now;

		const double current_rotation = imu_sensor.get_rotation();
		if (!std::isfinite(current_rotation)) {
			stop_drive();
			return false;
		}

		const double error = target_rotation - current_rotation;
		if (std::fabs(error) <= TURN_TOLERANCE_DEGREES) {
			stop_drive();
			previous_error = error;
			if (!settling) {
				settled_since = now;
				settling = true;
			} else if (now - settled_since >= TURN_PID_SETTLE_TIME_MS) {
				stop_drive();
				return true;
			}
		} else {
			settling = false;
			const double turn_output = std::clamp(
				compute_pid(error, dt, TURN_PID_KP, TURN_PID_KI, TURN_PID_KD,
				            TURN_PID_MAX_INTEGRAL_OUTPUT, integral, previous_error),
				-max_power, max_power);

			const int power = static_cast<int>(std::lround(turn_output));
			set_drive_power(power, -power);
		}

		pros::delay(10);
	}

	stop_drive();
	return false;
}

void drive_timed(int left_power, int right_power, std::uint32_t duration_ms) {
	set_drive_power(left_power, right_power);
	pros::delay(duration_ms);
	stop_drive();
}
bool new_drive_forward_inches(double inches) {
    const double HEADING_KP = 1.5;
    const double HEADING_KD = 0.05;
    const double HEADING_TOLERANCE = 2.0;
    inches = inches * 2;
    const double target_degrees =
        (inches / (M_PI * WHEEL_DIAMETER_INCHES))
        * 360.0 * (3.0 / 4.0);

    // Reset encoders
    left_main_mg.tare_position();
    right_main_mg.tare_position();
    support_left.tare_position();
    support_right.tare_position();

    // Remember original heading
    const double target_heading = imu_sensor.get_rotation();

    // PID state variables
    double integral = 0.0;
    double previous_error = target_degrees;
    double previous_heading_error = 0.0;

    std::uint32_t previous_time = pros::millis();
    const std::uint32_t start_time = previous_time;

    std::uint32_t settled_since = 0;
    bool settling = false;

    while (pros::millis() - start_time < DRIVE_PID_TIMEOUT_MS) {
        const std::uint32_t now = pros::millis();

        const double dt = std::max(
            (now - previous_time) / 1000.0,
            0.001
        );

        previous_time = now;

        // Average drivetrain position
        double position =
            (average_left_position() +
             average_right_position()) / 2.0;

        double heading = imu_sensor.get_rotation();

        // Sensor validation
        if (!std::isfinite(position) ||
            !std::isfinite(heading)) {
            stop_drive();
            return false;
        }

        // Calculate errors
        double error = target_degrees - position;

        double heading_error =
            target_heading - heading;

        // Distance PID
        double forward = calculate_pid_output(
            error,
            dt,
            integral,
            previous_error
        );

        // Heading PD
        double heading_derivative =
            (heading_error - previous_heading_error) / dt;

        double correction =
            HEADING_KP * heading_error +
            HEADING_KD * heading_derivative;

        previous_heading_error = heading_error;

        // Limit correction
        correction = std::clamp(correction, -30.0, 30.0);

        // Combine distance and heading outputs
        double left_power = forward + correction;
        double right_power = forward - correction;

        // Proportional power normalization
        double max_power = std::max(
            std::fabs(left_power),
            std::fabs(right_power)
        );

        if (max_power > DRIVE_PID_MAX_POWER) {
            double scale = DRIVE_PID_MAX_POWER / max_power;

            left_power *= scale;
            right_power *= scale;
        }

        // Shared settling condition
        bool distance_settled =
            std::fabs(error) <= ROTATE_TOLERANCE;

        bool heading_settled =
            std::fabs(heading_error) <= HEADING_TOLERANCE;

        if (distance_settled && heading_settled) {
            stop_drive();

            if (!settling) {
                settled_since = now;
                settling = true;
            }

            if (now - settled_since >=
                DRIVE_PID_SETTLE_TIME_MS) {
                return true;
            }
        } else {
            settling = false;

            // Move all motors together
            left_main_mg.move(std::lround(left_power));
            support_left.move(std::lround(left_power));

            right_main_mg.move(std::lround(right_power));
            support_right.move(std::lround(right_power));
        }

        pros::delay(10);
    }

    stop_drive();
    return false;
}
