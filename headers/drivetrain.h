#pragma once

#include "globals.h"
#include "main.h"
#include <cstdint>

const float ROTATE_TOLERANCE = 1.5f;  // Stop tolerance for IMU rotation in degrees

void arcade_drive_offset(float dir, float turn, float speed);  // Arcade movement scheme
void set_drive_power(int left_power, int right_power);
void stop_drive();
bool drive_forward_inches(double inches, double max_power = DRIVE_PID_MAX_POWER);
bool turn_to_angle(double target_heading_deg, double max_power = TURN_PID_MAX_POWER);
bool turn_relative(double delta_degrees, double max_power = TURN_PID_MAX_POWER);
void drive_timed(int left_power, int right_power, std::uint32_t duration_ms);
bool new_drive_forward_inches(double inches);
