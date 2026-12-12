#pragma once

#include "main.h"

// Intake
void control_intake(int power);

// Lift initialization
bool initialize_lift();
bool lift_limits_configured();

// Manual lift
void control_lift(int power, bool lower_to_ground = false);
void stop_lift();

// Autonomous lift
bool lift_to_position(double target_degrees);

// Pneumatics
void set_claw(bool closed);
void toggle_claw();