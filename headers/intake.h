#pragma once

#include "main.h"
#include <cstdint>

// The floor intake roller was removed (it did not work on the robot): Pins are
// handled by the claw alone.

// Lift initialization (lift must be physically down)
bool initialize_lift();
bool lift_limits_configured();

// Manual lift. Any non-zero power takes over from an automatic move.
// lower_to_ground = true starts a background move to the ground position.
void control_lift(int power, bool lower_to_ground = false);
void stop_lift();

// Autonomous lift
bool lift_to_position(double target_degrees);       // blocking: returns when settled
void lift_set_target(double target_degrees);        // non-blocking: lift moves while the robot drives
bool lift_wait(std::uint32_t timeout_ms = 2500);    // block until the background move settles
bool lift_at_target();
bool lift_moving();                                 // true while a background move is in progress
void lift_step();                                   // one controller update; the lift task calls this every 10 ms
double get_lift_position();

// Pneumatics
void set_claw(bool closed);
void toggle_claw();
