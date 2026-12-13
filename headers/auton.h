#pragma once

#include <array>
#include <cstdint>

constexpr int NUM_AUTONS = 8;
constexpr int AUTON_DO_NOTHING = 7;  // index of "Do Nothing" in AUTON_NAMES
extern const std::array<const char *, NUM_AUTONS> AUTON_NAMES;

// Runs routine `index` (see AUTON_NAMES). Returns elapsed milliseconds.
std::uint32_t run_auton_routine(int index);

// Test path used by the D-pad in opcontrol: drives out and back, then reports
// how far odometry thinks it ended from where it started (drift check).
void odom_out_and_back_test();
