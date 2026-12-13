#pragma once

#include <cstdint>

// Motor temperature monitor for driver control.
//
// Controller row 2 cycles through every motor ("LDrv1 42C ok"). When any motor is
// HOT or OVER, row 2 stays on the hottest one, and the controller rumbles once each
// time a motor first gets hot. Brain screen line 7 lists every motor:
// "C L<drive L1,L2> R<drive R1,R2> S<support L,R> A<arm 1,2>", -1 = no reading.
//
// Levels (V5 Smart Motor; it reports in 5 C steps):
//   ok    below TEMP_WARM_C
//   warm  TEMP_WARM_C and up: getting there, ease off if you can
//   HOT   TEMP_HOT_C and up: the motor starts cutting its own current (less power)
//   OVER  the motor itself reports over-temperature (heavily limited / about to stop)
//   --    motor unplugged / no reading

enum class TempLevel { Ok, Warm, Hot, Over, NoData };

constexpr double TEMP_WARM_C = 45.0;
constexpr double TEMP_HOT_C = 55.0;

// Pure helpers (no hardware access).
TempLevel classify_temp(double temp_c, bool motor_over_temp_flag);
const char *temp_level_text(TempLevel level);  // "ok", "warm", "HOT", "OVER", "--"

// Call every loop from opcontrol. `controller_free` = the 50 ms controller print
// gap has passed. Returns true if it sent something to the controller (print or
// rumble), so the caller can restart its gap timer.
bool motor_temp_update(std::uint32_t now_ms, bool controller_free);
