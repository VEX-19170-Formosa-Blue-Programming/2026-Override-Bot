#include "motor_temp.h"

#include "main.h"
#include "globals.h"

#include <array>
#include <cmath>
#include <cstdio>

namespace {

constexpr std::uint32_t SAMPLE_MS = 1000;     // read all motors once a second
constexpr std::uint32_t ROW_STEP_MS = 1200;   // controller row 2: next motor every 1.2 s
constexpr std::uint8_t CONTROLLER_ROW = 2;    // rows 0/1 are the lift readout + errors
constexpr int LCD_LINE = 7;             // brain screen line (6 = IMU FAIL / odom test)

// One entry per physical motor: a short name (fits the controller row), and where
// to read it from. Groups are read by index so every motor is listed separately.
struct MotorRef {
	const char *name;
	pros::MotorGroup *group;  // either group+index ...
	std::uint8_t index;
	pros::Motor *motor;       // ... or a single motor
};

const std::array<MotorRef, 8> MOTORS = {{
	{"LDrv1", &left_main_mg, 0, nullptr},   // port 1
	{"LDrv2", &left_main_mg, 1, nullptr},   // port 10
	{"RDrv1", &right_main_mg, 0, nullptr},  // port 11
	{"RDrv2", &right_main_mg, 1, nullptr},  // port 20
	{"LSup", nullptr, 0, &support_left},    // port 2
	{"RSup", nullptr, 0, &support_right},   // port 12
	{"Lift1", &lift, 0, nullptr},           // port 18
	{"Lift2", &lift, 1, nullptr},           // port 6
}};

struct Reading {
	double temp_c = NAN;
	TempLevel level = TempLevel::NoData;
};

std::array<Reading, MOTORS.size()> readings{};
std::array<bool, MOTORS.size()> was_hot{};
std::uint32_t last_sample = 0;
std::uint32_t last_row_step = 0;
std::size_t row_index = 0;
bool rumble_pending = false;
bool sampled_once = false;

Reading read_motor(const MotorRef &m) {
	double t;
	std::int32_t over;
	if (m.group != nullptr) {
		t = m.group->get_temperature(m.index);
		over = m.group->is_over_temp(m.index);
	} else {
		t = m.motor->get_temperature();
		over = m.motor->is_over_temp();
	}
	Reading r;
	// PROS returns PROS_ERR_F (infinity) / PROS_ERR when the motor isn't there.
	r.temp_c = std::isfinite(t) ? t : NAN;
	r.level = classify_temp(r.temp_c, over == 1);
	return r;
}

void sample_all() {
	for (std::size_t i = 0; i < MOTORS.size(); ++i) {
		readings[i] = read_motor(MOTORS[i]);
		const bool hot = readings[i].level == TempLevel::Hot || readings[i].level == TempLevel::Over;
		if (hot && !was_hot[i]) rumble_pending = true;  // newly hot: buzz the driver once
		was_hot[i] = hot;
	}
	sampled_once = true;
}

// Index of the hottest HOT/OVER motor, or -1 if none is hot.
int hottest_hot_motor() {
	int best = -1;
	for (std::size_t i = 0; i < MOTORS.size(); ++i) {
		const TempLevel l = readings[i].level;
		if (l != TempLevel::Hot && l != TempLevel::Over) continue;
		if (best < 0 || readings[i].temp_c > readings[best].temp_c) best = static_cast<int>(i);
	}
	return best;
}

// "LDrv1 42C warm!" style (15 chars max: the controller row width), padded so it overwrites the previous text.
void format_entry(char *out, std::size_t n, std::size_t i, bool alarm) {
	const Reading &r = readings[i];
	if (!std::isfinite(r.temp_c)) {
		std::snprintf(out, n, "%-5s --C %-4s", MOTORS[i].name, temp_level_text(r.level));
	} else {
		std::snprintf(out, n, "%-5s %2.0fC %s%s", MOTORS[i].name, r.temp_c, temp_level_text(r.level),
		              alarm ? "!" : " ");
	}
}

void print_lcd() {
	// One line, so it doesn't overwrite line 6 (IMU FAIL / odometry test result).
	auto t = [](std::size_t i) -> int {
		return std::isfinite(readings[i].temp_c) ? static_cast<int>(std::lround(readings[i].temp_c)) : -1;
	};
	const int hot = hottest_hot_motor();
	char line[64];
	std::snprintf(line, sizeof line, "C L%d,%d R%d,%d S%d,%d A%d,%d %s%s", t(0), t(1), t(2), t(3), t(4), t(5),
	              t(6), t(7), hot >= 0 ? "HOT:" : "ok", hot >= 0 ? MOTORS[static_cast<std::size_t>(hot)].name : "");
	pros::lcd::set_text(LCD_LINE, line);
}

}  // namespace

TempLevel classify_temp(double temp_c, bool motor_over_temp_flag) {
	if (motor_over_temp_flag) return TempLevel::Over;
	if (!std::isfinite(temp_c)) return TempLevel::NoData;
	if (temp_c >= TEMP_HOT_C) return TempLevel::Hot;
	if (temp_c >= TEMP_WARM_C) return TempLevel::Warm;
	return TempLevel::Ok;
}

const char *temp_level_text(TempLevel level) {
	switch (level) {
		case TempLevel::Ok: return "ok";
		case TempLevel::Warm: return "warm";
		case TempLevel::Hot: return "HOT";
		case TempLevel::Over: return "OVER";
		case TempLevel::NoData: return "--";
	}
	return "--";
}

bool motor_temp_update(std::uint32_t now_ms, bool controller_free) {
	if (!sampled_once || now_ms - last_sample >= SAMPLE_MS) {
		sample_all();
		print_lcd();
		last_sample = now_ms;
	}
	if (!controller_free) return false;

	if (rumble_pending) {
		master.rumble("---");
		rumble_pending = false;
		return true;
	}
	if (now_ms - last_row_step < ROW_STEP_MS) return false;
	last_row_step = now_ms;

	char line[32];
	const int hot = hottest_hot_motor();
	if (hot >= 0) {
		// Something is overheating: keep showing the worst one.
		format_entry(line, sizeof line, static_cast<std::size_t>(hot), true);
	} else {
		format_entry(line, sizeof line, row_index, false);
		row_index = (row_index + 1) % MOTORS.size();
	}
	master.print(CONTROLLER_ROW, 0, "%-15.15s", line);
	return true;
}
