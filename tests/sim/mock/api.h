// Host-side stand-in for the PROS API, just enough for src/{drivetrain,intake,auton,globals}.cpp.
// Signatures follow include/pros/*.hpp. Devices store commands / report sensor values that the
// physics model in tests/sim/sim.cpp reads and writes. Nothing here talks to hardware.
#pragma once

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <string>
#include <vector>

#define PROS_ERR (INT32_MAX)
#define PROS_ERR_F (INFINITY)

namespace pros {

// ---------------------------------------------------------------- time
std::uint32_t millis();
void delay(std::uint32_t ms);

// ---------------------------------------------------------------- enums
typedef enum motor_brake_mode_e {
	E_MOTOR_BRAKE_COAST = 0,
	E_MOTOR_BRAKE_BRAKE = 1,
	E_MOTOR_BRAKE_HOLD = 2,
	E_MOTOR_BRAKE_INVALID = INT32_MAX
} motor_brake_mode_e_t;

typedef enum motor_gearset_e {
	E_MOTOR_GEARSET_36 = 0,
	E_MOTOR_GEARSET_18 = 1,
	E_MOTOR_GEARSET_06 = 2,
	E_MOTOR_GEARSET_INVALID = INT32_MAX
} motor_gearset_e_t;

typedef enum controller_id_e { E_CONTROLLER_MASTER = 0, E_CONTROLLER_PARTNER } controller_id_e_t;

typedef enum controller_analog_e {
	E_CONTROLLER_ANALOG_LEFT_X = 0,
	E_CONTROLLER_ANALOG_LEFT_Y,
	E_CONTROLLER_ANALOG_RIGHT_X,
	E_CONTROLLER_ANALOG_RIGHT_Y
} controller_analog_e_t;

typedef enum controller_digital_e {
	E_CONTROLLER_DIGITAL_L1 = 6,
	E_CONTROLLER_DIGITAL_L2,
	E_CONTROLLER_DIGITAL_R1,
	E_CONTROLLER_DIGITAL_R2,
	E_CONTROLLER_DIGITAL_UP,
	E_CONTROLLER_DIGITAL_DOWN,
	E_CONTROLLER_DIGITAL_LEFT,
	E_CONTROLLER_DIGITAL_RIGHT,
	E_CONTROLLER_DIGITAL_X,
	E_CONTROLLER_DIGITAL_B,
	E_CONTROLLER_DIGITAL_Y,
	E_CONTROLLER_DIGITAL_A
} controller_digital_e_t;

namespace v5 {
enum class MotorGears { ratio_36_to_1 = 0, red = 0, ratio_18_to_1 = 1, green = 1, ratio_6_to_1 = 2, blue = 2, invalid = INT32_MAX };
enum class MotorUnits { degrees = 0, deg = 0, rotations = 1, counts = 2, invalid = INT32_MAX };
enum class MotorBrake { coast = 0, brake = 1, hold = 2, invalid = INT32_MAX };
}  // namespace v5
using v5::MotorBrake;
using v5::MotorGears;
using v5::MotorUnits;

// ---------------------------------------------------------------- motors
// One "actuator" per Motor / MotorGroup. The sim reads `command`/`braked` and writes
// `sim_position_deg` (the shaft angle all motors of the group share).
class MotorGroup {
   public:
	MotorGroup(const std::initializer_list<std::int8_t> ports,
	           const MotorGears gearset = MotorGears::invalid,
	           const MotorUnits units = MotorUnits::invalid)
		: ports_(ports), tare_(ports.size(), 0.0) {
		(void)gearset;
		(void)units;
	}

	std::int32_t move(const std::int32_t voltage) const {
		command = voltage;
		braked = false;
		return 1;
	}
	std::int32_t brake(void) const {
		command = 0;
		braked = true;
		++brake_count;
		return 1;
	}
	std::int32_t set_brake_mode(const motor_brake_mode_e_t mode, const std::uint8_t = 0) const {
		brake_mode = mode;
		return 1;
	}
	std::int32_t set_brake_mode(const MotorBrake mode, const std::uint8_t = 0) const {
		brake_mode = static_cast<motor_brake_mode_e_t>(static_cast<int>(mode));
		return 1;
	}
	double get_position(const std::uint8_t index = 0) const {
		if (index >= ports_.size()) return PROS_ERR_F;
		if (index < fault_.size() && fault_[index]) return PROS_ERR_F;
		return quantized() - tare_[index];
	}
	std::vector<double> get_position_all(void) const {
		std::vector<double> out;
		for (std::size_t i = 0; i < ports_.size(); ++i) out.push_back(get_position(static_cast<std::uint8_t>(i)));
		return out;
	}
	std::int32_t tare_position(const std::uint8_t index = 0) const {
		if (index < tare_.size()) tare_[index] = quantized();
		return 1;
	}
	std::int32_t tare_position_all(void) const {
		for (auto &t : tare_) t = quantized();
		return 1;
	}
	std::size_t size() const { return ports_.size(); }
	double get_temperature(const std::uint8_t index = 0) const {
		if (index >= ports_.size()) return PROS_ERR_F;
		if (index < fault_.size() && fault_[index]) return PROS_ERR_F;
		return index < sim_temp_c.size() ? sim_temp_c[index] : 30.0;
	}
	std::int32_t is_over_temp(const std::uint8_t index = 0) const {
		if (index >= ports_.size() || (index < fault_.size() && fault_[index])) return PROS_ERR;
		return index < sim_over_temp.size() && sim_over_temp[index] ? 1 : 0;
	}

	// ---- sim side
	mutable std::int32_t command = 0;
	mutable bool braked = true;
	mutable int brake_count = 0;
	mutable motor_brake_mode_e_t brake_mode = E_MOTOR_BRAKE_COAST;
	double sim_position_deg = 0.0;      // true shaft angle (motor degrees)
	double sim_tick_deg = 0.0;          // encoder resolution; 0 = continuous
	std::vector<bool> fault_;           // per-motor "unplugged" flags
	std::vector<double> sim_temp_c;     // per-motor temperature (default 30 C)
	std::vector<bool> sim_over_temp;    // per-motor over-temperature flag

   private:
	double quantized() const {
		if (sim_tick_deg <= 0.0) return sim_position_deg;
		return std::floor(sim_position_deg / sim_tick_deg) * sim_tick_deg;
	}
	std::vector<std::int8_t> ports_;
	mutable std::vector<double> tare_;
};

class Motor : public MotorGroup {
   public:
	Motor(const std::int8_t port, const MotorGears gearset = MotorGears::invalid,
	      const MotorUnits units = MotorUnits::invalid)
		: MotorGroup({port}, gearset, units) {}
};

// ---------------------------------------------------------------- sensors
class Imu {
   public:
	Imu(const std::uint8_t port) { (void)port; }
	std::int32_t reset(bool blocking = false) const;
	bool is_calibrating() const;
	double get_rotation() const;
	double get_heading() const;
	std::int32_t tare_rotation() const;
	std::int32_t tare_heading() const { return tare_rotation(); }
};

class Rotation {
   public:
	Rotation(const std::int8_t port) { (void)port; }
	std::int32_t get_position() const;
	std::int32_t set_position(std::int32_t position) const;
	std::int32_t reset_position() const { return set_position(0); }
};

namespace adi {
class DigitalOut {
   public:
	explicit DigitalOut(std::uint8_t adi_port, bool init_state = false) : value(init_state) { (void)adi_port; }
	std::int32_t set_value(bool v) const {
		value = v;
		return 1;
	}
	mutable bool value;
};
}  // namespace adi

// ---------------------------------------------------------------- controller (inert; records output)
class Controller {
   public:
	explicit Controller(controller_id_e_t id) { (void)id; }
	std::int32_t get_analog(controller_analog_e_t) { return 0; }
	std::int32_t get_digital(controller_digital_e_t) { return 0; }
	std::int32_t get_digital_new_press(controller_digital_e_t) { return 0; }
	std::int32_t is_connected() { return 1; }
	std::int32_t rumble(const char *) {
		++rumbles;
		return 1;
	}
	template <typename... Params>
	std::int32_t print(std::uint8_t line, std::uint8_t col, const char *fmt, Params... args) {
		(void)col;
		char buf[64];
		std::snprintf(buf, sizeof buf, fmt, args...);
		if (line < 3) rows[line] = buf;
		return 1;
	}
	// ---- sim side
	int rumbles = 0;
	std::string rows[3];
};

// ---------------------------------------------------------------- RTOS
// Tasks are recorded but never run: the sim calls odom_step()/lift_step() from delay().
class Task {
   public:
	template <typename F>
	Task(F &&function, const char *name = "") {
		(void)function;
		(void)name;
		++created_count;
	}
	static inline int created_count = 0;
};

// take/give never block. The sim is single-threaded: "tasks" are the main thread
// (id 0) and the odom/lift hooks run from delay() (id 1). A take() by the SAME task on
// a mutex it already holds would deadlock on the V5 (PROS mutexes are not recursive);
// a take() while ANOTHER task holds it would block there but cannot in the sim. Both
// are counted so the tests can assert neither happens.
inline int sim_current_task = 0;
class Mutex {
   public:
	bool take(std::uint32_t = 0) {
		if (held) {
			if (owner == sim_current_task) {
				++reentry_count;
				std::printf("  !! pros::Mutex re-taken by its owner (deadlock on V5)\n");
			} else {
				++contention_count;
			}
		}
		held = true;
		owner = sim_current_task;
		return true;
	}
	bool give() {
		held = false;
		return true;
	}
	bool held = false;
	int owner = -1;
	static inline int reentry_count = 0;
	static inline int contention_count = 0;
};

namespace competition {
bool is_disabled();
bool is_connected();
}  // namespace competition

// ---------------------------------------------------------------- LCD (prints only when SIM_VERBOSE)
namespace lcd {
bool initialize();
bool set_text(std::int16_t line, std::string text);
bool print(std::int16_t line, const char *fmt, ...);
inline bool register_btn0_cb(void (*)()) { return true; }
inline bool register_btn1_cb(void (*)()) { return true; }
inline bool register_btn2_cb(void (*)()) { return true; }
}  // namespace lcd

}  // namespace pros

#define DIGITAL_L1 pros::E_CONTROLLER_DIGITAL_L1
#define DIGITAL_L2 pros::E_CONTROLLER_DIGITAL_L2
#define DIGITAL_R1 pros::E_CONTROLLER_DIGITAL_R1
#define DIGITAL_R2 pros::E_CONTROLLER_DIGITAL_R2
#define DIGITAL_UP pros::E_CONTROLLER_DIGITAL_UP
#define DIGITAL_DOWN pros::E_CONTROLLER_DIGITAL_DOWN
#define DIGITAL_LEFT pros::E_CONTROLLER_DIGITAL_LEFT
#define DIGITAL_RIGHT pros::E_CONTROLLER_DIGITAL_RIGHT
#define DIGITAL_X pros::E_CONTROLLER_DIGITAL_X
#define DIGITAL_B pros::E_CONTROLLER_DIGITAL_B
#define DIGITAL_Y pros::E_CONTROLLER_DIGITAL_Y
#define DIGITAL_A pros::E_CONTROLLER_DIGITAL_A
#define ANALOG_LEFT_Y pros::E_CONTROLLER_ANALOG_LEFT_Y
#define ANALOG_RIGHT_X pros::E_CONTROLLER_ANALOG_RIGHT_X
