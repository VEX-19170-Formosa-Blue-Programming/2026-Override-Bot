# Host-side simulation tests

Compiles the real `src/drivetrain.cpp`, `src/intake.cpp`, `src/auton.cpp` and
`src/globals.cpp` on the Mac against mock PROS headers, runs them against a simple
physics model in simulated time, and checks that the motion controllers behave.

```sh
tests/sim/run.sh          # builds both binaries, runs them, prints old-vs-new auton times
SIM_VERBOSE=1 tests/sim/run.sh   # also echo LCD output
```

Exit code is non-zero if any test of the current code FAILs. `WARN` lines are
sensitivity probes and never fail the run. Needs only Apple clang++ (C++20).

## Layout

| Path | What |
|---|---|
| `mock/main.h`, `mock/api.h` | Stand-ins for PROS (`Motor`, `MotorGroup`, `Imu`, `Rotation`, `adi::DigitalOut`, `Controller`, `Task`, `Mutex`, `lcd`, `millis`, `delay`, `competition`). `include/` is deliberately not on the include path. |
| `sim.hpp`, `sim.cpp` | World model + out-of-line mock functions. |
| `test_main.cpp` | Tests for the current `src/`. |
| `check.hpp` | Tiny PASS/FAIL/WARN helper. |
| `baseline/` | Snapshot of the original code on `main` (`refresh.sh [ref]` re-takes it) and `test_baseline.cpp`, which runs the same physics on it for comparison. |

## Simulated time

`pros::delay(ms)` advances a global clock in 1 ms steps. Each step integrates the
physics; every 10 ms it calls `odom_step()` and every 20 ms `lift_step()`. That
replaces the background tasks: `pros::Task` records the lambda but never runs it.
The mock `Mutex` never blocks. It counts a `take()` by the task that already holds it
(that would deadlock on the V5) and a test checks the count is 0.

## Physics assumptions

- Differential drive, 2.75" wheels, 12" track. Command -127..127 maps linearly to
  wheel surface speed, up to 60 in/s at 127, with a first-order lag (tau 60 ms
  powered, 40 ms braked, 250 ms coasting). `|command| < 6` gives no drive force.
- Optional per-side gain (`left_gain`, `right_gain`) to make the robot drift.
- Encoders: motor degrees = wheel degrees x `DRIVE_GEAR_RATIO`, quantised to 1.2 deg
  (blue cartridge). Per-motor "unplugged" fault injection (`fault_`).
- IMU: rotation = true heading (clockwise positive) x `imu_scale`, continuous.
  `reset()` and `sim::imu_reboot()` report calibrating for 2 s.
- Wall: optional `wall_y`. Wheels and encoders stop when the robot pushes into it.
- Lift: arm rate = command/127 x 250 deg/s minus gravity sag 15 x cos(angle) deg/s,
  with a 50 ms lag. HOLD brake holds it still. Hard stops at 0 and 90 deg.
  The Rotation sensor reports angle x 100.
- No wheel slip, no turning scrub, no battery sag, no collisions except the wall,
  no game objects. Manipulator delays (intake, claw) are just the code's own waits.

## Limits

This checks logic, sign conventions, termination (settle, chain, stall, timeout)
and relative timing. It does not replace tuning on the robot. The constants above
are guesses, not measurements. Absolute times and the lift results depend on
them. If you measure the real top speed, lag or arm sag, put the numbers in
`sim::Config` so the sim matches the robot better.
