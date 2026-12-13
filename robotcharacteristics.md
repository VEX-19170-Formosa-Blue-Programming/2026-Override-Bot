# Robot Characteristics

## Drive Train
- Four 11W motors + Two 5.5W motors Intake:
	- Three motors per side. They rotate to the same direction. **Blue Cartridge**
- `drive_forward_inches` uses encoder-feedback PID to control each side independently. Tune `DRIVE_PID_KP`, `DRIVE_PID_KI`, and `DRIVE_PID_KD` in `src/globals.cpp`; `DRIVE_PID_MAX_POWER` limits its motor command for safer testing. The move stops after it stays within `ROTATE_TOLERANCE` for `DRIVE_PID_SETTLE_TIME_MS` or returns `false` at `DRIVE_PID_TIMEOUT_MS`.
## Intake
- REMOVED from the code: the floor intake roller (port 9) did not work. Pins are grabbed and released by the claw only. The claw is on the BACK of the robot (opposite the intake) and only grips standing Pins.
## Pneumatic Clamp
- 5.5w motor: **Red Cartridge**

## Driver Controls
| Input | Action |
|---|---|
| Left stick Y / Right stick X | Arcade drive: deadband `DRIVER_DEADBAND`, expo curves `DRIVER_FORWARD_EXPO` / `DRIVER_TURN_EXPO`, turn scale `DRIVER_TURN_SCALE`; full throttle + turn is desaturated so the robot still arcs |
| Y | Toggle turbo / precision (`DRIVER_PRECISION_SPEED`). Rumble: `.` turbo, `-` precision |
| R1 / L1 | Lift up / down (manual). Lowering ramps down below `LIFT_MANUAL_SLOW_ZONE_DEGREES` and stops at the ground (needs a calibrated rotation sensor) |
| L2 | Auto-lower lift to ground |
| X | Auto-raise lift to scoring height (`ARM_UPPER_POSITION_DEGREES`) |
| R2 | Toggle claw |
| Practice only (no competition switch): hold A for 1 s | Run the autonomous routine once (`AUTON_ROUTINE`) |
| Practice only: D-pad | PID tests (turn ±90, odom out-and-back, back 20") |
| Practice only: hold B | Cancel a running test |

## Autonomous
- There is no selector. The robot always runs `AUTON_ROUTINE` in `src/globals.cpp` (list of routines in `AUTON_NAMES`, `src/auton.cpp`). Set it to `7` (Do Nothing) when the partner's auton is better.
- On a field or competition switch it runs when autonomous is enabled. Nothing moves at power-on.
- R / L routines are mirror images: pick by start tile, not alliance colour (the field is 180-degree symmetric).
- **Routine 8, Wall Preload (current default):** intake side flat against the wall, claw facing out, Preload gripped, arm down. The robot pushes gently into the wall to square up, drives straight out claw-first `WALL_TO_GOAL_IN`, drops the Pin, backs off 8 in and stops. No turns.
	- `WALL_TO_GOAL_IN` = 22 in, the Alliance Goal distance the team's earlier auton used. That value was set for a starting tile, not this wall start, so it is a starting point: check it on the field (hold A for 1 s) and adjust it in `src/auton.cpp` if the Pin lands short or long.

## Motor Temperature Display
- Controller row 2 cycles through every motor once per 1.2 s: `LDrv1 42C ok`.
- If any motor is HOT or OVER, row 2 stays on the hottest one (`Lift2 57C HOT!`) and the controller rumbles `---` once when it first gets hot.
- Brain screen line 7 lists all motors: `C L<drive L> R<drive R> S<support> A<arm> ok|HOT:<name>` (-1 = no reading).

| Shown | Temperature | Meaning |
|---|---|---|
| ok | below 45 C | fine |
| warm | 45 to 54 C | ease off if you can |
| HOT | 55 C and up | motor starts limiting its own power |
| OVER | motor reports over-temperature | heavily limited, close to stopping |
| -- | no reading | motor unplugged |

| Name | Motor | Port |
|---|---|---|
| LDrv1 / LDrv2 | left drive | 1 / 10 |
| RDrv1 / RDrv2 | right drive | 11 / 20 |
| LSup / RSup | support drive | 2 / 12 |
| Lift1 / Lift2 | arm | 18 / 6 |

Thresholds are `TEMP_WARM_C` / `TEMP_HOT_C` in `headers/motor_temp.h`.
