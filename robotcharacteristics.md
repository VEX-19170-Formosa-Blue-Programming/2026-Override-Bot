# Robot Characteristics

## Drive Train
- Four 11W motors + Two 5.5W motors Intake:
	- Three motors per side. They rotate to the same direction. **Blue Cartridge**
- `drive_forward_inches` uses encoder-feedback PID to control each side independently. Tune `DRIVE_PID_KP`, `DRIVE_PID_KI`, and `DRIVE_PID_KD` in `src/globals.cpp`; `DRIVE_PID_MAX_POWER` limits its motor command for safer testing. The move stops after it stays within `ROTATE_TOLERANCE` for `DRIVE_PID_SETTLE_TIME_MS` or returns `false` at `DRIVE_PID_TIMEOUT_MS`.
## Intake
- REMOVED from the code: the floor intake roller (port 9) did not work. Pins are grabbed and released by the claw only; autonomous collects them from the match loader.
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
| Practice only (no competition switch): A / brain center | Run selected auton |
| Practice only: D-pad | PID tests (turn ±90, odom out-and-back, back 20") |
| Practice only: hold B | Cancel a running test |
