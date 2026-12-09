# FTC Robot Project Brief

This file gives Claude Code the context for our FTC (FIRST Tech Challenge) robot code. Read all of it before making changes.

## Team and goal

- Rookie FTC team.
- We are moving from OnBot Java (browser editor on the Control Hub) to Android Studio.
- We want to use **Pedro Pathing** for autonomous, set up through the official **Pedro-Pathing/Quickstart** repo.
- We need one working autonomous and one fast, reliable TeleOp.

## Environment (do not change without asking)

- **Android Studio:** Narwhal 3 Feature Drop (2025.1.3). Do not suggest upgrading Android Studio.
- **Do NOT upgrade** the Android Gradle Plugin (AGP), Gradle, or any FTC SDK dependency versions unless we ask. Upgrades can break the build.
- **FTC SDK:** 12.0.0 (from the Pedro Quickstart). The Robot Controller app on our Control Hub must match that version. Flag any mismatch.
- **Pedro Pathing:** 3.0.2 (`com.pedropathing:revhub`), tuning 1.0.1. Do NOT use Pedro 1.x APIs or imports (the legacy Quickstart-1.0.9 repo is outdated).
- **Build tools:** AGP 8.13.2, Gradle 9.1.0.
- **OS:** Windows laptop.
- **Deploy:** USB-C to REV Control Hub, run configuration "TeamCode".

## Repo

- GitHub (private): https://github.com/kirthankulkarni-bit/Edge-FTC2627 (`origin`)
- Pedro Quickstart: `upstream`, for pulling Pedro updates.

## Software map (TeamCode/src/main/java/org/firstinspires/ftc/teamcode)

Season: BIOBUZZ (2026-27). Mechanism classes fall back to SIMULATION when their device is
missing from the robot configuration, so everything runs before the robot is built.

| File | What it is |
|------|------------|
| `BiobuzzAuto` (+ `BiobuzzAutoRed` / `BiobuzzAutoBlue`) | Main auto. Routes FULL / THREE_TIPS / NEAR_TWICE / PRELOAD_PARK / PARK_ONLY and a start delay, picked with the dpad in INIT. Path drawn in `paths/biobuzz-red-auto.pp` |
| `DriveTeleOp` ("Drive TeleOp") | **Current main TeleOp**: drive, R2 slow mode, odometry reset, intake toggle/reverse. Autos queue it next |
| `BiobuzzTeleOp` | Full TeleOp for later: Drive TeleOp's controls + launcher, Limelight auto-aim, field-centric, rumble alerts |
| `Intake` | Counts POLLEN (beam-break `intakeBeam`), never holds more than 4 (G407) |
| `Launcher` | Flywheel (`launcher`) + feeder (`feeder`), velocity PIDF |
| `TagAligner` | Limelight (`limelight`) AprilTag tx/ty for our CELLs |
| `ShotTable` | Flywheel RPM from Limelight ty (distance). Placeholder rows |
| `RobotUtil` | Bulk reads, battery voltage, auto-to-TeleOp pose handoff |
| `HardwareCheck` | Pit test: lists missing devices, spins motors one at a time, moves the turret, shows sensors |
| `Turret` | Axon position servo `turret` (Control Hub servo port 0): aims the launcher at the HIVE tag, latency and parallax compensation, servo-speed model for onTarget(); limits and center to tune |
| `GoalVision` | Limelight: finds our HIVE CELL tags (red 30-37, blue 38-45), distance (3D pose or trig), latency |
| `AutoAim` | GoalVision + Turret + Launcher together: aims, sets hood/RPM from distance (Launcher.SHOT_TABLE), ready() gate |
| `ShooterTurningTeleOp` | "Shooter Auto-Aim + Tuning": drive, auto-aim, hold-to-fire, builds the shot table |
| `LauncherTuner` | Tunes flywheel PIDF and measures shot recovery |
| `LimelightTest` | Shows what the Limelight sees |
| `pedro/Constants`, `pedro/Tuning` | Pedro config (TODOs) and tuner registration (web page http://192.168.43.1:10158) |
| `PIDF` | Generic PIDF controller for future position mechanisms (arm, hood, turret) |
| `PanelsView` | Panels dashboard: field drawing + telemetry (http://192.168.43.1:8001) |
| `PedroAuto` | Simple Pedro test auto (12 in, turn 180, 12 in) |

## Hardware (BIOBUZZ bot)

- **Hubs:** REV Control Hub + Expansion Hub. Battery → switch → Control Hub XT30; Control Hub's 2nd XT30 → Expansion Hub; RS485 data link between them.
- **Driver station:** REV Driver Hub, two gamepads (driver = gamepad 1 via Start+A, operator = gamepad 2 via Start+B).
- **Drive:** mecanum, goBILDA Yellow Jacket ~412 RPM, encoders plugged into matching Control Hub encoder ports. Wheels: standard goBILDA mecanum (96 mm).
- **Intake:** one roller motor on the Expansion Hub. No beam-break yet, so pieces are not counted automatically.
- **Odometry:** goBILDA Pinpoint + two 4-bar pods. X pod (forward/back) at the BACK → Pinpoint X port; Y pod (left/right) at the FRONT → Pinpoint Y port. Pinpoint on Control Hub I2C bus 1 (bus 0 is the built-in IMU). Pod offsets still to be measured, in mm from center (X offset: left +; Y offset: front +).
- **Not on the robot yet:** launcher, feeder, beam-break, Limelight. Their code falls back to simulation / skips.

### Robot configuration (Driver Hub) - names are case-sensitive

| Hub | Port | Name | Device |
|-----|------|------|--------|
| Control Hub | Motor 0 | `frontLeft` | Front left drive (REVERSE in code) |
| Control Hub | Motor 1 | `frontRight` | Front right drive (FORWARD) |
| Control Hub | Motor 2 | `backLeft` | Back left drive (REVERSE) |
| Control Hub | Motor 3 | `backRight` | Back right drive (FORWARD) |
| Expansion Hub | Motor 0 | `intake` | Intake roller |
| Control Hub | I2C bus 1 | `pinpoint` | goBILDA Pinpoint Odometry Computer |
| Control Hub | Servo 0 | `turret` | Turret, regular position servo |
| (your port) | Motor | `launcher` | Flywheel, encoder plugged in |
| (your port) | Motor | `feeder` | Feeder motor |
| Blue USB 3.0 | - | `limelight` | Limelight 3A |

All code must use these exact names. Drive directions are the usual goBILDA setup and still need confirming on the robot (wheels off the ground; if forward spins the robot, swap left/right directions).

## Known issues and history

(Items 1-4 are from the earlier Strafer practice robot, kept for history.)

1. **Strafing felt inverted** in TeleOp. Fixed with `STRAFE_DIRECTION = -1.0`.
2. **Auto kept driving straight and never stopped.** Likely cause: `RUN_TO_POSITION` with no encoder cables, so the target was never reached. Fixed with timed driving by default plus a safety timeout.
3. **Timed 180 degree turn was inaccurate.** `SECONDS_PER_ROTATION` is a guess and needs tuning. Long-term fix: IMU heading or Pedro.
4. **TeleOp felt slow.** Normal mode was already 100% power. Added stick gain (1.25) and strafe boost (1.15). Remaining slowness is hardware (motor RPM, battery, friction).

## Tasks for Claude Code

Do these in order. Ask before moving to the next one if anything is unclear.

1. ~~**Verify the Quickstart project** builds and syncs.~~ Done: builds on FTC SDK 12.0.0, Pedro 3.0.2.
2. **Fill in the Pedro constants file** (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`). Motor names and directions are done. Every `TODO` is a placeholder to replace with tuner output once the robot is available (Pinpoint name, pod type, offsets and directions; all Foresight values). Pedro 3.0.2 has no robot-mass setting.
3. ~~**Port our two OpModes**~~ Done: `BasicAuto.java` and `StraferTeleOp.java` are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.
4. **Write a Pedro version of the autonomous** with the same routine:
   - Drive forward 12 inches
   - Turn around 180 degrees
   - Drive forward 12 inches (ends back at the start, facing the opposite way)
   - Run once, then stop. Call `follower.update()` every loop. Use a simple state machine.
5. **Keep the TeleOp working** as plain motor control. Pedro TeleOp is optional and only if we ask.
6. Explain what each file does in plain language. We are learning.

## Code style rules

- Java.
- Package: `org.firstinspires.ftc.teamcode`.
- Keep all tunable numbers in a clearly marked constants section at the top of each file.
- Every loop must check `opModeIsActive()` (LinearOpMode) or run inside `loop()` (OpMode) so the stop button always works.
- Add short comments explaining *why*, not just *what*.
- When giving us code, give the **complete file**, ready to copy and paste.

## Path planning

We plan to draw paths in the Pedro Pathing web visualizer (linked from the Pedro docs; we believe it is at `visualizer.pedropathing.com`, but confirm). Pedro uses a regular inch-based field grid. Confirm the origin and heading units (radians vs degrees) from the docs before converting visualizer points to code.
