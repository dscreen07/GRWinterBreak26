# General Relativity (FTC 9371): robot code (BIOBUZZ, 2026-27)

This is the robot code for FTC team General Relativity. Scoring elements are **pollen** and
**nectar**. The coach is Ms. Screen. A high school student reads, changes and presents this
code, so it must stay easy for him to understand.

Repo: `dscreen07/GeneralRelativity9371`, working branch `main-postqual`.

Before changing anything, read the files involved. Don't assume this file is up to date:
if the code and this file disagree, the code is right. Point out the difference.

## Hard rules

1. **Nothing moves during INIT.** FTC rules. Constructors and INIT code may find hardware,
   reset encoders, start the Limelight, set a pose and read buttons. No `setPower`,
   `setPosition`, `follower.update()`, or anything else that can move a motor or servo before
   START. Homing and stowing happen after START.
2. **One gamepad.** One student drives and scores. Everything in matches is on `gamepad1`.
   Tuning OpModes (`AimTestTeleOp`) also use `gamepad2`.
3. **No mention of AI or Claude** anywhere in code, comments, file names, commit messages
   or pull requests. Code must read as written by the team.
4. **Write for a high schooler.** Short comments that say *why*, not just *what*. Use "your",
   not "our". Say "scoring elements" (or "pollen or nectar"). Mark places to add code with `// >>>`.
5. **No `sleep()` or waiting loops inside a main loop.** Every `update()` runs every loop.
6. **`shooter.update()` (or `scoring.update()` in Auto) runs first in every loop.** The
   shooter sets bulk caching to MANUAL and clears the cache, so anything read before it gets
   last loop's sensor values.
7. **Every wait has a time limit** (READY waits, turret aim waits, homing, feeding).
8. **Don't change tuned numbers** unless asked. If one must change, keep the old value and
   the date in a comment.
9. **Build before saying something works**, then say what must still be tested on the robot.
   Nothing is verified until it runs on the robot.

## Working style

- Work on a branch. Small changes, one idea per commit.
- Explain each change in plain words, so the student can explain it to judges.
- Prefer changing an existing file over adding one. Don't leave unused files behind.
- When unsure about hardware, wiring or a rule, ask instead of guessing.
- Build: `./gradlew :TeamCode:assembleDebug` (check this is the right task for this repo).
- Pedro Pathing: `com.pedropathing:revhub:3.0.2`, `tuning:1.0.3`, Ivy `pedro:1.1.1`.
  Check the real API in those versions before using a method.

## Project layout (`TeamCode/.../teamcode`)

| File / folder | What it is |
| --- | --- |
| `GeneralRelativityTeleOp` | Competition TeleOp: Pedro driving, turret aiming, shooter, intake, transfer, flower arm |
| `AutoPath` | Auto (Ivy commands): stow flower, home + aim turret, shoot preloads, drive path1 with intake on |
| `Alliance` | RED/BLUE, picked with X during INIT. Static: carries from Auto to TeleOp. |
| `PoseStorage` | Auto saves the pose every loop; TeleOp continues from it once, then clears it |
| `auto/AutoScoring` | Non-blocking shooter/intake/transfer for Auto (shot counting, time limits) |
| `biobuzz/` | Turret (`Turret`, `MotorTurretActuator`), Limelight (`VisionRelocalizer`), HIVE state (`HiveTracker`), field geometry (`FieldConstants`), tuning OpModes (`AimTestTeleOp`, `TurretMotorCalibration`) |
| `biobuzz/ServoTurretActuator`, `TurretServoCalibration` | Old servo test turret. `AimTestTeleOp` still refers to it. |
| `drive/TeleOpDrive` | Driving through Pedro (`follower.manual`), field/robot centric, slow mode |
| `drive/DriveDebug`, `MotorPortTest` | Drive troubleshooting |
| `flower/FlowerArm` | Two flower servos |
| `shooter/` | Flywheel (`Shooter`, `FlywheelController`, `BatteryMonitor`, `ShooterConstants`), `Intake`, `Transfer`, tuning OpModes |
| `pedro/` | Pedro `Constants` (tuned) and tuning procedures. `Tuning.tests()` passes `null` for Foresight: a recent change, reason unknown. Ask before touching. |

## Hardware config names

`fL fR bL bR` (drive), `pinpoint`, `shooter`, `intake`, `transfer`, `turret`, `turretHome`,
`limelight`, `flowerLeft`, `flowerRight`.

## Controls (gamepad1, `GeneralRelativityTeleOp`)

| Button | Action |
| --- | --- |
| X during INIT | Switch alliance RED / BLUE |
| Left stick / right stick X | Drive, strafe / turn |
| Y | Field centric / robot centric (rumble: 2 blips = field, 1 = robot) |
| Back | Reset field-centric forward |
| R3 | Slow mode on / off |
| L3 | Flower arm down / up |
| Left trigger (hold) | Intake in |
| Right trigger (hold) | SHOOT: feeds only when the flywheel is READY **and** the turret is on target |
| Right bumper (hold) | Transfer forward: waits for READY but not the turret (backup) |
| Left bumper (hold) | Transfer reverse |
| A | Shooter on / off |
| D-pad up / down | FAR / NEAR target (both 1680 right now) |
| X / B during the match | Tell the code which of your HIVE cells is UP (audience / far) |

Free: D-pad left, D-pad right, start. Keep the TeleOp's header comment up to date.

## Shooter (tuned, don't redesign)

- Volts, not power: `kS + kV × target + kP × error`. Power = volts ÷ battery voltage.
- Tuned: kS 0.7122, kV 0.004433, kP 0.02489, recovery boost 76 tps, target 1680 tps.
- READY = within 40 tps for 0.08 s. Feed only when READY.
- Max safe target = (11.5 × 0.85 − kS) / kV.
- Motor: goBILDA 5000-0002-4008 (5800 RPM, 28 ticks/rev), one motor, direct drive.

## Current robot vs. new robot

The code is tuned for the **Qual 1 robot**: limited-range turret, 1150 RPM motor through a
38T → 119T pulley, magnet switch, cable limits (`MIN_ANGLE`, `MAX_ANGLE`, `HOMING_WINDOW_DEG`).
Its turret, camera and Pedro values are dated 2026-12-03 in the comments.

The **new robot** is being built. Do new-robot work on its own branch, and ask before
deleting anything the current robot needs.

### New turret: BSRKR Infinite Turret

- **Unlimited rotation.** No cable wrap, no hard stops. Wires pass through a 10-channel
  rotating connection.
- **Drive:** goBILDA 1150 RPM motor (145.1 ticks per motor rev), belt and pulleys.
  **Pulley sizes not decided yet.** Ticks per turret degree = 145.1 × ratio ÷ 360.
- **Position sensor:** the turret motor's **built-in encoder**. No separate Through Bore.
  It reads the motor, not the turret, so a skipped belt tooth isn't seen until the turret
  passes the homing switch again. Keep re-zeroing at the switch and the "POSITION LOST" check.
- **Homing switch:** built into the turret base. Its 4-pin cable (GND, 3.3V, D CH1, D CH2)
  plugs straight into a Control Hub digital port. Which channel carries the signal, and
  whether it reads low at home (`HOME_ACTIVE_LOW`), must be tested on the robot.
- **Through the rotating connection:** channels 1–2 = launcher motor (−/+), 20 A continuous
  each; 5–8 = launcher encoder (GND, 3.3V, A, B); 3–4 = 12V and 9–10 = servo/RS485 (unused by GR).
  Don't exceed 30 A continuous total.
- **Launcher on the turret:** the same one shooter motor, its encoder through channels 5–8.
- **Transfer:** on the base, just below the turret plate. Scoring elements go up through the
  turret's center.
- **Limelight:** stays on the chassis. `VisionRelocalizer` stays, but every camera number
  must be re-measured on the new robot.
- Intake, transfer, flower arm and shooter carry over unchanged.

### Turret code changes for the Infinite Turret

- Remove `MIN_ANGLE` / `MAX_ANGLE` limits, `clamped`, and the `HOMING_WINDOW_DEG` sweep.
- **Shortest way around:** wrap the aim error to −180°..+180° (from +170° to −170° is 20°).
- **Homing:** after START only, turn slowly one way until the switch triggers. That takes at
  most one turret turn, so the time limit = one turn at `HOMING_POWER`, plus margin.
- Keep: the zero carried from Auto into TeleOp (`forgetHome()` in Auto and test OpModes),
  re-zeroing at the switch, `zeroSuspect` / POSITION LOST, kS/kP/kD/kV control, deadband.
- Re-measure everything on the new robot (`GEAR_RATIO`, `REVERSED`, `HOME_ANGLE`, gains,
  `TURRET_OFF_X/Y`) by following the turret guide.

## Field coordinates

- Pedro Visualizer frame: origin at the red audience corner, +x toward blue, +y toward the
  far (scoring) side, inches. The Visualizer field is about **141 in**, so its center is
  **(70.5, 70.5)** (`FieldConstants.OFFSET_X/Y`). Real fields vary: final offsets come from
  Limelight "off by" readings on a real field.
- `AutoPath` is drawn for one alliance only (`PATH_ALLIANCE = RED` is a guess: confirm).
  It isn't mirrored for the other alliance.

## Open questions (ask before building on these)

- Pulley tooth counts for the new turret.
- Homing switch signal channel and polarity (test on the robot).
- Which alliance `AutoPath` was drawn for.
- `RED_FORWARD_DEG` / `BLUE_FORWARD_DEG` in the TeleOp aren't measured yet.
- The HIVE's starting UP cells (`HiveTracker` TODO in Auto and TeleOp).
- Why `Tuning.tests()` passes `null` for Foresight.
- Shooting on the move: `SotmAim` from the guide isn't in the repo yet.

## Reference documents (Claude Docs, for people)

- General Relativity: Turret Tuning & Shooting on the Move Guide:
  https://claude.ai/artifact/RnWB9UgZ5dn1usgw5DCXWN
  (Parts A–B assume a limited-range turret: see "Turret code changes" above)
- Turret product page: https://bsrkrbotics.com/products/infinite-turret
