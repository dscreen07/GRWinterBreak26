# General Relativity (FTC 9371): robot code (BIOBUZZ, 2026-27)

This is the robot code for FTC team General Relativity. Scoring elements are **pollen** and
**nectar**. The coach is Ms. Screen. A high school student reads, changes and presents this
code, so it must stay easy for him to understand.

Repo: `dscreen07/GRWinterBreak26`, branch `main`. This is **v2 of the Qual 1 robot**: the same
mechanisms, plus the BSRKR Infinite Turret. The Qual 1 (v1) code lives in the old
`dscreen07/GeneralRelativity9371` repo.

Before changing anything, read the files involved. Don't assume this file is up to date:
if the code and this file disagree, the code is right. Point out the difference.

## Hard rules

1. **Nothing moves during INIT.** FTC rules. Constructors and INIT code may find hardware,
   reset encoders, start the Limelight, set a pose and read buttons. No `setPower`,
   `setPosition`, `follower.update()`, or anything else that can move a motor or servo before
   START. Homing and stowing happen after START.
2. **One gamepad.** One student drives and scores. Everything in matches is on `gamepad1`.
   Tuning OpModes (`AimTestTeleOp`) also use `gamepad2`.
3. **Everything reads as written by the team.** Never name or credit the software or assistants
   used to write it: not in code, comments, file names, commit messages or pull requests.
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

- Small changes, one idea per commit.
- **Straight to `main`, after a successful build:** changes that only touch comments or
  `PROJECT_NOTES.md`, or that add a safety limit.
- **On its own branch until it's tested on the robot:** anything that changes how the robot
  moves or aims.
- Explain each change in plain words, so the student can explain it to judges.
- Prefer changing an existing file over adding one. Don't leave unused files behind.
- When unsure about hardware, wiring or a rule, ask instead of guessing.
- Build, from the project folder (uses the Java that comes with Android Studio):
  `JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home" sh ./gradlew :TeamCode:assembleDebug`
- Pedro Pathing: `com.pedropathing:revhub:3.0.2`, `tuning:1.0.3`, Ivy `pedro:1.1.1`.
  Check the real API in those versions before using a method.
- Don't open anything outside `~/FTC` without asking Ms. Screen first.
- Game rules and field facts come only from the manual in `~/FTC/reference`. No web sources for those.
- Pedro Pathing, Ivy and the FTC SDK: the official docs and their GitHub repos are fine. Say which page you used.
- Any other web search: ask Ms. Screen first.
- Whenever a web source affects code or notes, say so when you explain the change.

## Project layout (`TeamCode/.../teamcode`)

| File / folder | What it is |
| --- | --- |
| `GeneralRelativityTeleOp` | Competition TeleOp: Pedro driving, turret aiming, shooter, intake, transfer, flower arm |
| `AutoPath` | Auto (Ivy commands): shoot preloads, pickup cycles, park, all inside a time budget. The order is at the top of the file |
| `Alliance` | RED/BLUE, picked with X during INIT. Static: carries from Auto to TeleOp. |
| `PoseStorage` | Auto saves the pose every loop; TeleOp continues from it once, then clears it |
| `auto/AutoScoring` | Non-blocking shooter/intake/transfer for Auto (shot counting, time limits, never more than 4 pollen) |
| `auto/AutoField` | Every place Auto drives to: spots, waypoints, times |
| `auto/PathSafety` | Checks paths before driving: hive zone, midline, walls, loading zone |
| `auto/PollenSensors`, `auto/TipGuard` | The two pollen beam breaks; when it's safe to feed near a tip |
| `biobuzz/` | Turret (`Turret`, `TurretActuator` = the interface both turret types use, `MotorTurretActuator`), Limelight (`VisionRelocalizer`), HIVE state (`HiveTracker`), field geometry (`FieldConstants`), tuning OpModes (`AimTestTeleOp`, `TurretMotorCalibration`) |
| `biobuzz/ServoTurretActuator`, `TurretServoCalibration` | Old servo test turret. `AimTestTeleOp` still refers to it. |
| `drive/TeleOpDrive` | Driving through Pedro (`follower.manual`), field/robot centric, slow mode |
| `drive/DriveDebug`, `MotorPortTest` | Drive troubleshooting |
| `flower/FlowerArm` | Two flower servos |
| `shooter/` | Flywheel (`Shooter`, `FlywheelController`, `BatteryMonitor`, `ShooterConstants`), `Intake`, `Transfer`, tuning OpModes |
| `pedro/` | Pedro `Constants` (tuned on v1) and tuning procedures. `OLD_Constants_Nov24.txt` is an unused backup. `Tuning.tests()` passes `null` for Foresight: a recent change, reason unknown. Ask before touching. |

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
| Right bumper (hold) | Transfer forward. Shooter on: waits for READY, but not the turret (backup). Shooter off: runs right away (for clearing jams) |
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

## Values carried over from v1

- The turret, camera and Pedro values in the code are from v1. They are **starting points only**:
  re-measure or re-tune them on this robot.
- The turret code is written for the Infinite Turret. **Never run it on the v1 turret:** it has no
  cable limits, so it could wrap and tear the wires.
- Only the turret values marked in the code and the camera yaw and pitch are dated 2026-12-03.

## Turret: BSRKR Infinite Turret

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
- **Limelight:** on the chassis, but it may have moved since v1. Re-measure every camera number
  in `VisionRelocalizer` (turret guide Part C) before trusting vision corrections.
- Intake, transfer, flower arm and shooter carry over unchanged.

### How the turret code works

Tested with a simulated turret only. **Not tested on the robot yet.**

- **Motor off until the ratio is set:** `GEAR_RATIO` is a placeholder (the v1 pulleys). The turret motor
  stays off until `GEAR_RATIO_CONFIRMED = true`. `TurretMotorCalibration` still moves it.
- **Shortest way around:** the aim error is wrapped to −180°..+180° (from +170° to −170° is 20°).
  When the target is more than `FLIP_KEEP_DEG` (170°) away, the turret keeps turning the way it's
  already turning, so it can't switch back and forth.
- **Homing:** after START only, turn one way (`HOMING_DIR`) until the turret has passed all the way over
  the switch. Zero = the center of the switch zone. If it starts on the switch, that first pass is
  ignored. After `HOMING_TIME_LIMIT_SEC` the motor turns off and the screen shows HOMING FAILED.
- **Re-zeroing:** only on passes in the homing direction, slower than `MAX_REZERO_SPEED_DEG_S`. Homing
  itself isn't held to that speed limit. A correction over 12° means POSITION LOST: the turret stops.
- **Auto to TeleOp:** the zero carries over. Auto and the test OpModes call `forgetHome()` to home fresh.
- **Auto:** waits up to `HOMING_TIME_LIMIT_SEC` + 1.5 s for the turret. If it isn't homed, Auto skips the
  preloads and still drives path1.
- `HOMING_POWER` changes where the switch triggers: trim `HOME_ANGLE` again after any change.

### Turret: test on the robot, in this order

1. `TurretMotorCalibration`, turning by hand: find the switch's channel, check `HOME_ACTIVE_LOW` and
   `REVERSED`, and check that the switch zone is under `MAX_ZONE_DEG` (30°).
2. Same OpMode: measure `GEAR_RATIO`, enter it, then set `GEAR_RATIO_CONFIRMED = true`.
3. Time one full turn at `HOMING_POWER`: set `HOMING_TIME_LIMIT_SEC` to that plus a margin.
4. Unplug the switch: homing must stop at the time limit.
5. Measure `HOME_ANGLE`, `TURRET_OFF_X/Y` and the gains (turret guide). Then +170° to −170° must move
   20°, and several full turns must not show POSITION LOST.
6. With the hive behind the robot, drive slowly side to side: the turret doesn't jerk back and forth.
7. Pass the switch both ways many times: "last correction" stays under 1 degree.

## Auto: tipping and parking

Rule numbers are from the competition manual (TU14). **Not tested on the robot yet.**

- **A tip is worth 20 points** (Table 10-2). The only allowed way to tip the hive is launching into the UP cell
  (10.5.1, G417). Launching at the cell going DOWN while the hive tips can stop the tip (10.5.1), so the code never
  feeds when a tip may be happening.
- **Weights: COACH'S ESTIMATE, NOT IN THE MANUAL: CHECK ON A REAL HIVE.** The manual only says the hive tips when
  enough is launched. The settings are in `auto/TipGuard`: tips at 195 g, pollen 25 g, nectar 40 g. By this estimate an
  empty cell tips with 8 pollen or 5 nectar, and the starting cell with 3 more pollen (3 nectar + 3 pollen).
- **The starting UP cell has 3 nectar in it** (this one IS in the manual, 10.3.1).
- **Near a tip, or while the partner may be shooting:** one pollen at a time. The next one waits for a new camera
  reading that shows the same cell still up. No reading for 3 s: stop shooting and keep the pollen.
- **After a tip:** stop, set the estimate to 0, and drive to the shooting spot on the other side if there's time.
- **Partner:** press Y during INIT for "partner shoots preloads first: yes / no". It starts on YES, the careful choice.
- **At most 4 pollen or nectar in the robot (G407).** `AutoScoring` counts pollen at sensor B. At the 4th it stops the
  intake right away. If B clears within `FULL_CONFIRM_SEC`, that pollen was only passing, and the intake restarts. If B
  stays blocked, the intake runs backward for a moment, because no sensor can see a 5th behind the 4th. The first three
  don't stop the intake: they would sit at B with nothing to push them in. Without working sensors there's no count.
- **Other limits:** stay off the other alliance's side in Auto (G402).
  Don't catch what falls out of a tipped hive (G409): the robot never drives under the hive.
- **PARK** needs only part of the robot in the loading zone, tape included (10.5.4, 9.3). `Parked: YES` on the screen
  means the code thinks any part is inside.
- **Where red's loading zone is:** x 0 to 11, y 94.2 to 117.2. The size is in the manual (9.3); the y values are worked
  out from the tile seams in Figures 9-3 and 9-4. Check them with a tape measure.
- **Park spots are calculated** from `PARK_INSIDE_IN` (2 in past the tape) and the odometry-point settings in
  `PathSafety`, so they stay right when those are measured again. From the start, a straight drive there crosses the
  hive zone, so the park spots need waypoints.

Measure on v2: `POLLEN_PASS_SEC` (one pollen rolling past B; if unsure, go shorter) and `PUSH_OUT_SEC` (pushes out a 5th,
keeps the 4th).

Measure on a real hive: the weights, and `TIP_CHECK_SEC` (a pollen leaving the robot until the hive visibly moves;
use the slowest). Until the camera is measured on v2, it may not see the cell, and then Auto holds shots back.

## Pre-match checklist

- [ ] Place the turret **just before the switch, in the homing direction**. The INIT screen says which
      way it turns. Past the switch, it needs almost a full turn to home, and Auto loses shooting time.
- [ ] Check the alliance on the INIT screen (X switches it).

## To measure on v2

### Why does `path1` end 2.1 in past the red wall?

The math: the end pose is x = 8.2, facing the wall. The front is 10.3 in ahead of the odometry point, so it
would be at 8.2 − 10.3 = −2.1. The wall should be at x = 0. Don't change `path1` until the cause is known.

First, take these readings. Use `AimTestTeleOp` (it shows the pose), push the robot by hand, and don't
restart the OpMode between readings:

1. Front flat on the red wall (heading 180): write down x as `x1`.
2. Turn the robot around, back flat on the same wall (heading 0): write down x as `x2`.
3. Tape-measure the robot from front to back, with bumpers and intake: `L`.
4. Work out where the code thinks the wall is: `W = (x1 + x2 − L) ÷ 2`.

Then check each possible cause:

- **Robot size:** compare `L` with `ROBOT_LENGTH_IN` (15, an estimate), and measure the width too. The length
  can't cause the 2.1 in by itself: it only moves the calculated back edge. But a wrong `L` makes `W` wrong.
- **Odometry point:** point to front = `x1 − W`. Compare it with `POINT_TO_FRONT_IN` (10.302, from v1).
  For `POINT_TO_LEFT_IN`, do the same with the left and right sides flat on the audience wall, reading y.
- **Field zero:** `W` should be close to 0. If it isn't, the starting pose or the field zero is off. Put the
  robot on its starting spot and tape-measure from the walls to the odometry point: it should match the start pose.
- **Pose (the likely cause):** `path1` was drawn in the Pedro Visualizer with the robot's box centered on the
  pose. But the pose is really the odometry point, which is 10.3 in from the front on v1, not 7.5. Drawn as a
  center, the front would be 8.2 − 7.5 = 0.7 in from the wall, which fits. The readings above will confirm it.

**Recommendation for v2:** measure the Pinpoint pod offsets from the robot's **geometric center**. Then the pose is
the center, and Visualizer drawings match the real robot. After that:

- Measure everything else from the center too: `POINT_TO_FRONT_IN` and `POINT_TO_LEFT_IN` (they become half the
  length and half the width), `TURRET_OFF_X/Y`, and the camera position in `VisionRelocalizer`.
- Re-check every path end against the WALL WARNING on Auto's INIT screen.

## Field coordinates

- Pedro Visualizer frame: origin at the red audience corner, +x toward blue, +y toward the
  far (scoring) side, inches. The Visualizer field is about **141 in**, so its center is
  **(70.5, 70.5)** (`FieldConstants.OFFSET_X/Y`). Real fields vary: final offsets come from
  Limelight "off by" readings on a real field.
- `AutoField` holds RED numbers only. BLUE is worked out from red by turning every spot and waypoint 180° around
  the center (70.5, 70.5), heading too. Not mirrored: the field looks the same after half a turn. The converted paths
  get their own safety check on the INIT screen and again before each drive.
- Blue starts on the FAR wall, facing the blue wall. The INIT screen says where to place the robot.
- Auto starts at heading 180, facing the red side wall, so the robot faces the garden right after
  launching. The robot itself doesn't face the hive; the turret aims at it.

## Open questions (ask before building on these)

- Pulley tooth counts for the Infinite Turret (`GEAR_RATIO` is a placeholder until then).
- Homing switch signal channel and polarity (test on the robot).
- `RED_FORWARD_DEG` / `BLUE_FORWARD_DEG` in the TeleOp aren't measured yet.
- Why `Tuning.tests()` passes `null` for Foresight.
- Shooting on the move: `SotmAim` from the guide isn't in the repo yet.

## Later

- In TeleOp, stop the intake at 4 pollen and rumble the gamepad (same counting as Auto), so the driver doesn't have
  to count.
- goBILDA LEDs in TeleOp to show (1) which of your cells is up (far / audience / unknown), (2) 4 pollen held, (3) the
  flywheel spinning up and at speed. Colors and patterns to be decided with the drivers. The pollen count and hive
  state already exist in the Auto code.

## Reference documents

- General Relativity: Turret Tuning & Shooting on the Move Guide
  (ask Ms. Screen for the link).
  (Parts A–B assume a limited-range turret: see "How the turret code works" above)
- Turret product page: https://bsrkrbotics.com/products/infinite-turret
