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
- Never change a test's limit to make it pass without asking first. A failing test means stop and report.
- Project files are only changed with the edit tool, never by a script or a shell command, so every change is visible.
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
| `PoseStorage` | Auto saves the pose, which cells are up and the estimated weight every loop; TeleOp continues from them once |
| `auto/AutoScoring` | Non-blocking shooter/intake/transfer for Auto (shot counting, time limits, never more than 4 pollen) |
| `auto/AutoField` | Every place Auto drives to: spots, waypoints, times |
| `auto/PathSafety` | Checks paths before driving: hive zone, midline, walls, loading zone |
| `auto/PollenSensors`, `auto/PollenCounter` | The two pollen beam breaks; counting to 4 and stopping the intake (Auto and TeleOp) |
| `auto/TipGuard` | Estimated weight in your cell: when it's safe to feed near a tip (Auto), "Pollen to tip" (TeleOp) |
| `lights/IndicatorLights` | The two indicator lights: colors, blinking, names. Auto could use it later |
| `biobuzz/` | Turret (`Turret`, `TurretActuator` = the interface both turret types use, `MotorTurretActuator`), Limelight (`VisionRelocalizer`), HIVE state (`HiveTracker`), field geometry (`FieldConstants`), tuning OpModes (`AimTestTeleOp`, `TurretMotorCalibration`) |
| `biobuzz/ServoTurretActuator`, `TurretServoCalibration` | Old servo test turret. `AimTestTeleOp` still refers to it. |
| `drive/TeleOpDrive` | Driving through Pedro (`follower.manual`), field/robot centric, slow mode |
| `drive/DriveDebug`, `MotorPortTest` | Drive troubleshooting |
| `flower/FlowerArm` | Two flower servos |
| `shooter/` | Flywheel (`Shooter`, `FlywheelController`, `BatteryMonitor`, `ShooterConstants`), `ShotCounter` (notices each shot), `Intake`, `Transfer`, tuning OpModes |
| `pedro/` | Pedro `Constants` (tuned on v1) and tuning procedures. `OLD_Constants_Nov24.txt` is an unused backup. `Tuning.tests()` passes `null` for Foresight: a recent change, reason unknown. Ask before touching. |

## Hardware config names

`fL fR bL bR` (drive), `pinpoint`, `shooter`, `intake`, `transfer`, `turret`, `turretHome`,
`limelight`, `flowerLeft`, `flowerRight`, `pollenA`, `pollenB` (digital), `ledHive`, `ledShoot` (servo).

## Controls (gamepad1, `GeneralRelativityTeleOp`)

| Button | Action |
| --- | --- |
| X during INIT | Switch alliance RED / BLUE |
| Left stick / right stick X | Drive, strafe / turn |
| Y | Field centric / robot centric (rumble: 2 blips = field, 1 = robot) |
| Back | Reset field-centric forward |
| R3 | Slow mode on / off |
| L3 | Flower arm down / up |
| Left trigger (hold) | Intake in. Stops by itself at 4 pollen (G407), with one long rumble |
| Right trigger (hold) | SHOOT: feeds only when the flywheel is READY **and** the turret is on target. Shoots whatever is loaded, 1 to 4: it never waits for 4 |
| Right bumper (hold) | Transfer forward. Shooter on: waits for READY, but not the turret (backup). Shooter off: runs right away (for clearing jams) |
| Left bumper (hold) | Transfer **and** intake reverse. Always works, even at 4 pollen |
| A | Shooter on / off |
| D-pad up / down | FAR / NEAR target (both 1680 right now) |
| D-pad right | 4-pollen limit off / on, if a pollen sensor fails. Both lights blink white twice |
| X / B during the match | Tell the code which of your HIVE cells is UP (audience / far) |

Free: D-pad left, start. Keep the TeleOp's header comment up to date.

## TeleOp: pollen limit, lights and "Pollen to tip"

Tested with a pretend robot only. **Not tested on the robot yet.** Rule numbers are from the competition manual (TU14).

- **The limit.** Same counting as Auto (`PollenCounter`). At the 4th pollen the intake stops, then runs backward for a
  moment in case a 5th got in.
- **No collecting while shooting.** After a shot with right trigger (or right bumper) held, the intake doesn't collect.
  Holding left trigger only moves the next pollen up to sensor A, or takes in a new one if the robot is empty. On the
  way it runs backward once, for `NUDGE_BACK_SEC`, to knock away the pollen waiting at the mouth. Let go of right
  trigger to collect again.
- **The count goes down only on a confirmed shot:** the flywheel slows down, or the pollen at sensor A is gone for
  `MISSED_SHOT_SEC` while feeding. One exception: if the intake runs for `MOVE_UP_LIMIT_SEC` and both sensors stay clear,
  the robot is empty, so the count starts again at 0.
- **Worst case in the pretend tests:** both triggers held for 2 minutes, pollen arriving nonstop. The most ever held was
  5, for 0.56 s in total. The robot shot 111.
- **Don't trust the limit until `NUDGE_BACK_SEC` is measured** (step 6 below). With a wrong value for the intake's speed,
  the pretend robot was over 4 for up to 25 s, and once held 6. G407 forgives a 5th that's quickly reversed out, but
  repeated moments with 5 or more are likely to be called STRATEGIC (major foul and yellow card), even if the robot
  pushes the extra ones out. Until then, don't hold both triggers in a pile of pollen.
- **No sensors, or limit off:** nothing stops the intake. The driver counts.
- **"CHECK THE POLLEN SENSORS"** on the screen: sensor B sees pollen but A doesn't, for longer than `SENSOR_ODD_SEC`
  while left trigger is held. Pollen in a line can't do that, so a sensor is probably dirty, bumped or unplugged.

| Light | What it shows |
| --- | --- |
| `ledHive` | Violet = your far cell is up. Orange = your audience cell is up. Blinking white = not sure: the camera hasn't seen the hive for `HIVE_LED_STALE_SEC` (2 s). Look, then press X or B |
| `ledShoot` | Off = flywheel off. Yellow = not ready. Green = ready, right trigger will shoot. Blinking = 4 pollen held, stop collecting (white if the flywheel is off) |

- **The lights** are goBILDA RGB Indicator Lights (3118-0808-0002). All colors are settings in `IndicatorLights`. The
  numbers come from goBILDA's product page: https://www.gobilda.com/rgb-indicator-light-pwm-controlled/. No red or blue,
  because they look like alliance colors.
- **Wiring:** plug them into the Control or Expansion Hub's own servo ports. 6V from a servo power module may only
  power servos (R613.C). They may be a little dimmer at the hub's 5V.
- **Rules:** nothing in the manual bans lights in INIT, but the code sends them nothing until START, and turns them off
  at STOP. They blink twice a second: more than 5 can be a problem (R202). A referee or inspector may ask you to change
  a light that's too bright.
- **"Pollen to tip"** on the screen is an estimate, from the same weights Auto uses. It counts only your robot's shots:
  not misses, and not your partner's. It starts again at 8 when the camera (or X / B) says the other cell is up. It stays
  at 1 until then, because many hives need 4 pollen, not 3. It never stops you from shooting.
- **Only pollen gets launched:** GR's intake doesn't take nectar and its launcher can't shoot nectar. So every scoring
  element the robot launches is a pollen, and the estimate adds 25 g for each one.
- **Auto to TeleOp:** which cells are up and the estimated weight carry over. The camera, X and B correct them. Without
  Auto (practice), TeleOp starts from the manual's setup: red's audience cell up, blue's far cell up.

### To test on the robot

Do steps 11, 12, 28 and 29 of "Before auto-cycles can merge into main" first: the shooter, the camera and the sensors.

1. Lights: nothing lights up in INIT (check what they do with no signal, too). Check every color under gym lighting, from
   where the driver stands. Violet turning white? Lower `FAR_COLOR` a little.
2. Tip the hive by hand: `ledHive` changes. Cover the camera: it blinks white after 2 s. Press X, then B: it follows.
3. `ledShoot` is green exactly when right trigger shoots.
4. Load 4 pollen by hand, then hold **only right trigger**: do pollen 2 to 4 reach the transfer with the intake off?
   The code assumes they don't, so the driver holds left trigger too.
5. Set `ROLL_UP_SEC` (a pollen stopped at B rolls clear of it; too long lets a 5th in), `MOVE_UP_LIMIT_SEC` (the next
   pollen reaches A after a shot) and `MISSED_SHOT_SEC` (longer than a pollen takes from A to the flywheel). All three
   are in `PollenCounter`. Then feed 6 pollen as fast as you can: it ends with 4 or fewer, with one long rumble.
6. **`NUDGE_BACK_SEC`, before you trust the pollen limit.** It should move the line back a little more than one pollen. Hold
   both triggers for 2 minutes while someone keeps feeding pollen into the intake, and film it in slow motion from the
   side. Try 0.15, 0.20, 0.25, 0.30 and 0.35. Goal: never 6, and no more than 1 second over 4 in total. Keep the best
   one, then film it twice more. Measure again if the intake's motor, gearing or wheels change.

   | `NUDGE_BACK_SEC` | Most pollen held | Total time over 4 (s) | Date |
   | --- | --- | --- | --- |
   | 0.25 (pretend robot only) | 5 | 0.56 | 2026-12-23 |
   | | | | |

7. Unplug sensor A, then B: the warning shows when it should, and D-pad right gets the intake back.
8. Left bumper at 4 pollen: the intake and the transfer both run backward.
9. Tip the hive in Auto, then start TeleOp: the turret aims at the new cell, and "Pollen to tip" says about 8.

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
- **Auto:** waits up to `HOMING_TIME_LIMIT_SEC` + 1.5 s for the turret. If it isn't homed, Auto doesn't
  shoot at all, but it still parks.
- `HOMING_POWER` changes where the switch triggers: trim `HOME_ANGLE` again after any change.

The turret tests are steps 1 to 7 of "Before auto-cycles can merge into main".

## Auto: how it decides

Explained simply, for judges. Rule numbers are from the competition manual (TU14).

- **The order.** Shoot the 4 preloads, then do pickup cycles (garden, flower 1, flower 2), then park. A cycle is: drive
  there, pick up, drive back, shoot. If a cycle can't run, Auto skips it and tries the next one.
- **The time budget.** Auto lasts 30 seconds. Before each cycle, the robot asks: "Can I finish this whole cycle and
  still park, with 2 seconds to spare?" If not, it skips it. A half-finished cycle scores nothing and could cost the park.
- **Is the robot full or empty?** Two light beams watch the pollen. Beam A is next to the transfer: when it stays clear,
  the robot is empty, so it stops shooting instead of wasting time. Beam B is near the intake and counts pollen coming
  in. At the 4th, the intake stops, then runs backward for a moment in case a 5th got in, because a robot may hold only
  4 (G407). If a beam looks broken at the start, Auto uses timing instead.
- **Which cell is up?** The camera reads the tags under the hive. The turret always aims at the cell that's up, because
  that's the only allowed way to tip the hive (G417).
- **Tipping.** Shooting at a cell that's going down can stop the tip (10.5.1). So the robot adds up the weight in the
  cell. Close to a tip, or when the partner may be shooting too, it shoots one pollen and waits until the camera shows
  that the same cell is still up. That works whether a hive tips at 3 pollen or at 4. If the camera goes blank, it stops
  shooting, because a swinging hive looks blank too. If the camera never worked and the partner isn't shooting first, it
  fires all 4 preloads, because most hives need them.
- **Changing sides.** After a tip, the other cell is up, on the other side of the hive. If there's time, the robot drives
  around the hive and shoots the rest from there. If not, it keeps the pollen and parks.
- **Parking and the detour.** Any part of the robot inside the loading zone counts (10.5.4), so it only drives in a little
  way. If something blocks it, it backs off and tries the other park spot once. If that's not safe, or there's no time,
  it stays put.
- **Safety checks.** Before every drive, the robot checks the whole path: would any part of it touch the hive (G417) or
  cross the middle of the field (G402)? If so, it doesn't drive. If it gets bumped too close while driving, it stops,
  then parks only if there's a safe way. It never drives under the hive, so falling pollen can't land in it (G409).
- **Red and blue.** Only the red route is drawn by hand. The field looks the same after half a turn, so the code turns the red
  route around to make the blue one, then checks it again.

## Auto: tipping and parking

Rule numbers are from the competition manual (TU14). **Not tested on the robot yet.**

- **A tip is worth 20 points** (Table 10-2). The only allowed way to tip the hive is launching into the UP cell
  (10.5.1, G417). Launching at the cell going DOWN while the hive tips can stop the tip (10.5.1), so the code never
  feeds when a tip may be happening.
- **Weights: COACH'S ESTIMATE, NOT IN THE MANUAL: CHECK ON A REAL HIVE.** The manual only says the hive tips when
  enough is launched. The settings are in `auto/TipGuard`: tips at 195 g, pollen 25 g, nectar 40 g. By this estimate an
  empty cell tips with 8 pollen or 5 nectar, and the starting cell with 3 more pollen (3 nectar + 3 pollen).
- **Coach's observation from real matches (2026-12-23):** the starting cell often needs **4** pollen, not 3. Real hives
  vary. With the camera, both work: the robot checks after the 3rd pollen, and fires the 4th only if the cell is still up.
- **The starting UP cell has 3 nectar in it** (this one IS in the manual, 10.3.1).
- **Near a tip, or while the partner may be shooting:** one pollen at a time. The next one waits for a new camera
  reading that shows the same cell still up. No reading for 3 s: stop shooting and keep the pollen.
- **No camera** (it hasn't recognized your hive once since START): with partner NO, fire `NO_CAMERA_PRELOAD_SHOTS` (4)
  preloads. The risk: if the hive tips at 3, the 4th can hit it while it's still tipping (10.5.1). With partner YES,
  nothing is fired blind.
- **After a tip:** stop, set the estimate to 0, and drive to the shooting spot on the other side if there's time.
- **Partner:** press Y during INIT for "partner shoots preloads first: yes / no". It starts on YES, the careful choice.
- **At most 4 pollen or nectar in the robot (G407).** `PollenCounter` counts pollen at sensor B. At the 4th it stops the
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

Until the camera is measured on v2, it may not see the cell. Then the "no camera" rule above decides.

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

## Before auto-cycles can merge into main

Do these in order: later steps depend on earlier ones. `auto-cycles` already contains `infinite-turret`, so this
merge brings in both. Everything here is either a guess or a v1 number until it's checked.

**Stage 1** is enough to compete, straight from this branch. **Stage 2** adds pickups, changing sides and the second
park spot. Merge after both.

### Stage 1: minimum Auto

The goal: shoot preloads and tip the hive, leave the wall, and park in one spot. Most hives need all 4 preloads. If one
tips at 3, the 4th stays in the robot. The pollen sensors aren't needed yet.

**Turret** (Auto doesn't shoot without it)

1. `TurretMotorCalibration`, turning by hand: find the switch's channel, check `HOME_ACTIVE_LOW` and
   `REVERSED`, and check that the switch zone is under `MAX_ZONE_DEG` (30°).
2. Same OpMode: measure `GEAR_RATIO`, enter it, then set `GEAR_RATIO_CONFIRMED = true`.
3. Time one full turn at `HOMING_POWER`: set `HOMING_TIME_LIMIT_SEC` to that plus a margin.
4. Unplug the switch: homing must stop at the time limit.
5. Measure `HOME_ANGLE`, `TURRET_OFF_X/Y` and the gains (turret guide). Then +170° to −170° must move
   20°, and several full turns must not show POSITION LOST. (`TURRET_OFF_X/Y` is measured from the odometry point, so
   if step 8 changes that point, measure them after step 8.)
6. With the hive behind the robot, drive slowly side to side: the turret doesn't jerk back and forth.
7. Pass the switch both ways many times: "last correction" stays under 1 degree.

**Driving and robot size**

8. Pinpoint pod offsets, from the robot's center (`pedro/Constants`), then run the Pedro tuning again: v2 weighs
   something different from v1.
9. `ROBOT_WIDTH_IN`, `ROBOT_LENGTH_IN`, `ROBOT_HEIGHT_IN`, `POINT_TO_FRONT_IN` and `POINT_TO_LEFT_IN` (`PathSafety`). Use
   the wall readings in "Why does `path1` end 2.1 in past the red wall?": parking depends on them. Taller than 13 in?
   Check the hive zone again before driving near it.
10. Flower arm: check `STOWED`. The arm moves there at START.

**Shooter and camera**

11. Shoot 4 with the new turret: the wheel gets READY, and "Shots fired" shows 4 (`SHOT_DIP_TPS`). Also check
    `NO_SHOT_TIMEOUT_SEC` and `ONE_FEED_LIMIT_SEC`: longer than a normal gap between shots.
12. Camera numbers in `VisionRelocalizer` (turret guide Part C): `CAM_FWD_IN`, `CAM_LEFT_IN`, `CAM_UP_IN`, `CAM_YAW_DEG`,
    `CAM_PITCH_DEG`. From the starting spot, the screen must show the right cell up. Tip the hive by hand: it must change.
    Without the camera, Auto fires all 4 blind with partner NO, and doesn't shoot at all with partner YES.

**On a real field: measure**

13. Tape-measure the field size and center (`OFFSET_X/Y`), the hive frame, and both loading zones
    (`RED_LOADING_ZONE`). Check that blue's loading zone is red's after half a turn.
14. Check the starting spot (`RED_START`) for red and for blue. The robot must touch the wall and stay on its own side
    (G304). Shoot 4 from there: they must go in. If not, move the spot or change the flywheel target.
15. Hive: **count how many pollen tip a real hive's starting cell (3 nectar in it), 5 times, on as many fields as
    possible.** Write down every count, not just the average. Also count for an empty cell, and weigh a pollen and a
    nectar. Set `TIP_THRESHOLD_G`, `POLLEN_G`, `NECTAR_G` so the starting cell's predicted tip is the LOWEST count you saw. `TIP_CHECK_SEC`: film from the pollen leaving the robot until the hive moves,
    and use the slowest.

**Set up `AutoField`** (red only)

16. Draw `SHOOT_1` in the Pedro Visualizer. 4 shots from there must go in. Then set its `confirmed` to true.
17. Draw waypoints for `PARK_A` (the straight way from the start crosses the hive zone), then set its `confirmed` to true.
18. Set `confirmed` to **false** for `GARDEN`. Leave it false for `FLOWER_1`, `FLOWER_2`, `SHOOT_2` and `PARK_B`.
    Why `SHOOT_1` is on and `GARDEN` is off: with no shooting spot confirmed, Auto drives to the garden with the intake
    on. Without sensors nothing counts the pollen, so the robot could hold more than 4 (G407).
19. INIT must say "ready" for park A, for red AND blue. Keep park A picked: B isn't confirmed, so the robot wouldn't park.

**On a real field: drive**

20. Drive the path to park A alone, slowly first, with someone ready to press stop.
21. **Park A must end clearly over the loading zone tape:** look straight down at the front edge. It should be about 2 in
    past the tape, and never less than 1 in. Do it 5 times for red and 5 for blue.
22. Time these 5 times and use the slowest: `PARK_SEC`, `DRIVE_TIME_LIMIT_SEC`, `PRELOAD_TIME_LIMIT_SEC`.
23. Tip the hive with preloads: shooting pauses after the 3rd. Still up: it fires the 4th. Tipped: it keeps the 4th. Try partner YES and NO. Ask your partner
    how long they shoot, and set `PARTNER_SHOOTING_SEC`.
24. Run the whole Auto 5 times as red and 5 as blue. It must finish before 30 seconds, and nothing may move after Auto
    ends (G403).
25. Start TeleOp right after Auto: the position, alliance and turret zero carry over.

### Stage 2: full Auto

**Robot and garden**

26. `FLOWER_ARM_REACH_IN` (`PathSafety`), with the flower arm down.
27. Fix the garden spot, using the wall readings from step 9, so INIT shows no WALL WARNING.

**Intake and pollen sensors**

28. Mount beams A and B, check their names and `A_ACTIVE_LOW` / `B_ACTIVE_LOW` by blocking each one by hand, then set
    `SENSORS_INSTALLED = true`.
29. Film the intake in slow motion. `POLLEN_PASS_SEC`: how long one pollen blocks B (if unsure, go shorter).
    `EMPTY_CONFIRM_SEC`: longer than the last pollen takes from A to the flywheel. `PUSH_OUT_SEC`: pushes out a 5th, keeps
    the 4th. Also check `DEBOUNCE_SEC` and `FULL_CONFIRM_SEC`. Then feed 6 as fast as you can: it must end with 4 or fewer.
30. `JAM_CURRENT_AMPS`: run "Intake: Current + Direction Check" (steps at the top of `IntakeCurrentCheck`). It stays 0
    (off) until then. After setting it, do 10 normal pickups: the intake must not reverse by itself.
31. Flower arm: check `DEPLOYED`, and time `ARM_UP_SEC`.

**On a real field: measure**

32. Check that blue's garden and flowers are red's after half a turn.

**Draw the spots** (red only, in the Pedro Visualizer). Set `confirmed` to true one at a time.

33. `SHOOT_2`, with waypoints around the hive: 4 shots from there must go in, and the camera must show the right cell up.
    Check the camera at `SHOOT_1` too.
34. `GARDEN`: set `confirmed` back to true, once steps 27 to 29 are done.
35. `FLOWER_1` and `FLOWER_2`, with waypoints if the way there goes past the hive.
36. Waypoints for `PARK_B`. INIT must say "ready" for every spot, for red AND blue.

**On a real field: drive**

37. Drive each new path alone, slowly first, with someone ready to press stop.
38. Park B must end clearly over the tape, like park A in step 21, for red and blue.
39. Time everything 5 times and use the slowest: each spot's `pickupSec` and `cycleSec`, `MOVE_SIDES_SEC`,
    `CYCLE_AIM_LIMIT_SEC`, `CYCLE_SHOOT_LIMIT_SEC`. Check the times from step 22 again.
40. Put a box in front of the park spot: the robot must back off and use the other one. Set `BLOCKED_SPEED`,
    `BLOCKED_SEC`, `BLOCKED_FAR_IN`, `BACK_OFF_IN`, `BACK_OFF_LIMIT_SEC` and `DETOUR_SEC`.
41. Push the robot toward the hive while it drives slowly: it must stop before touching (`BUMP_STOP_IN`,
    `PATH_MARGIN_IN`).
42. Tip the hive with preloads: now the robot must change sides and shoot the 4th from there.
43. Run the whole Auto again, 5 times as red and 5 as blue, with the same checks as step 24.
44. Measure `RED_FORWARD_DEG` and `BLUE_FORWARD_DEG` (TeleOp).

**Merge**

45. Remove the "placeholder" comments for everything you measured, and write the date. Build, commit, then merge.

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
- Do pollen 2 to 4 reach the transfer with the intake off? The code assumes they don't.
- Do the indicator lights count toward the 8-servo limit (R503)? Ask an inspector.

## Reference documents

- General Relativity: Turret Tuning & Shooting on the Move Guide
  (ask Ms. Screen for the link).
  (Parts A–B assume a limited-range turret: see "How the turret code works" above)
- Turret product page: https://bsrkrbotics.com/products/infinite-turret
