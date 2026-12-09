# CLAUDE.md

Notes for AI agents working on this repo. The [README](README.md) is the full manual: controls, tuning checklist, layout.

## Project

FTC team 28921 ITKAN Innovators, 2026–27 season (BIOBUZZ). Robot code on Pedro Pathing 3.0.2 and FTC SDK 12. Team repo: `FTC-28921-ITKAN-Innovators/innovators2026` (private), branch `master`, upstream `Pedro-Pathing/Quickstart`.

The robot has:
- a mecanum drive (SWYFT Drive V2, 110 mm wheels) with a Pinpoint and SWYFT odometry pods;
- a turret with 360° of travel that always tracks its own alliance's goal;
- a 72 mm flywheel UNDER the ball (4 SWYFT 72 mm steel flywheels stacked on one shaft), three 16 mm counter rollers on top, belted 50T : 35T, 1:1 from a 6000 rpm motor, fixed launch angle;
- an intake, a blocker and a "flower" mechanism.

The robot weighs about 25 lb.

## Build and test

```
JAVA_HOME="C:\Program Files\Android\Android Studio\jbr" ./gradlew.bat :TeamCode:compileDebugJavaWithJavac
```

There are no unit tests in the repo. Shot code is checked with small desktop `main()` programs compiled against `TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes`, the Pedro core jar and the RobotCore `classes.jar` from the Gradle cache.

## Shooting: how it fits together

- **No physics runs on the robot.** `shooting/ShotCalculator.java` only interpolates lookup tables. Keep it that way: the team wants the Control Hub to run lookups, not calculations.
- **The tables are generated** by the web app `tools/shot-calculator/index.html` (single file, no build step, system fonts only).
  - `shooting/ShotTable.java`: standing shots by distance. RPM, the scoring band (`RPM_MIN`/`RPM_MAX`) and time of flight.
  - `shooting/MovingShotTable.java`: shoot on the move. RPM and band changes plus the turret lead, by distance × radial speed × sideways speed.
  - Never hand-edit the numbers. Change the web app's inputs or physics, regenerate, and paste both files.
  - The web app's physics and the Java lookup must stay consistent: the grid layout and index formula are documented in `MovingShotTable.java`.
- **The physics, all in the web app:**
  - gravity, quadratic drag, and spin with Magnus lift, stepped 1 ms at a time (backspin, because the flywheel is under the ball; the app can also model an undershooter with topspin and a fixed hood);
  - the real BIOBUZZ HIVE geometry from the field CAD, with the target being the raised cell's tilted mouth;
  - ball-radius clearance to the lips and side walls, and a maximum angle into the cell;
  - shoot on the move as full 3D flights with the robot's velocity added to the ball;
  - the flywheel speed drop per ball and the recovery estimate;
  - the RPM is picked FRC 4414 (TideShot) style by default: the speed in the window whose weakest margin is biggest, out of speed down/up (÷ rpm wobble) and launch angle down/up (÷ angle wobble). *The steadiest RPM* (the old flattest line) is the other choice. Moving cells keep the standing shot's spot in the mouth, clamped to the middle half of the moving band.
  - Calibration is 4414's two steps: launch angle from slow-motion video, then one parked shot sets the wheel rpm per m/s (stored as efficiency).
  - `node tools/shot-calculator/regen.js` remakes both tables without a browser (robot settings, default efficiency); `--check` exits 1 if the committed tables are stale. It runs the page script in Node with a small fake DOM (indirect `(0, eval)`; a direct eval makes it about 10× slower).
  - Rows whose scoring window is under 40 rpm are dropped: the robot feeds only 20 rpm inside the band (`WINDOW_MARGIN_RPM`), so it could never shoot there.

  Not modelled: bounces, wheel growth, battery sag. The README table "What the physics includes" lists all of this; keep it accurate.
- **Flywheel speed control** (`subsystems/Flywheel.java`): a hybrid controller in robot code, not the hub's PIDF. Full power more than `BANG_BELOW_RPM` (150, tuned in simulation for the 5200 g·cm² wheel) under the target; feedforward (kS + kV·target, divided by battery volts) plus PI near it; motor off more than `COAST_ABOVE_RPM` over it. The control law is the hardware-free `Flywheel.Hybrid` class, checked on a laptop with a DC motor model. Its gains are untuned placeholders. `CONTROL = HUB_PIDF` is the fallback. The wheel idles at `IDLE_RPM` (2500) whenever it isn't shooting, in TeleOp (on from `start()`, A turns it off) and all auto (`idle()`; `update(NaN)` idles too, `update(0)` coasts).
- **Turret control** (`subsystems/Turret.java`): P + KS + two feedforwards: `ROBOT_TURN_FF` (robot rotation) and `DRIVE_FF` (how fast the aim turns as the pivot drives: `ShotCalculator.Solution.aimRateDegPerSec`, found by looking the aim, lead included, up again `AIM_RATE_STEP_SEC` ahead). D acts on turret speed minus the speed the feedforwards expect, so it doesn't fight them. No I part on purpose. The control law is the static `Turret.controlPower`, checked on a laptop (also closed loop with the real `ShotCalculator`). Gains are untuned.
- **Which CELL TeleOp aims at** (`BaseTeleOp.aimEndFor`): the end of our HIVE in the robot's half of the field (audience half = low y, scoring table half = high y), split at the HIVE pivot's y with `SIDE_SWITCH_IN` (3 in) of hysteresis. No operator button: the team asked that nobody has to say when the HIVE tips.
- **No-turret TeleOps** (`*NoTurretTeleOp.java`, `BaseTeleOp.fixedShooter()`): for when the turret encoder isn't fitted. `subsystems/TurretLock` sends the turret servos 0 power (their stop signal, so they resist turning) and never reads the encoder; `subsystems/HeadingAim` turns the whole robot so the shooter (`SHOOTER_FACING_DEG`, 180 = out the back) points along the shot calculator's aim while the driver holds shoot, and gates feeding on heading error. The turret TeleOps must keep working unchanged.
- **Simple shoot TeleOps** (`*SimpleShootTeleOp.java`, `BaseTeleOp.simpleShoot()`, also `fixedShooter()`): no aiming and no shot table. Right trigger spins to `Flywheel.SIMPLE_SHOOT_RPM` and feeds when within `READY_TOLERANCE_RPM`. Every other TeleOp leaves `simpleShoot()` false.
- **Autonomous** (`auto/QualiAuto.java` + `BlueQualiAuto`, `RedQualiAuto`): Pedro visualizer paths from `paths/*.pp`, built in `init()` with `Paths.line`/`curve` and `Interpolator.piecewise()` (short-way `Interpolator.linear`, same as the visualizer). Aims like TeleOp: `ShotCalculator` RPM and band; turret versions track the HIVE all auto, `(no turret)` versions (`fixedShooter()`) `follower.hold` a heading so the shooter faces the aim point at SHOOT steps. Each step aims at the CELL on the side of the next shooting spot (`FieldConstants.endFacing`). The paths and `FieldConstants` share one frame: audience at low y, red drivers at x 0, blue at x 144, field the same after half a turn.
- **Feeding** (`teleop/BaseTeleOp.java`, `subsystems/Flywheel.java`): the robot only feeds when the flywheel's *actual* speed is inside the scoring band, and the shot is valid, and the turret is on target. It holds when the speed leaves the band. It never shoots closer than the table's first distance. The driver's D-pad RPM offset shifts the band.
- **Shoot on the move on the robot:** turret-pivot velocity and acceleration are estimated from pose differences. The release point and release velocity are predicted `LATENCY_SEC` ahead, split into radial and sideways components, then looked up in `MovingShotTable`. If the shot becomes impossible for a moment while moving, the last good lead is kept for up to `LEAD_HOLD_SEC` (0.5 s) so the turret doesn't swing away and back; it still doesn't feed.

## Still placeholders or assumptions

Say so whenever results depend on these:
- **Launch angle 66°** is assumed: CAD shows a line at 24.01° from horizontal, read as the line through the wheel axles (90 − 24). Not confirmed.
- **Exit height** 14 in, **efficiency** 0.85 (calibrate from test shots), **ball mass** 25 g, **motor stall torque** 0.144 N·m. Spinning inertia is 5200 g·cm²: 4 SWYFT 72 mm steel flywheels at 1279 g·cm² each (SWYFT spec) plus about 80 estimated for the shaft, pulleys, rollers and motor. It only affects the web app's drop and recovery columns and the flywheel controller tuning, not the robot tables.
- `FieldConstants` HIVE pivots (blue 84.5, 72; red 59.5, 72) come from the field drawing, and which end starts raised from reading the manual: both unconfirmed on a real field. The goal is a CELL's mouth, 15.7 in from the pivot along y.
- Pinpoint pod offsets and the turret pivot come from robot v9-solar (X 142.25 mm, Y 0, pivot 47.9 mm forward). The Pedro Foresight constants are still untuned example values.
- The web app opens on test settings (undershooter, 70°, which is 20° from vertical). The robot's tables use the robot's settings (button *Use the robot's table settings*). Don't regenerate the tables from test settings.
- The cell mouth is treated as facing the robot. Off the HIVE beam's axis, the real opening is narrower.

## Working rules for this repo

- Never commit `.env*`, keys, tokens or credentials. Review the staged diff and scan for secrets before every commit.
- Push or deploy only when the team asks.
- Turret: always track the own-alliance goal, wrap immediately. Don't add a "hold" mode until the team has tested the current one.
- Docs are written in plain English for students: short sentences, concrete numbers, no jargon without a gloss.
