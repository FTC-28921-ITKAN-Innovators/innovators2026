# innovators2026

Robot code for **FTC Team 28921, ITKAN Innovators**, for the 2026-2027 season.

The code is built on the [FTC SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) and the [Pedro Pathing 3 Quickstart](https://github.com/Pedro-Pathing/Quickstart). Right now it has the TeleOp only. There is no autonomous yet.

> **Status:** compiles, but **not tested on the robot yet**. Many values are placeholders: work through the [tuning checklist](#tuning-checklist) before driving.

---

## TeleOps

Pick the one for your alliance. On the Driver Station they're grouped under **Blue** and **Red**:

| OpMode | Alliance | Driving style |
| --- | --- | --- |
| **Blue Field Centric** | Blue | Field-centric |
| **Blue Robot Centric** | Blue | Robot-centric |
| **Red Field Centric** | Red | Field-centric |
| **Red Robot Centric** | Red | Robot-centric |

- **Field-centric:** pushing the stick forward always drives away from the drivers, whichever way the robot faces.
- **Robot-centric:** pushing the stick forward drives the way the robot faces.

The alliance sets which goal the turret aims at and where the robot starts. Apart from alliance and driving style, all four are the same. The **driver** (gamepad 1) runs everything, and the **operator** (gamepad 2) can also adjust the turret aim.

### Before pressing start (INIT)

1. **Pick the right alliance's TeleOp.** The turret aims at that alliance's goal.
2. **Turret:** the first INIT after the robot powers on zeroes the turret. It must be pointing **straight forward** at that moment.
3. **Robot position:**
   - If an autonomous ran just before, TeleOp starts from where the auto ended.
   - Otherwise it assumes the robot is on the alliance start spot set in `FieldConstants`, so put it there.

### Driver controls (gamepad 1)

| Input | Action |
| --- | --- |
| Left stick | Drive and strafe |
| Right stick X | Turn |
| Right bumper (hold) | Precision driving (slow) |
| **Left trigger** (hold) | Intake |
| Left bumper (hold) | Outtake (spit balls out) |
| **Right trigger** (hold) | **Shoot**: spins up the flywheel, then opens the blocker and feeds only when the shot can go in: the flywheel's **actual** speed is inside the band that scores from here, **and** the turret is on target. If the speed leaves that band (too slow after a shot, or too fast), or there's no possible shot (too close to the HIVE, too far, or moving in a way that can't score), feeding stops and the blocker closes |
| A | Flywheel on/off |
| D-pad up / down | Flywheel speed +100 / -100 RPM (added to the speed the shot table picks) |
| B | Reset the flywheel speed adjustment to 0 |
| D-pad left / right | Turret aim 5° left / right per press (big steps) |
| Y | Clear a turret fault |
| Right stick button (hold 1 s) | Re-zero the turret (point it straight forward first) |
| Left stick button | Switch the flower mech between its two positions |
| X | Auto-hold on/off (holds the robot's position when the sticks are released) |
| Start | Field-centric only: make the way the robot faces now "forward" |

The driver's controller **rumbles** when the flywheel reaches its target speed.

### Operator controls (gamepad 2)

| Input | Action |
| --- | --- |
| Left / right bumper | Turret aim 1° left / right per press (fine steps; the driver's D-pad does 5°) |

The driver and the operator both change the same aim adjustment, which shows on telemetry as `trim`. The turret keeps tracking the goal with that adjustment applied.

### How the turret works

- It **always tracks your alliance's goal**, from anywhere on the field, using the odometry position. While the robot turns, it counter-rotates to stay on the goal.
- It has 360° of travel (-180° to +180° from straight ahead). When the goal passes the limit behind the robot, the turret wraps back around the other way.
- **Safety stop:** it stops itself and shows a warning on the Driver Station if:
  - it pushes without moving, because the encoder is unplugged or the turret is jammed. Press **Y** to retry.
  - it ends up far past its limits, which usually means `ENCODER_SIGN` or `SERVO_DIRECTION` is wrong. Fix that, point the turret forward and hold the right stick button for 1 s.

### How shots are worked out

Shots come from a **physics model of the shooter**, so there's no distance table to tune by hand.

- **On the robot** there is no physics. It reads two generated tables and interpolates between rows each loop (`shooting/ShotCalculator.java`):
  - `shooting/ShotTable.java`: flywheel RPM, the **scoring band** (slowest and fastest RPM that still go in) and time of flight for each distance.
  - `shooting/MovingShotTable.java`: the shoot-on-the-move changes (see below).
- **The table is made by the shot calculator web app**, [`tools/shot-calculator/index.html`](tools/shot-calculator/index.html). Open it in any browser. It models the ball's flight at the shooter's fixed launch angle, and turns exit speed into RPM from the roller sizes:
  - 72 mm flywheel and three 16 mm counter rollers, belted 50T to 35T.
  - ball speed = efficiency × (flywheel surface speed + roller surface speed) / 2.
  - Forces in flight: gravity, air drag, and **spin lift** (see [What the physics includes](#what-the-physics-includes)).
- **Target: the raised HIVE cell.** Its shape comes from the official BIOBUZZ field CAD:
  - the pivot is 1.117 m up and the beam tilts 30°;
  - the raised cell's mouth faces the robot, tilted up 30°, from about 53 to 66 in high.

  The table distance is measured flat on the floor, from the turret to the middle of that mouth. For each distance the app finds the **window**: every RPM that lands the ball between the lips, with room for the ball's size, at no more than 60° off the cell's axis. The HIVE drawing and the mouth-crossing test follow the community [Deflector Sim](https://40-60magnesiumtoalluminiumratio.github.io/pollen-shooter-sim/). That sim models a deflector shooter, so only the HIVE part is used here.
- **Steady RPM:** the robot doesn't aim at the middle of every window. The app draws the flattest RPM line that stays inside the middle part of each window (*Share of each window used*, 50% by default), so the flywheel barely has to speed up or slow down as you drive around. At a 66° launch angle each window is only about 150–290 rpm wide, so the RPM still has to climb with distance: from about 2580 at 31 in to 3470 at 110 in. *Compare launch angles* shows how much other angles would swing.
- **Field distances only:** the field is 144 in square with the HIVE in the middle, so the turret can't get much more than about 90 in from the cell. The table stops at 110 in, which leaves some margin.
- **Shoot on the move, solved exactly:** the ball leaves with its launch velocity **plus** the robot's velocity, and drag acts on that real speed. The web app flies that full 3D shot for every distance, every speed toward or away from the cell and every sideways speed, every 15 in/s up to the robot's top speed (73 in/s, so the table goes to ±75 in/s). For each one it finds the turret lead and RPM that drop the ball in the same spot of the mouth as a standing shot, and the band that still scores.
  - The robot splits its turret's velocity into "toward the cell" and "sideways" and looks up the change.
  - The ball keeps the speed the robot has **when it leaves**, about 0.1 s after "fire" (`LATENCY_SEC`). The robot measures its acceleration and predicts that speed and position. Accelerating at 80 in/s², that is 8 in/s more than its speed now. When braking, the prediction stops at zero: it never thinks the robot will back up. Small accelerations (under 20 in/s², `ACCEL_DEADBAND_IN_PER_SEC2`) count as zero so position noise at a standstill is ignored, and the predicted speed never goes above the top speed (`TOP_SPEED_IN_PER_SEC`). The robot counts as moving as soon as its speed now or its predicted speed at release is over 2 in/s. Braking and turning are worked out along the direction of travel. After the first loop, a loop stall over 0.5 s, or a pose jump faster than twice the top speed (a relocalization), the speed estimate starts over and the robot waits 5 loops (`SETTLE_LOOPS`) before it shoots. The telemetry then says "measuring robot speed".
  - *Moving shots at this distance* in the web app lists the RPM and turret lead for each speed, toward, away and sideways.
  - This replaces the usual *virtual goal* shortcut (aim at the goal shifted by velocity × standing flight time). The shortcut gets the lead 2–3° wrong sideways, and backing away it runs off the end of the table.
  - Faster than 75 in/s either way, or any motion the ball can't score from (like driving at the HIVE from close in), and it won't shoot.
  - **Robot weight (25 lb)** doesn't change where the ball goes: the ball keeps the robot's velocity whatever the robot weighs. It only sets the recoil (about 0.2 to 0.26 in/s per shot, too small to matter) and how fast the robot can change speed (`MAX_ACCEL_IN_PER_SEC2`, 100 in/s²).
- **Only shoots when it can score:** it won't feed outside the table's distances (closer than 31 in is too close to the HIVE: the ball can't get into the mouth), or while the flywheel's actual speed is outside the scoring band. Feeding starts once the speed is 20 rpm inside the band (`WINDOW_MARGIN_RPM`) and stops as soon as it leaves it. The driver's D-pad adjustment moves the band along with the target. Telemetry shows why it isn't shooting.

To change the shooter or recalibrate:
1. Open the web app. It opens on **test settings** (an undershooter, where the ball goes under the flywheel and leaves with topspin, at 70°, which is 20° from vertical). Those are for trying ideas only: press *Use the robot's table settings* before making tables for the robot. Then enter the real geometry: launch angle, flywheel centre height (floor to the middle of the flywheel axle), squeeze, ball. Only the shooter type and the other side are guarded: with anything but the robot's shooter, copied tables start with a line that stops them compiling.
2. Take test shots from a few distances. At each one, find the slowest and fastest RPM that go in, and enter the RPM halfway between them under *Calibrate*. Then press *Use average efficiency*.
3. Press *Copy ShotTable.java* and replace the whole `ShotTable.java` with it. Do the same with *Copy MovingShotTable.java*. Rebuild and deploy.

#### What the physics includes

| Effect | In the model? | Notes |
|---|---|---|
| Gravity and air drag | Yes | Drag coefficient 0.47 (smooth sphere) |
| **Spin and Magnus lift** | Yes | The flywheel surface moves about 3× faster than the counter rollers, so the ball leaves with about 900 rpm of **backspin** (flywheel under the ball). Lift is square to the ball's path and slowly fades (*Spin decay*). On this steep 66° shot it pushes the ball back while it rises, so far shots need about 75 rpm **more**. The web app can also model an undershooter (the ball goes under the flywheel and leaves with **topspin**, so lift pushes it down) and a fixed hood instead of counter rollers (the hood doesn't move, so the ball leaves rolling at half the flywheel's surface speed). The robot's tables use the robot's own shooter |
| Robot velocity (shoot on the move) | Yes | Full 3D flight, with drag on the ball's real speed through the air |
| Robot acceleration during the shooting delay | Yes (robot code) | Speed at release = speed now + acceleration × 0.1 s, stopping at zero when braking |
| **Flywheel speed drop per ball** | Yes (estimate) | Each ball takes its energy out of the spinning parts: about 280–370 rpm with the placeholder inertia. The table shows how long the motor takes to get back into the band (full-power estimate; the hub's speed control is slower). The robot itself waits for the band, so it can't fire early |
| Ball size, ball-to-lip clearance, angle into the cell | Yes | Ball radius kept clear of both lips and the side walls |
| Where the ball leaves the wheel | Height: yes. Front-to-back: no | You enter the flywheel centre height; the app adds the wheel and ball radius (minus half the *Squeeze*) at right angles to the launch direction: above the axle on the robot's shooter, below it on an undershooter. The front-to-back part of that offset (about 2.5 in) and the distance from the axle to the turret pivot are not modelled |
| Wheel growth at speed | No | Covered by calibrating efficiency |
| Bounces off the lips or back wall | No | A ball that would hit a lip counts as a miss |
| Air density, ball wear, battery sag during a burst | No | Recalibrate efficiency if shots drift |

Spin, drop and robot inputs are in the web app (*Ball*, *Flywheel* and *Robot*). The spinning inertia (650 g·cm²) and the motor torque are **placeholders**: weigh the flywheel parts to improve them.

This follows FRC 4414 HighTide's approach: physics worked out offline, one speed ratio calibrated from real shots, and the launch angle measured from slow-motion video. They have an adjustable hood and fit polynomials. This shooter has a fixed angle, so it uses lookup tables, and solves moving shots as full 3D flights instead.

---

## Hardware

| Part | Hardware |
| --- | --- |
| Drivetrain | Swyft Drive V2 mecanum modules (110 mm wheels) |
| Odometry | Swyft odometry pods on a goBILDA Pinpoint |
| Intake / transfer | 2 × Swyft 5.18:1 motors, spinning opposite ways |
| Turret | 4 × Swyft continuous-rotation servos (28T) driving a 56T turret gear |
| Turret encoder | REV Through Bore Encoder V2 on a 26T gear, read in quadrature on a motor encoder port |
| Flywheel | Swyft 1:1 motor |
| Shooter blocker | Swyft servo |
| Flower mech | Swyft servo (two positions) |

### Driver Station configuration names

The robot configuration on the Driver Station must use these exact names:

| Name | Type | Notes |
| --- | --- | --- |
| `frontLeft`, `backLeft`, `frontRight`, `backRight` | Motor | Drive. Right side is reversed in code |
| `pinpoint` | goBILDA Pinpoint (I2C) | Odometry |
| `intakeLeft`, `intakeRight` | Motor | Intake / transfer |
| `flywheel` | Motor | Flywheel, its encoder cable must be plugged in |
| `turret1`, `turret2`, `turret3`, `turret4` | Continuous Rotation Servo | Turret |
| `turretEncoder` | Motor | Only the **encoder** cable goes here (the through bore encoder). Use encoder port 0 or 3 |
| `blocker` | Servo | Shooter blocker |
| `flower` | Servo | Flower mech |

---

## Getting started

1. Install [Android Studio](https://developer.android.com/studio) (Narwhal 3 Feature Drop or newer).
2. Clone the repo:
   ```
   git clone https://github.com/FTC-28921-ITKAN-Innovators/innovators2026.git
   ```
3. In Android Studio choose **File → Open**, pick the `innovators2026` folder, and wait for the Gradle sync to finish.
4. Connect to the Control Hub (USB or Wi-Fi) and press **Run** to install the app.

To check that it compiles without a robot, run this from the project folder:

```
./gradlew :TeamCode:compileDebugJavaWithJavac
```

---

## Tuning checklist

Every value below is a placeholder until it's checked on the robot. Go roughly in this order.

**1. Wiring and directions**
- [ ] Driver Station config names match the table above.
- [ ] Drive motors: each wheel spins forward when the robot drives forward (`pedro/Constants.java`).
- [ ] Intake motors pull balls in on the left trigger (`subsystems/Intake.java`).
- [ ] Turret `SERVO_DIRECTION`: positive power turns the turret **left** (counterclockwise from above).
- [ ] Turret `ENCODER_SIGN`: the telemetry angle goes **up** when the turret turns left.
- [ ] Flywheel `DIRECTION` shoots the right way.

**2. Pedro Pathing (AutoTune)**
- Connect to the robot's Wi-Fi, open `http://192.168.43.1:10158`, and run the tuners. See the [Pedro docs](https://pedropathing.com/docs/pathing/installation).
- [ ] Mecanum tuner.
- [ ] Pinpoint pods are set from robot v9-solar in `pedro/Constants.java`: forward pod offset (X) 142.25 mm, strafe pod offset (Y) 0 mm, 34.311 ticks per mm, both pods FORWARD. The X offset is how far the forward pod sits to the **side** of the centre (left = +), not forward. **Check them on the robot:** push it forward 48 in and X should read about +48 with Y about 0; push it left and Y should go up; spin it 360° on the spot and X and Y should stay within about 0.5 in. A wrong sign shows up as the position drifting about 16 in every quarter turn. If it fails, run the Pinpoint tuner (pod type **Custom**) and paste its whole block, unit lines included.
- [ ] Foresight tuner (path following, used by auto-hold).

**3. Turret** (`subsystems/Turret.java`)
- [ ] Turn it by hand to check the wiring has slack for a full ±180°.
- [ ] `STALL_DEADBAND`: the smallest power that just starts the turret moving.
- [ ] `KP`, `KD`, `KS`: aims quickly without overshooting.
- [ ] `ROBOT_TURN_FF`: stays on the goal while the robot spins. Lower it if it overshoots.
- [x] `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN`: where the turret center is relative to the robot center. Set from robot v9-solar: 47.9 mm (1.89 in) forward, 0 left.

**4. Shooter**
- [ ] **Shot table** (see [How shots are worked out](#how-shots-are-worked-out)):
  - Launch angle is set to **66.0°**, which is **assumed**. CAD shows a line at 24.01° from horizontal, and the ball leaves at right angles to the line through the flywheel and counter roller axles. Check that the 24° line is that one, and check the angle against slow-motion video of a real shot. A real 24° launch could not reach the raised cell from anywhere on the field.
  - In the web app, set the real flywheel centre height (floor to the middle of the flywheel axle) and squeeze, and weigh a ball.
  - Calibrate the efficiency from test shots, then paste the new `ShotTable.java`. The table in the repo now uses **placeholder geometry**.
- [ ] `ShotCalculator.java`: `LATENCY_SEC`, `MAX_ACCEL_IN_PER_SEC2` and `TOP_SPEED_IN_PER_SEC` (shoot on the move; keep the top speed the same as the web app's). `Flywheel.java`: `WINDOW_MARGIN_RPM`.
- [ ] In the web app: the flywheel's spinning inertia (wheels, hub and anything else on that shaft) and the robot's real top speed after the Pedro tune.
- [ ] `Flywheel.java`: `RPM_STEP` (how much each D-pad press changes the speed), and PIDF if the speed doesn't hold.
- [ ] `Blocker.java`: `CLOSED_POS` and `OPEN_POS`.
- [ ] `Flower.java`: `POSITION_A` and `POSITION_B`.

**5. Field** (`FieldConstants.java`)
- [ ] `BLUE_GOAL` and `RED_GOAL`. **They're still last season's corner positions.** They should be the middle of the raised cell's mouth, seen from above: about 15.7 in from the HIVE pivot toward the robot, along the beam. The raised cell switches ends each time a HIVE tips. Take the positions from the official field CAD, or drive the turret up to each cell and copy the X/Y from telemetry.
- [ ] `BLUE_START` and `RED_START`, with the heading pointing away from that alliance's drivers.

---

## Project layout

All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`:

```
teamcode/
├── teleop/
│   ├── BaseTeleOp.java           shared TeleOp: controls, shooting logic, telemetry
│   ├── BlueFieldCentricTeleOp.java
│   ├── BlueRobotCentricTeleOp.java
│   ├── RedFieldCentricTeleOp.java
│   └── RedRobotCentricTeleOp.java
├── subsystems/
│   ├── Turret.java               auto-aim, wrap-around, fault protection
│   ├── Flywheel.java             velocity control, D-pad speed adjust
│   ├── Intake.java
│   ├── Blocker.java
│   └── Flower.java
├── shooting/
│   ├── ShotCalculator.java       table lookups, shoot on the move
│   ├── ShotTable.java            GENERATED by tools/shot-calculator: standing shots
│   └── MovingShotTable.java      GENERATED by tools/shot-calculator: moving shots
├── pedro/
│   ├── Constants.java            drivetrain, Pinpoint and Foresight config
│   └── Tuning.java               AutoTune entries
├── FieldConstants.java           goal and start positions
└── OpModeStorage.java            values handed from auto to TeleOp
```

### Handing the position from auto to TeleOp

At the end of an autonomous, save where the robot is:

```java
@Override
public void stop() {
    OpModeStorage.lastPose = follower.pose();
}
```

TeleOp then starts from that pose instead of the alliance start spot. The turret zero also carries over, so don't move the turret by hand between auto and TeleOp.

---

## Credits and license

- [FTC SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) by *FIRST*, under the license in [`LICENSE`](LICENSE). See the [FTC documentation](https://ftc-docs.firstinspires.org/) for SDK help.
- [Pedro Pathing](https://pedropathing.com/) and its [Quickstart](https://github.com/Pedro-Pathing/Quickstart).
