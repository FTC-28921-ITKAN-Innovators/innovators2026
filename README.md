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
| **Right trigger** (hold) | **Shoot**: spins up the flywheel, then opens the blocker and feeds once the flywheel is at speed **and** the turret is on the goal. If the flywheel drops more than 150 RPM below its target, feeding stops and the blocker closes until it's back up to speed |
| A | Flywheel on/off |
| D-pad up / down | Flywheel speed +100 / -100 RPM (added to the speed it picks from the distance to the goal) |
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
- [ ] Pinpoint tuner: pod type **Custom** (Swyft pods), pod offsets, pod directions.
- [ ] Foresight tuner (path following, used by auto-hold).

**3. Turret** (`subsystems/Turret.java`)
- [ ] Turn it by hand to check the wiring has slack for a full ±180°.
- [ ] `STALL_DEADBAND`: the smallest power that just starts the turret moving.
- [ ] `KP`, `KD`, `KS`: aims quickly without overshooting.
- [ ] `ROBOT_TURN_FF`: stays on the goal while the robot spins. Lower it if it overshoots.
- [ ] `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN`: where the turret center is relative to the robot center.

**4. Shooter**
- [ ] `Flywheel.java`: `DISTANCE_TO_RPM` table (test-shoot from a few distances), `RPM_STEP` (how much each D-pad press changes the speed), and PIDF if the speed doesn't hold.
- [ ] `Blocker.java`: `CLOSED_POS` and `OPEN_POS`.
- [ ] `Flower.java`: `POSITION_A` and `POSITION_B`.

**5. Field** (`FieldConstants.java`)
- [ ] `BLUE_GOAL` and `RED_GOAL`. Easiest way: drive the turret right up to each goal and copy the X/Y from telemetry.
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
│   ├── Flywheel.java             velocity control, distance table, D-pad speed adjust
│   ├── Intake.java
│   ├── Blocker.java
│   └── Flower.java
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
