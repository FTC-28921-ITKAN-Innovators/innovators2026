# innovators2026

Robot code for **FTC Team 28921, ITKAN Innovators**, for the 2026-2027 season.

The code is built on the [FTC SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) and the [Pedro Pathing 3 Quickstart](https://github.com/Pedro-Pathing/Quickstart). It has the TeleOps and two kinds of autonomous: LM2 (Blue LM2, Red LM2) and 2 Tip (Blue 2 Tip, Red 2 Tip), each also in a no-turret version.

> **Status:** compiles, but **not tested on the robot yet**. Many values are placeholders: work through the [tuning checklist](#tuning-checklist) before driving.
>
> **The turret positions are not tuned yet.** The blocker (closed 0.750, open 0.500) and flower (up 0, down 0.5) are set. See step 8 below.

## What still needs to be done

In order. Each step links to the details.

1. **Check directions and wiring** before anything moves on its own: drive motors, intake, turret servo direction and encoder sign, flywheel spin direction. See [Wiring and directions](#tuning-checklist).
2. **Check the odometry pods** (push the robot 48 in, spin it 360°), then run the Pedro tuners. The turret's aim and shoot on the move both depend on the robot knowing where it is.
3. **Check the field positions** in `FieldConstants.java` on the real field: the HIVE centres and which end of each HIVE starts raised. See [the field section of the checklist](#tuning-checklist).
4. **Tune the turret:** run the [Turret Auto Tuner](#turret-auto-tuner) (about 10 minutes). It saves its numbers on the Control Hub, so there is nothing to copy. See [How the turret works](#how-the-turret-works).
5. **Tune the flywheel speed control and decide on idling.** Run the [Flywheel Idle Test](#flywheel-idle-test) twice (full battery, then a used one). With 4 steel flywheels, a spin-up from a stop takes about 1.3 s, so idling or coasting between volleys probably matters. The TeleOps don't idle yet: once the test says what to do, that has to be added to `BaseTeleOp.java`.
6. **Confirm the shooter geometry and calibrate the shot table.** Measure the flywheel centre height and weigh a ball. Then do the web app's two calibrations: the launch angle from slow-motion video (66° is assumed), then one parked shot to set the wheel rpm per m/s of ball speed. Paste the new tables. See [How shots are worked out](#how-shots-are-worked-out).
7. **Tune shoot on the move:** `LATENCY_SEC`, the robot's real top speed and acceleration (`ShotCalculator.java` and the web app).
8. **Tune the mechanism positions. The turret is not tuned yet; the blocker and flower are set.**
   - **Turret:** check that straight (its zero, out the robot's right side, `Turret.STRAIGHT_DEG` = −90°) really is straight, and that the travel limits (`MIN_ANGLE` −226°, `MAX_ANGLE` +170°: set with the Turret Limits program, then made 10° shorter on each side; the stops the Auto Tuner found are 277° clockwise and 195° counterclockwise) match how far the turret can turn before the wiring pulls. During INIT the servos are off, so turn the turret by hand and read *Turret encoder* on the Driver Station (TeleOp or auto): the raw count, counts from zero, and the angle from straight.
   - **Blocker** (`CLOSED_POS`, `OPEN_POS`) and **flower** (`POSITION_A`, `POSITION_B`): find them with the [servo tuners](#flower-and-blocker-servo-tuners). Both are set: blocker closed 0.750, open 0.500 (set by the team); flower up 0, down 0.5.
9. **Test the autonomous** (Blue LM2, Red LM2) once the Pedro tuners have run, and set the shooting times. See [Autonomous](#autonomous).

Everything in this code that comes from a simulation, not the robot: the flywheel controller gains, the turret gains and feedforwards, the shot tables. Treat them as starting points.

---

## TeleOps

Pick the one for your alliance. On the Driver Station they're grouped under **Blue** and **Red**:

| OpMode | Alliance | Driving style |
| --- | --- | --- |
| **Blue Field Centric** | Blue | Field-centric |
| **Blue Robot Centric** | Blue | Robot-centric |
| **Red Field Centric** | Red | Field-centric |
| **Red Robot Centric** | Red | Robot-centric |

- **Field-centric:** pushing the stick forward always drives the same way down the field, whichever way the robot faces. That way is set by the auto start spot: put the robot where auto starts (sideways along the wall, turret straight toward the HIVE), stand behind it, and stick up drives out its shooter side, away from you. Blue: toward the audience. Red: toward the rear wall.
- **Robot-centric:** pushing the stick forward drives the way the robot faces.

The alliance sets which HIVE the turret aims at and where the robot starts. Apart from alliance and driving style, all four are the same. The **driver** (gamepad 1) runs everything, and the **operator** (gamepad 2) can also adjust the turret aim.

### Before pressing start (INIT)

1. **Pick the right alliance's TeleOp.** The turret aims at that alliance's HIVE: the CELL on the robot's half of the field.
2. **Turret:** the first INIT after the robot powers on zeroes the turret. It must be **straight** at that moment. Straight points out the robot's **right side** (`Turret.STRAIGHT_DEG` = −90°): that's how both autos start, robot sideways along the wall, turret facing the HIVE.
3. **Robot position:**
   - If an autonomous ran just before, TeleOp starts from where the auto ended.
   - Otherwise it assumes the robot is on the alliance start spot, the same spot the autos start from: **blue** x 80, y 132.5: against the rear wall (the wall facing the audience), its front pointing toward the blue drivers' wall (0°); **red** x 61.5, y 9: against the audience wall, its front pointing toward the red drivers' wall (180°). Either way the right side (the shooter, turret straight) faces into the field, toward the HIVE. Put it there.

### Driver controls (gamepad 1)

The main buttons (intake, shoot, ramp up, flower, A, D-pad up / down) are the **same as Simple TeleOp's**, in every TeleOp.

| Input | Action |
| --- | --- |
| Left stick | Drive and strafe |
| Right stick X | Turn |
| **Right trigger** (hold) | Intake |
| Left trigger (hold) | Outtake (spit balls out) |
| **Right bumper** (hold) | **Shoot**: spins the flywheel up to the shot's speed, then opens the blocker and feeds only when the shot can go in: the flywheel's **actual** speed is inside the band that scores from here, **and** the turret is on target. If the speed leaves that band (too slow after a shot, or too fast), or there's no possible shot (too close to the HIVE, too far, or moving in a way that can't score), feeding stops and the blocker closes |
| Left bumper / L1 (hold) | **Ramp up:** the flywheel spins to the shoot speed with the blocker shut and no feeding, so the shot is ready when you press the right bumper. The intake triggers still work |
| Y | Flower mech up / down |
| A | **Restart the flywheel** if it shut itself off (telemetry shows "FLYWHEEL OFF"). No robot restart needed. The flywheel only spins while you hold shoot or ramp up: **no idle** (the team asked, to save battery). When you let go it coasts to a stop, so each volley spins up from slow again (about 1.3 s from a stop) |
| D-pad up / down | Flywheel speed +50 / -50 ticks per second on top of the fixed 1000 (or the [distance table](#the-distance-table) when it's on). B resets it |
| B | Reset the flywheel speed adjustment to 0 |
| D-pad left / right | Nothing in match TeleOps (turret trim is off, `BaseTeleOp.TURRET_TRIM_BUTTONS`; the Distance Table Tuner still uses it, 5° a press) |
| Back (Share on a PS pad) | Clear a turret fault |
| Right stick button (hold) | Re-zero the turret: while you hold it the turret goes limp. Push it straight out the right side by hand, then let go (after at least 1 s; it rumbles at 1 s). Let go sooner = nothing changes |
| Left stick button (hold) | Precision driving (slow) |
| X | Auto-hold on/off (holds the robot's position when the sticks are released) |
| **Options** (Start on an Xbox-style pad) | **Reset the heading.** Point the robot's **front** straight down the field (away from your drivers), then press. See below |

The driver's controller **rumbles** when the flywheel reaches the shot's speed while you hold shoot or ramp up.

**Screen:** the bottom of the Driver Station shows the same info as Simple TeleOp: battery (and its lowest this run), how many times the flywheel stopped itself and why, flywheel power and current, blocker and flower positions, Y presses, and [where the power goes](#simple-teleop-drive-intake-shooter-flower).

**If the flywheel won't spin (or spins for 2 seconds, then stops):** it shut itself off for safety. Its encoder read about 0 RPM, or read backwards, so the speed control would have pushed full power forever. The controller gives 3 short buzzes and telemetry shows `!! FLYWHEEL OFF`. Check that the flywheel's **encoder cable** is plugged into **Expansion Hub encoder port 2** (the small 4-pin socket next to motor port 2), then press shoot again (or A) to retry.

**Resetting the heading (Options button).** The robot works out which way it faces from the odometry. If that drifts, or the robot got bumped hard, the turret (or, in the no-turret TeleOps, the robot itself) aims a little off the goal. To fix it:

1. Turn the robot so its **front** points straight down the field, the way field-centric "forward" goes (blue: toward the audience; red: toward the rear wall).
2. Press **Options**. The controller rumbles.

The robot now takes that direction as its heading. Goal tracking uses it straight away, and so does field-centric "forward". Only the heading changes: the robot's x / y spot on the field stays the same. For about 5 loops (a tenth of a second) it won't feed while it relearns its speed. Line the robot up carefully: if it is 5° off when you press, every shot aims about 5° off.

### Which CELL TeleOp aims at

The turret (or, in the no-turret TeleOps, the robot) aims at the CELL at the end of our HIVE in the half of the field the robot is in:
- robot in the **audience half**: the audience-side CELL;
- robot in the **scoring table half**: the scoring-table-side CELL.

Nobody has to press anything when the HIVE tips. The halves split at the middle of our HIVE (y = 72 in). The aim only switches once the robot is 3 in past the middle (`SIDE_SWITCH_IN` in `teleop/BaseTeleOp.java`), so the turret doesn't flick back and forth while you drive along it. Telemetry (`Aiming at`) shows which CELL it aims at.

The shot table is worked out for a raised CELL's mouth. If the CELL in your half is the lowered one, the flywheel speed will probably be wrong, so drive to the raised CELL's half to shoot.

### Operator controls (gamepad 2)

| Input | Action |
| --- | --- |
| Left / right bumper | Nothing in match TeleOps (turret trim is off; the Distance Table Tuner still uses it, 1° a press) |

The driver and the operator both change the same aim adjustment, which shows on telemetry as `trim`. The turret keeps tracking the goal with that adjustment applied.

### Simple TeleOp (drive, intake, shooter, flower)

**Simple TeleOp (robot centric)**, in the *Simple* group, is the most basic one: no turret, no aiming, either alliance. It drives, intakes, shoots at a speed you set, and moves the flower mech.

| Button (gamepad 1) | What it does |
| --- | --- |
| Left stick | Drive, robot-centric (up = the robot's front) |
| Right stick left / right | Turn |
| Right trigger (hold) | Intake on |
| Left trigger (hold) | Outtake (intake backwards) |
| Right bumper (hold) | **Shoot:** the flywheel spins up to the shoot speed, then the blocker opens and the intake feeds. Let go and the blocker closes |
| Left bumper / L1 (hold) | **Ramp up:** the flywheel spins to the shoot speed with the gate shut and no feeding, so the shot is ready when you press the right bumper |
| D-pad up / down | Shoot speed +50 / -50 ticks per second (shown on the Driver Station) |
| Y | Flower mech up / down |
| A | **Restart the flywheel** if it shut itself off. It does that when its encoder reads about 0 while it is being driven; the Driver Station then shows "FLYWHEEL OFF". No robot restart needed |

**The flywheel has its own speeds here** (temporary, set at the top of `SimpleTeleOp.java`; every other TeleOp and auto uses `Flywheel.FIXED_TICKS_PER_SEC`): it has **no idle** (the flywheel is off until you hold shoot), and **shoots at 1000 ticks/s** (the D-pad changes it while you drive; it starts at 1000 again next run). It is bang-bang: full power under the speed, off above it.

It uses the same positions as every other TeleOp and auto, from `Flower.java` (up **0**, where it starts, and down **0.5**) and `Blocker.java` (closed **0.750**, where it starts, and open **0.500**). The turret servos get no power here, so the turret is free to turn.

**Where the power goes** (bottom of the Driver Station, also in *Simple TeleOp (field centric)*, `subsystems/PowerMonitor.java`): the battery current of every motor in the configuration (its measured current times its power, because at part power a motor takes less from the battery than flows in its windings) and of each hub, and the mAh each has used since Start, biggest first. "Servos, sensors, hubs" is what the hubs take minus the motors. "At this rate" says how many mAh one 2:30 match would use; a full battery holds about 3000 mAh. Only one motor or hub is read per loop (each read takes about 2 to 3 ms), so the numbers update every few loops.

### Simple shoot TeleOps (no aiming, fixed speed)

The easiest way to shoot while the shooting isn't tuned yet. There are four: **Blue Field Centric (simple shoot)**, **Blue Robot Centric (simple shoot)**, **Red Field Centric (simple shoot)** and **Red Robot Centric (simple shoot)**. All the other TeleOps are unchanged.

- **Hold the right bumper:** the flywheel spins to a fixed **3000 RPM** (`SIMPLE_SHOOT_RPM` in `subsystems/Flywheel.java`). It starts feeding once the wheel is within 100 RPM of that, and pauses if a ball knocks it more than 200 RPM off. Distance doesn't matter: there's no shot table.
- **You aim by driving.** The robot never turns itself, and the turret servos just hold the turret still (like the no-turret TeleOps), so no turret encoder is needed. Point the turret straight (out the right side) before INIT.
- **D-pad up / down** changes the speed by 50 ticks/s per press (on top of the fixed 1000, `Flywheel.FIXED_TICKS_PER_SEC`, which bang-bang uses instead of the 3000 RPM), and **B** resets it. Everything else (drive, intake, flower, Options heading reset) works like the other TeleOps.
- Telemetry shows `SIMPLE SHOOT` and `AT SPEED` when the wheel is at the fixed speed.

### No-turret TeleOps (turret encoder not fitted)

For driving and shooting before the turret encoder is on the robot. There are four of them, next to the turret ones: **Blue Field Centric (no turret)**, **Blue Robot Centric (no turret)**, **Red Field Centric (no turret)** and **Red Robot Centric (no turret)**. The four turret TeleOps above are unchanged.

- **The turret stays still.** Its 4 servos get the "stop" signal from INIT on, so they resist turning instead of spinning freely (with no signal they'd turn freely). How firmly depends on the servos, so check by hand. The turret encoder isn't used at all, so it can stay unplugged. Point the turret **straight** (out the right side, the way the autos start) before INIT.
- **The code can't push the turret back if it gets knocked.** Without the encoder it can't see where the turret is. For matches, also lock it with a pin or a zip tie.
- **The robot turns to aim.** While you hold the **right bumper** (shoot), the robot turns so its right side (the shooter, with the turret held straight) faces the goal, leading it when you drive. You keep driving with the left stick; the right stick's turning is ignored until you let go. It feeds only when the robot is within 2° of the aim, the flywheel is in the scoring band and the shot is possible: the same checks as with the turret.
- **Buttons that change:** D-pad left / right moves the aim 2° per press, the operator's bumpers 0.5°. **Back** (Share) switches auto-aim off and on: with it off you turn the robot yourself, and it still only feeds once the robot is lined up. The right stick button does nothing.
- **Telemetry** shows `Aim` (how far off the robot is, `ON TARGET`, auto-aim on or off) and `Turn rate`.
- **Tuning** (`subsystems/HeadingAim.java`):
  - First measure `MAX_TURN_DEG_PER_SEC`: spin in place with the right stick fully over and read `Turn rate`. The code guesses 300°/s.
  - Then `KP` and `KD`: aim from standing still, raise `KP` if the turn is slow, raise `KD` if it swings past.
  - `SHOOTER_FACING_DEG` is −90 (out the right side), the same as the turret's straight position (`Turret.STRAIGHT_DEG`). Change both if the turret's straight position points another way.
- **What a laptop simulation showed** (starting gains, drive turn rate 220–400°/s with 0.12–0.2 s of lag): a 180° turn settles in about 1 s with under 4° of overshoot. Driving past the HIVE 50 in away at 40 in/s, it stays aimed 86–97% of the time. At 60 in/s that close it is only 72%: a whole robot turns slower than a turret, so slow down to shoot on the move.

### How the turret works

**Aim time on the screen.** TeleOp shows "Turret aim time": how long the last aim took (from more than 5° off to on target), how far off it started, and how many nudges and stall rests there have been. "Turret settings" shows whether the turret runs the numbers in `Turret.java` or a saved Auto Tuner file, with its gain and top speed. The laptop model takes about 0.3 to 0.8 s.

**Settled.** Once the turret is on target and the robot and the aim are still, it doesn't move again until it's more than 2° off (`SETTLED_DEG` in `subsystems/Turret.java`; before, any 1° made it re-aim). The team saw it re-aim by itself while sitting and shooting: a ball's kick or the flywheel shaking moves it about a degree. It still counts as on target (feeding allows 2°), and any robot movement makes it aim again right away. Laptop model with ball kicks and shaking: 49 → 20 re-aims in 10 s. Not tested on the robot yet.

**Quiet servos.** The team heard the turret servos whine. Powers too small to move the turret (under 0.03, `QUIET_BELOW_POWER`) are now sent as 0, and after 0.3 s sitting still the servo signal is switched off so they go silent (`QUIET_PWM_OFF`); TeleOp shows "(quiet)". The first push turns it back on. If the turret gets knocked off target while quiet, set `QUIET_PWM_OFF = false` in `subsystems/Turret.java`. Not tested on the robot yet.

- It **always tracks your alliance's HIVE** from anywhere on the field, using the odometry position. It aims at the mouth of the CELL on the robot's half of the field (see [Which CELL TeleOp aims at](#which-cell-teleop-aims-at)).
- **How it aims** (`subsystems/Turret.java`): the turret reads its encoder every loop (about 49 ticks per turret degree). The servos are far from even: the turret only starts moving at about 0.06 power and already turns about 250°/s at 0.15. So the turret does not ask for a power, it asks for a **speed**:
  - **Slide** (`STOP_LAG_SEC`, `STOP_DECEL`): how far it would still slide if it stopped pushing now. The faster it turns, the further.
  - **Catch-up speed** (`AIM_GAIN`, up to `AIM_MAX_SPEED`): a speed that brings the spot where it would stop onto the target. `AIM_GAIN` 9 means: 10° off asks for 90°/s.
  - **Keep-up speed:** when the robot spins, the turret counter-spins at the same rate (`ROBOT_TURN_FF`). When the robot drives past the HIVE, the direction to the goal swings (about 86°/s at 60 in/s sideways, 40 in away) and the turret turns with it (`DRIVE_FF`). `ShotCalculator` works out that swing from the measured robot speed, shoot-on-the-move lead included. Both are 1.0 when the turret keeps up exactly.
  - **Speed table** (`SPEED_POWERS`, `SPEED_LEFT`, `SPEED_RIGHT`): turns the wanted speed into a servo power. The Auto Tuner measures it, each way.
  - **Start** (`START_POWER_LEFT`, `START_POWER_RIGHT`): when the turret is standing still it gets at least the power that just gets it moving, so it never sticks a few degrees short.
  - **Hold** (`HOLD_DEG`): within this of the target, standing still and with the robot not turning, the power is 0, so it doesn't buzz.
  - **Coast in** (`COAST_IN`): when the turret is already moving at the aim fast enough to slide the rest of the way, the servos let go instead of pushing back. Pushing back made it bounce off the far side.
  - **Nudges** (`NUDGE_DEG` 8, `NUDGE_ON_SEC` 0.02, `NUDGE_WAIT_SEC` 0.1): the servos can't turn slowly. Once they break free they jump to over 100°/s, so a steady push in the last few degrees went past the aim, back, and past again (the wobble). Now, closer than 8° and standing still, the turret gets one short push, lets go, waits 0.1 s to stop, and looks again. It learns: a push that moved less than 40% of the way makes the next one 1.5× longer and a little stronger; one that went past makes the next one half as long. In the laptop model (stick-slip servos, loop 12 ms) the time to get on target went from never (it wobbled for 4 s) to about 0.3 to 0.8 s. Not run on the robot yet.
  - **Unstick** (`UNSTICK_AFTER_SEC`, `UNSTICK_RATE`, `UNSTICK_MAX`): if the turret stands still outside the hold zone for 0.1 s, it pushes harder, 0.015 more power every 0.1 s, at most 0.05 more, until it moves. This gets it past a stiff spot or a wire that pulls. On the robot the turret stopped up to 8° short before this was added; a simulated turret with a pulling cable went from 10.5° to 2.1° off.
  - **Rest** (`REST_AFTER_SEC`, `REST_SEC`, `REST_MAX_SEC`): if the servos push but the turret hasn't moved 1° in 0.75 s (on a hard stop, or jammed), the servos turn off for 0.5 s, then try again. Each rest in a row is twice as long, up to 3 s. A rest ends at once if the aim wants to turn the other way. Added because the team's mentor saw the servos stalling. In a laptop model pushing on a hard stop, the servos pushed 96% of the time before and 25% after. The Driver Station shows *Turret stall rests* when it happens.
  - **Aim gain** (`AIM_GAIN`, the turret's "P"): lowered from 8 to 4 for the same reason. `AIM_GAIN_CAP` (4) is the most it can be, even if the Auto Tuner saved a bigger number.
- **Saved numbers:** the Auto Tuner saves all of these in `/sdcard/FIRST/turret_tuning.txt` on the Control Hub. Every OpMode loads that file when it starts, so it overrides the numbers in `Turret.java`. Pressing Y in the Auto Tuner's INIT deletes it.
- **Why the drive feedforward matters:** in a desktop simulation (with the older power-based control), driving past the goal at 30–60 in/s, 31–72 in away, the turret trailed by up to 8° without it. It must be within 2° to shoot, so up close it hardly ever shot on the move. With it, the turret stayed within about 1° the whole way. A second simulation used the real `ShotCalculator` with its lead: at 43 in and 60 in/s the turret stayed within 1° (on target 100% of the time), against 4.3° (64%) with the first version of this feedforward, which ignored the lead's change and let D fight it.
- It turns about 470° in all, measured from straight (out the right side, where it starts in auto): the Auto Tuner found the stops **277° clockwise and 195° counterclockwise** (Dec 2026, zeroed out the real right side; an earlier run was zeroed out the left side by mistake). The team set the limits with the [Turret Limits](#turret-limits) program: `MIN_ANGLE` −236 and `MAX_ANGLE` 180 (in the measured scale, 48.17 ticks per degree), then made 10° shorter on each side: **−226 and 170**. From the robot's front that's −316° to +80°: more than a full turn (396°), so every direction can be reached, and for directions about 44° to 80° left of the front it can go either way and picks the nearer one. When the goal leaves that overlap by 10° (`WRAP_HYSTERESIS_DEG`), the turret wraps back around the other way (a full turn takes at least 0.75 s); until then it waits at the limit and doesn't shoot, so it can't swing back and forth when the goal is right behind the robot. With the old 360° range it happened twice in both autos (into the LOADING ZONE, and on the way to park), never while shooting; with 450° there may be fewer wraps. Not run on the robot yet.
- **Safety stop:** it stops itself and shows a warning on the Driver Station if:
  - it pushes without moving, because the encoder is unplugged or the turret is jammed. Press **Back** (Share) to retry.
  - it is more than 20° past a limit and still moving further out while the code pushes it back (`RUNAWAY_SEC`, 0.3 s). That means `ENCODER_SIGN` or `SERVO_DIRECTION` is wrong. Fix that, hold the right stick button, push the turret straight (out the right side) and let go.
  - it reads more than 90° past a limit (`RUNAWAY_FAR_DEG`): further than any real stop, so the zero is badly off. Hold the right stick button, push the turret straight and let go.
- **Just past a limit is not an error.** The real stops are further out than the limits (about 51° past the right one, 25° past the left one). A bump, a hand turn during INIT, or a zero that is a little off can put the turret there. It used to stop with a "past its limit" error as soon as it was 20° past; the team saw that error now and then. Now the Driver Station says *Turret is past a limit: driving back inside*, and it turns back by itself. Laptop-checked (started 20° to 44° past a limit: back inside, no error; encoder backwards: still stops).

### The distance table

**The table is ON** (`BaseTeleOp.USE_DISTANCE_TABLE = true`), measured on the robot on Dec 24 2026: 37 in 969, 47 in 1017, 57 in 1018, 67 in 1049, 81 in 1089, 93 in 1150 ticks/s (past 93 in it uses 1150). The D-pad adds or takes 50 ticks/s on top. Set it to `false` to go back to one fixed speed, 1000 ticks/s (`Flywheel.FIXED_TICKS_PER_SEC`). With it on, the four turret TeleOps pick the flywheel speed from how far the robot is from the CELL, using `shooting/DistanceTable.java`. The Distance Table Tuner always uses the table. The autos use one speed (1000).

**The numbers in it are guesses until you measure them.** Run **Distance Table Tuner (Blue)** or **(Red)** in the *Test* group. It drives and aims like the turret TeleOp.

1. Start the robot on the auto start spot, so it knows where it is.
2. Park. Hold the right bumper and press D-pad up / down until shots go in.
3. Press **X** to save. It replaces any row within 5 in. (B undoes a change you haven't saved.)
4. Repeat every 12 in or so.
5. Copy the two lines on the screen into `DistanceTable.java`. They're lost when the robot is powered off or new code is installed.

The robot only shoots from 33 to 110 in.

### The angle table (aiming from the side)

The robot missed more from the sides than from straight in front of the CELL. `shooting/AngleTable.java` adds extra turret aim for each **shot angle**, in every turret TeleOp and auto.

- **Shot angle:** stand at the robot and look at the CELL. 0° = straight across from it. Positive = the robot is to the right of straight, negative = to the left. Same on both alliances. The TeleOp screen shows it ("shot angle").
- **AIM_DEG:** extra degrees for the turret. Positive = more to the left, negative = more to the right. All 0 until you measure them.

To measure, in the Distance Table Tuner:
1. Park at an angle, for example about 30° to one side.
2. Hold the right bumper. If shots miss to the side, press D-pad left / right (5° a press; the operator's bumpers do 1°) until they go in.
3. Press **X**. It saves the speed row and, if you used D-pad left / right, the angle row (it replaces any row within 7.5°).
4. Do about −60°, −30°, 0°, 30° and 60°.
5. Copy the `ANGLE_DEG` and `AIM_DEG` lines into `AngleTable.java`. Like the distance table, they're lost when the robot is powered off.

### How the flywheel holds its speed

**Same speed for every ball.** The team saw balls go over and under in one burst from one spot. Now a ball only goes when the wheel is within 15 rpm under to 20 rpm over its speed (`FEED_MAX_OVER_RPM` 20, was 200, then 40: the robot showed 2229 vs 2143 rpm in one burst), and bang-bang switches on the quick speed read (`BANG_ON_QUICK`) so it reacts about 6 loops sooner and swings less. It may shoot a bit harder at the same setting: press D-pad down if everything goes long. The screen shows "Ball speeds (rpm)": the wheel speed as each of the last 4 balls left (newest first), and the spread. A spread under about 30 rpm means the wheel is steady and the misses come from the balls or the feed. Not tested on the robot yet.

**One ball at a time.** The team saw the first ball go in and the next three fall short: the balls went in back to back while the wheel was still slow from the ball before. Now, in every TeleOp and auto, the intake stops as soon as the wheel drops `FEED_STOP_DROP_RPM` (50 rpm; was 80, a couple still went short) under its speed, and starts again once it's back within `FEED_START_RPM` (15 rpm; was 40), both in `subsystems/Flywheel.java`. The blocker stays open in between. If balls still fall short, lower `FEED_STOP_DROP_RPM` (try 50). If it waits too long between balls, raise it. Not tested on the robot yet. (The One File TeleOps don't have this.)

**In use now: bang-bang at one fixed speed** (`CONTROL = BANG_BANG` in `subsystems/Flywheel.java`). From Start to the end of the match, in every TeleOp and auto, the wheel holds **1000 ticks per second** (the same as Simple TeleOp; it was 1400; 1025 was tried and the team went back to 1000) (`FIXED_TICKS_PER_SEC`, the units `motor.getVelocity()` uses; with 28 ticks per turn that is about **2140 rpm**). The rule is as simple as it gets:

- slower than 1000 ticks/s: **full power**;
- faster: **motor off**, the wheel coasts.

The shot table's speed, the 2500 rpm idle and the D-pad speed adjustment are all ignored. The robot feeds once the wheel is within 100 rpm (`READY_TOLERANCE_RPM`) of 3000 rpm, and stops feeding if it gets more than 200 rpm away. In a laptop simulation at the earlier 1300 ticks/s (4 steel flywheels) it reaches the speed in about 1.4 s, then stays about 0 to 60 rpm above it with 30 ms loops (up to about 160 rpm above with slow 60 ms loops). The motor sounds like it pulses: that is normal for bang-bang. The Flywheel line on the Driver Station shows the speed in rpm and in ticks/s. A still turns the flywheel off and on.

To go back to the shot table's speeds, set `CONTROL = HUB_PIDF` (the hub's own speed control) or `CONTROL = HYBRID` (below; it made the motor surge on and off on the robot because its numbers aren't tuned yet).

The **hybrid** controller (`CONTROL = HYBRID`) is worked out in the robot code every loop. It takes the good parts of bang-bang and PIDF:

| Wheel speed | Motor power |
| --- | --- |
| More than 150 rpm under the target (`BANG_BELOW_RPM`) | **Full power**, like bang-bang: the fastest way up, from a stop or after a shot |
| Near the target | **Feedforward + PI**: the volts it takes to hold that speed (`KS_VOLTS` + `KV_VOLTS_PER_RPM` × target), plus a correction for the error, divided by the battery voltage |
| More than 100 rpm over the target (`COAST_ABOVE_RPM`) | **Off**: the wheel coasts down |

- **Why not plain bang-bang?** In the simulation the speed swings by about 55 rpm and sits about 25 rpm too fast. The feed band is only about 170–290 rpm wide, and that eats a big part of it.
- **Why not the hub's PIDF?** It doesn't adjust for the battery voltage, so the wheel recovers more slowly as the battery runs down.
- **Why does full power stop 150 rpm short?** The speed reading lags a loop. Stopping much closer overshoots. Stopping much further away lets the I part build up on the slow way in, and that overshoots too: at 400 the wheel went past the top of the band.

The shooter spins **4 SWYFT 72 mm steel flywheels**: about 5200 g·cm² of spinning inertia (1279 each from SWYFT, plus about 80 estimated for the shaft, pulleys and motor; the web app adds the counter rollers from their number and mass). The heavy wheels are slow to spin up but barely slow down when a ball goes through. In a desktop simulation it:
- gets into the band from a stop in about 1.3 s (that long because the wheels are heavy: idling would cut it, see the [Flywheel Idle Test](#flywheel-idle-test));
- holds within about 10 rpm;
- loses only about 40 rpm per ball, so it stays in the band through 3 quick shots;
- does the same on a 12.0 V and a 13.0 V battery.

All the hybrid's numbers are placeholders until tuned on the robot (see the [Tuning checklist](#tuning-checklist)). TeleOp telemetry shows the motor power as a percentage in hybrid mode only.

### How shots are worked out

Shots come from a **physics model of the shooter**, so there's no distance table to tune by hand.

- **On the robot** there is no physics. It reads two generated tables and interpolates between rows each loop (`shooting/ShotCalculator.java`):
  - `shooting/ShotTable.java`: flywheel RPM, the **scoring band** (slowest and fastest RPM that still go in) and time of flight for each distance.
  - `shooting/MovingShotTable.java`: the shoot-on-the-move changes (see below).
- **The table is made by the shot calculator web app**, [`tools/shot-calculator/index.html`](tools/shot-calculator/index.html). Open it in any browser. It models the ball's flight at the shooter's fixed launch angle, and turns exit speed into RPM from the roller sizes:
  - 72 mm flywheel with grip tape, and three goBILDA 16 mm intake roller wheels as counter rollers, belted 50T to 35T. A short 3D printed hood with copper tape guides the ball. Copper tape is slippery, so the model treats it as a guide that adds no speed or spin.
  - Flywheel centre 275 mm (10.83 in) from the ground, measured. The ball leaves at about 12.0 in.
  - Gaps (from CAD): flywheel to counter rollers 70.253 mm, flywheel to hood 71.155 mm. The web app works out the squeeze from them: ball diameter minus the gap, plus any grip tape. The 2.85 in (72.39 mm) ball is squeezed about 2.1 mm by the rollers and 1.2 mm by the hood. Tape on the hood (copper here) makes its gap smaller: enter its thickness.
  - ball speed = efficiency × (flywheel surface speed + roller surface speed) / 2.
  - Forces in flight: gravity, air drag, and **spin lift** (see [What the physics includes](#what-the-physics-includes)).
- **Target: the raised HIVE cell.** Its shape comes from the official BIOBUZZ field CAD:
  - the pivot is 1.117 m up and the beam tilts 30°;
  - the raised cell's mouth faces the robot, tilted up 30°, from about 53 to 66 in high.

  The table distance is measured flat on the floor, from the turret to the middle of that mouth. For each distance the app finds the **window**: every RPM that lands the ball between the lips, with room for the ball's size, at no more than 60° off the cell's axis. The HIVE drawing and the mouth-crossing test follow the community [Deflector Sim](https://40-60magnesiumtoalluminiumratio.github.io/pollen-shooter-sim/). That sim models a deflector shooter, so only the HIVE part is used here.
- **Picking the RPM: the most room for error** (FRC 4414's method). A shot in the middle of the window isn't always the safest, because the launch angle can drift too. So for every RPM in the window the app measures four margins:
  - how far the flywheel speed can drop, and rise, before the ball misses;
  - how far the launch angle can drop, and rise, before the ball misses (it flies every speed again at angles 0.25° apart).

  It divides each margin by how much that thing wobbles (*How much the flywheel speed wobbles*, 60 rpm; *How much the launch angle wobbles*, 1.5°) and picks the RPM whose **weakest** margin is biggest. The table's *Room for error* column shows that weakest margin in wobbles: about 2 at 36–56 in, falling to about 1.3 at 90 in and below 1 past about 105 in. Far away the launch angle is the tight one (about 1.5 to 2° of room each way). At a 66° launch angle each window is only about 150–270 rpm wide, so the RPM climbs with distance: from about 2570 at 33–48 in to 3544 at 110 in (2.85 in ball). *Compare launch angles* shows how much other angles would swing.
  - The other choice, *The steadiest RPM*, draws the flattest RPM line through the middle part of each window (*Steadiest RPM only: share of each window used*), so the flywheel changes speed least as you drive.
- **Field distances only:** the field is 144 in square with the HIVE in the middle, so the turret can't get much more than about 90 in from the cell. The table stops at 110 in, which leaves some margin.
- **Shoot on the move, solved exactly:** the ball leaves with its launch velocity **plus** the robot's velocity, and drag acts on that real speed. The web app flies that full 3D shot for every distance, every speed toward or away from the cell and every sideways speed, every 15 in/s up to the robot's top speed (73 in/s, so the table goes to ±75 in/s). For each one it finds the turret lead and RPM that drop the ball in the same spot of the mouth as a standing shot (kept inside the middle half of the band), and the band that still scores.
  - The robot splits its turret's velocity into "toward the cell" and "sideways" and looks up the change.
  - The ball keeps the speed the robot has **when it leaves**, about 0.1 s after "fire" (`LATENCY_SEC`). The robot measures its acceleration and predicts that speed and position. Accelerating at 80 in/s², that is 8 in/s more than its speed now. When braking, the prediction stops at zero: it never thinks the robot will back up. Small accelerations (under 20 in/s², `ACCEL_DEADBAND_IN_PER_SEC2`) count as zero so position noise at a standstill is ignored, and the predicted speed never goes above the top speed (`TOP_SPEED_IN_PER_SEC`). The robot counts as moving as soon as its speed now or its predicted speed at release is over 2 in/s. Braking and turning are worked out along the direction of travel. After the first loop, a loop stall over 0.5 s, or a pose jump faster than twice the top speed (a relocalization), the speed estimate starts over and the robot waits 5 loops (`SETTLE_LOOPS`) before it shoots. The telemetry then says "measuring robot speed".
  - *Moving shots at this distance* in the web app lists the RPM and turret lead for each speed, toward, away and sideways.
  - This replaces the usual *virtual goal* shortcut (aim at the goal shifted by velocity × standing flight time). The shortcut gets the lead 2–3° wrong sideways, and backing away it runs off the end of the table.
  - Faster than 75 in/s either way, or any motion the ball can't score from (like driving at the HIVE from close in), and it won't shoot.
  - **Short gaps keep the lead:** driving past the HIVE, the shot can be impossible for a moment ("can't score moving like this", or just out of range). The turret then keeps the last good lead for up to 0.5 s (`LEAD_HOLD_SEC`), as long as the robot keeps moving the same way sideways. If it slows down sideways the held lead shrinks to match. It still doesn't feed in the gap, and a gap longer than 0.5 s still drops the lead to 0. Without this, the lead dropped to 0 and the turret swung up to about 40° away and straight back (seen in a simulated pass 31 in from the goal at 60 in/s). With it, the turret stayed within about 1° of the aim whenever there was a shot.
  - **Robot weight (25 lb)** doesn't change where the ball goes: the ball keeps the robot's velocity whatever the robot weighs. It only sets the recoil (about 0.2 to 0.26 in/s per shot, too small to matter) and how fast the robot can change speed (`MAX_ACCEL_IN_PER_SEC2`, 100 in/s²).
- **Only shoots when it can score:** it won't feed outside the table's distances (closer than 33 in is too close to the HIVE: at 32 in the scoring window is too narrow to feed, and closer still the ball comes in too steep to get into the mouth), or while the flywheel's actual speed is outside the scoring band. Feeding starts once the speed is 20 rpm inside the band (`WINDOW_MARGIN_RPM`) and stops as soon as it leaves it. The driver's D-pad adjustment moves the band along with the target. Telemetry shows why it isn't shooting.

To change the shooter or recalibrate:
1. Open the web app. It opens on **the robot's shooter** (flywheel under the ball, counter rollers, 66°). If you change the shooter type to try an idea, the page says *Test settings* and the tables can't be pasted: press *Use the robot's table settings* to go back. Then enter the real geometry: the CAD angle (the line from the flywheel axle to where the ball leaves, measured from vertical; the ball launches at the same number of degrees from horizontal), flywheel centre height (floor to the middle of the flywheel axle), the gaps from the flywheel to the counter rollers and to the hood, grip tape thickness, ball. Only the shooter type and the other side are guarded: with anything but the robot's shooter, copied tables start with a line that stops them compiling.
   - **Undershooter version** (`tools/shot-calculator/undershooter-75.html`): the same app, opened on an undershooter CAD idea for testing only. It has a fixed hood, and the line from the flywheel axle to the hood contact is 75° from vertical, so the ball launches 75° up from horizontal. It keeps its own saved inputs. Its tables start with a line that stops them compiling, because the robot doesn't have this shooter. The flywheel centre is 275 mm from the ground, the same as the robot's shooter, so the ball leaves at about 10.1 in. Grip tape on the flywheel and the hood: the ball rolls along the hood without slipping. Its flywheel-to-hood gap is 69.89 mm (CAD), so the 2.85 in ball is squeezed about 2.5 mm. The 72 mm flywheel and the efficiency are copied from the current robot until that shooter is measured.
2. Do the two calibrations under *Match the model to the real robot* (the way FRC 4414 checks their simulator):
   - **Launch angle:** film a shot from the side in slow motion (a phone at 240 fps, level with the shooter and square to the shot). Measure the angle the ball travels at in the first few frames, up from horizontal, and type that number into *CAD angle* (it is the same number: a ball leaving 66° from horizontal means a CAD line 66° from vertical).
   - **Wheel rpm per m/s of ball speed**, the one number tuned by hand: park the robot at a measured distance, and nudge the RPM until the ball lands in the middle of the mouth (halfway between the slowest and fastest RPM that go in). Enter that shot and press *Use the average*. One shot is enough; a few from different distances average out the noise.
   - Then check: shots from other distances, and while driving, should go in too. If they do, the model matches the robot.
3. Press *Copy ShotTable.java* and replace the whole `ShotTable.java` with it. Do the same with *Copy MovingShotTable.java*. Rebuild and deploy.
   - Or, with Node installed, run `node tools/shot-calculator/regen.js` from the repo folder. It makes both tables with the robot's settings and writes them for you. `node tools/shot-calculator/regen.js --check` only checks that the tables in the repo match the web app. If you changed the efficiency, use the web app instead: the script uses the default.

#### What the physics includes

| Effect | In the model? | Notes |
|---|---|---|
| Gravity and air drag | Yes | Drag coefficient 0.47 (smooth sphere). Every flight is stepped 1 ms at a time |
| **Spin and Magnus lift** | Yes | The flywheel surface moves about 3× faster than the counter rollers, so the ball leaves with about 900 rpm of **backspin** (flywheel under the ball). Lift is square to the ball's path and slowly fades (*Spin decay*). On this steep 66° shot it pushes the ball back while it rises, so far shots need about 75 rpm **more**. The web app can also model an undershooter (the ball goes under the flywheel and leaves with **topspin**, so lift pushes it down) and a fixed hood instead of counter rollers (the hood doesn't move, so the ball leaves rolling at half the flywheel's surface speed). The robot's tables use the robot's own shooter |
| Robot velocity (shoot on the move) | Yes | Full 3D flight, with drag on the ball's real speed through the air |
| Robot acceleration during the shooting delay | Yes (robot code) | Speed at release = speed now + acceleration × 0.1 s, stopping at zero when braking |
| **Flywheel speed drop per ball** | Yes (estimate) | Each ball takes its energy out of the spinning parts: about 33–45 rpm with the 4 steel flywheels (5200 g·cm²), so the wheel usually stays inside the band. The table shows how long the motor takes to get back into the band when it doesn't (full-power estimate). The robot itself waits for the band, so it can't fire early |
| Ball size, ball-to-lip clearance, angle into the cell | Yes | Ball radius kept clear of both lips and the side walls |
| Where the ball leaves the wheel | Height: yes. Front-to-back: no | You enter the flywheel centre height; the app adds the wheel and ball radius, minus half the squeeze where the ball leaves (at the last counter roller, or at the hood on an undershooter). The squeeze also sets the spin: a squashed ball is thinner between the two contacts, so it spins faster. The app works the squeeze out from the gaps at right angles to the launch direction: above the axle on the robot's shooter, below it on an undershooter. The front-to-back part of that offset (about 2.5 in) and the distance from the axle to the turret pivot are not modelled |
| Gearing | Yes | Entered as stages, drive → driven teeth, in the *Rollers* box: motor → flywheel (scales the motor's speed and torque for the drop and recovery; `Flywheel.GEAR_RATIO` in the robot code must match) and flywheel → counter rollers (sets the rollers' surface speed, so the ball's speed and spin) |
| Number of counter rollers, grip tape | Partly | The rollers' count and mass only add their spinning weight (tiny next to the flywheels). Grip tape thickness adds twice itself to the flywheel diameter. Grip itself (how much the ball slips) is covered by calibrating the rpm per m/s |
| Wheel growth at speed | No | Covered by calibrating the rpm per m/s |
| Bounces off the lips or back wall | No | A ball that would hit a lip counts as a miss |
| Air density, ball wear, battery sag during a burst | No | Recalibrate the rpm per m/s if shots drift |

Spin, drop and robot inputs are in the web app (*Ball*, *Flywheel* and *Robot*). The spinning inertia (5200 g·cm²) comes from SWYFT's spec for the 4 steel flywheels, plus an estimate for the shaft, pulleys and motor. The counter rollers are added from their number and mass. The motor torque is still a **placeholder**. The inertia doesn't change the robot's tables, only the drop and recovery columns.

This follows FRC 4414 HighTide's TideShot: physics worked out offline, 1 ms steps, the shot with the best weakest margin, one speed ratio calibrated from a real shot, and the launch angle measured from slow-motion video. Two things differ, because this shooter has no hood:
- TideShot also picks a hood angle, and handles sideways driving by subtracting the robot's sideways speed from the shot (that needs a hood to fix the angle). Here the angle is fixed, so moving shots are solved as full 3D flights at that angle.
- TideShot sends small polynomial formulas to the robot. Here the robot reads lookup tables, which follow the physics more closely.

---

## Autonomous

There are four in the Autonomous list on the Driver Station. They follow the paths drawn in the Pedro visualizer, saved in the repo as `paths/blue_lm2_turret.pp` and `paths/red_lm2_turret.pp`. These paths were drawn for the turret robot; the no-turret autos use them too until they get their own. The Red paths are the Blue ones turned half a turn around the middle of the field.

- **Blue LM2** and **Red LM2:** the **turret tracks the HIVE** the whole time, also while driving, just like TeleOp. It's already aimed when the robot gets to a shooting spot.
- **Blue LM2 (no turret)** and **Red LM2 (no turret):** for when the turret encoder isn't fitted. The turret servos hold the turret still, and at each shooting spot the **robot turns on the spot** until the shooter (turret held straight, out the right side) faces the HIVE, like holding shoot in the no-turret TeleOps.
- **Blue 2 Tip** and **Red 2 Tip** (also in no-turret versions): tip our HIVE twice. Same start spot and setup as LM2. It shoots the preload right where it starts, without moving, into the raised top CELL (tip 1). Then it goes into the side wall FLOWER and takes its POLLEN, drives down beside the HIVE, and shoots into the bottom CELL, which is now raised (tip 2). Then it drives straight into the end wall FLOWER (the 2nd FLOWER), takes its POLLEN and shoots that into the bottom CELL too, so tip 2 gets enough balls. Then it parks beside the HIVE. It uses LM2's own path points, without the GARDEN pickup and the LOADING ZONE trip. How many balls it takes to tip the HIVE isn't in the code: each shot feeds for `FEED_SEC` (2.5 s; 4 s at the 2nd FLOWER, `FLOWER_FEED_SEC`). Not run on the robot yet.

**The intake is on the robot's back** (the end opposite the code's "front"). Every path heading is turned half a turn from the visualizer files, so the intake leads on every pickup. The robot starts exactly as before, then spins half a turn in the first part of its first path. The `.pp` files in `paths/` still have the old headings: add 180° to each if you redraw from them. Without the turret the robot now turns about half a turn at each shooting spot, so those shots take longer. Not run on the robot yet.

**At the start** every path auto sits still for `START_WAIT_SEC` (3 s, in `auto/Lm2Auto.java`) while the flywheel spins up, then begins step 1. **Flower mech:** it goes down at the start of the first FLOWER pickup (side wall) and stays down until after the 2nd FLOWER (end wall), then comes back up at the start of the next step. **Feeding:** while shooting, the intake pushes balls in at 0.7 power (`AUTO_FEED_POWER` in auto, `Intake.FEED_POWER` in TeleOp, `FEED_POWER` in Simple Auton and the One File TeleOps; was 0.8). At each FLOWER the robot stays still for `FLOWER_WAIT_SEC` (1.5 s) with the intake on, to take all the POLLEN, before it shoots or drives on.

**Before INIT:** place the robot on the path file's start point, facing the start heading. Telemetry shows both during INIT. The robot starts **sideways** along the wall with the turret **straight** (out the right side), so the turret faces the HIVE. That's the same for the turret and no-turret versions. The turret versions zero the turret there at INIT (TeleOp keeps that zero), and telemetry shows how far straight is from the HIVE's centre (about 2° on blue, 0° on red).

**What it does, step by step** (the same on both sides):

| Step | Path | While driving | At the end |
| --- | --- | --- | --- |
| 1 | Garden line | intake on | |
| 2 | Straight back to the rear spot | intake on | **shoot** (the GARDEN) |
| 3 | Over the HIVE's corner into the side wall FLOWER | flower mech down, intake on (blocker shut) | |
| 4 | Back off it, turning, down beside the HIVE | flower mech stays down, intake on | |
| 5 | Round the HIVE's corner into the FLOWER spot | flower mech still down, intake on | **shoot** (the side wall FLOWER's POLLEN) |
| 6 | Straight into the end wall FLOWER | flower mech down, intake on | **shoot** |
| 7 | Out of the FLOWER into the LOADING ZONE | flower mech back up, intake on | |
| 8 | Back out to the FLOWER spot | intake on | **shoot** (the partner's) |
| 9–11 | Park beside the HIVE, along the wall | intake off (flywheel keeps idling) | |

- **Shooting works like TeleOp:** the flywheel idles at 2500 rpm all auto. At a shooting spot it spins to the speed the shot calculator picks for the distance, and the blocker opens. The turret aims all the time. It feeds only when the shot is possible, the wheel's actual speed is in the scoring band and the shooter is on target (turret, or robot turned, within 2°), for `FEED_SEC` (2.5 s) of feeding in total (4 s at the 2nd FLOWER, `FLOWER_FEED_SEC`, because it shoots there with the flower mech down). Only at the end wall FLOWER (the 2nd FLOWER) is the flower mech down while it shoots; it comes back up at the start of the next step. Time spent waiting for the wheel to get back up to speed between balls does not count.
- **Which CELL it aims at:** the end of our HIVE on the same side as the next shooting spot. From below the HIVE only the bottom CELL can be scored, and the plan only shoots from a side when that side's CELL is raised. Telemetry shows it (`Aiming at`). In TeleOp the aim follows the robot instead (see [Which CELL TeleOp aims at](#which-cell-teleop-aims-at)).
- **Checked on a laptop:** all 8 shots (4 per side) are 38 to 47 in from the CELL, inside the shot table, and within the turret's reach. Without the turret the robot turns up to about 94° at the rear spot (step 2) and 14 to 19° at the FLOWER spots. At the rear spot the robot is close to the wall, so check that it has room to turn.
- **If something goes wrong it moves on:** a shot gives up after `SHOOT_TIMEOUT_SEC` (5 s; 7 s at the 2nd FLOWER), for example when the flywheel never gets to speed, and a path gives up after `PATH_TIMEOUT_SEC` (6 s), for example when the robot is stuck.
- **TeleOp starts where auto ended.** The pose is saved every loop, so this works even if auto is stopped early.
- **Flower mech:** "down" is the flower's position B (`POSITION_B` in `subsystems/Flower.java`), and "up" is position A, where it starts. If that's the wrong way round, swap `FLOWER_DOWN` and `FLOWER_UP` in steps 3 and 4.
- **The settings** (`START_WAIT_SEC`, `FLOWER_WAIT_SEC`, `FEED_SEC`, `SHOOT_TIMEOUT_SEC`, `PATH_TIMEOUT_SEC`, `BLOCKER_CLOSE_DELAY_SEC`) and what each step does are in `auto/Lm2Auto.java`. The paths are in `auto/BlueLm2Auto.java` and `auto/RedLm2Auto.java`.

**The paths only drive accurately once the Pedro tuners have run** (see [Tuning checklist](#tuning-checklist)). The Foresight numbers in `pedro/Constants.java` are still Pedro's examples. Test it slowly first, on half a field, with someone ready to stop it.

**To change a path:** edit it in the visualizer, save the `.pp` file over the one in `paths/`, and copy the new numbers into `BlueLm2Auto.java` or `RedLm2Auto.java` (or ask for those files to be made again from the `.pp` file). Each step in the Java file is one line from the visualizer, in the same order.

---

## Test OpModes

These are for testing on the bench, not for matches. On the Driver Station they're in the group **Test**.

### Flower and Blocker Servo Tuners

These find the two positions of the flower mech (`POSITION_A`, `POSITION_B` in `subsystems/Flower.java`) and of the shooter blocker (`CLOSED_POS`, `OPEN_POS` in `subsystems/Blocker.java`). Run **Flower Servo Tuner** or **Blocker Servo Tuner**. Position 1 is where the servo starts in a match (flower up, blocker closed). Position 2 is the other one (flower down, blocker open).

The servo doesn't move during INIT or at Start, because the positions in the code may not be tuned yet and could drive the mech into a hard stop. Your first button press decides: X or Y goes to a saved position, and any D-pad button starts from the middle (0.5). Keep fingers clear from then on.

| Button (gamepad 1) | What it does |
| --- | --- |
| D-pad up / down | Move the servo by 0.01 |
| D-pad right / left | Move the servo by 0.05 |
| Hold either trigger | Ten times smaller steps (0.001 and 0.005) |
| X / Y | Go to position 1 / position 2 |
| A | Flip between the two positions, like the robot does |
| Left / right bumper | Save where the servo is now as position 1 / position 2 (this never moves the servo) |
| B | Send the position again: turns the servo's output back on if the hub turned it off (see below) |

**Fitting the horn (do this first, or whenever the mech has been taken off the servo):**
1. Take the horn (the arm on the servo's shaft) off, so the servo can turn freely.
2. Run the tuner and press any D-pad button. The servo goes to the middle (0.5) and holds there.
3. Put the horn back on with the mech in the **middle** of its travel.

Now 0.5 is always a safe spot, and both positions are within reach on either side. If the horn is on the wrong way, the first press can drive the mech into a hard stop.

How to use it:
1. Press a D-pad button to start from the middle. Move the servo until the mech sits where you want it. Don't leave it pushing hard against a hard stop: back off 0.01 or so, or the servo strains and gets hot.
2. Press the left bumper (position 1) or the right bumper (position 2) to save it. Do the same for the other position.
3. Press A a few times to check both positions.
4. Copy the two saved numbers into the Java file (`subsystems/Flower.java` or `subsystems/Blocker.java`). Saved values are used by every OpMode, so you can try them in TeleOp straight away. They are lost when the robot is powered off or new code is installed (*Restart Robot* on the Driver Station keeps them).

**What the screen shows:** only three numbers: where the servo is now (`-` until the first press) and the two saved positions, by their names in the Java file.

**If the servo goes limp** (you can turn it by hand, and it's silent): the hub may have turned that port off, usually because the servo stalled pushing against a hard stop. Pick a position away from the stop (D-pad, X or Y), or press B to send the position again. Every move turns the output back on. If a held trigger makes the D-pad seem to do nothing, that's the tiny 0.001 steps: let go of the triggers.

### Turret Tuner

Tunes the turret from gamepad 1, without putting new code on the robot. Point the turret **straight** (out the right side) before the first INIT after the robot powers on.

Before Start, turn the turret left by hand: the angle must go **up**. If it goes down, set `ENCODER_SIGN` to `-1` first.

| Button (gamepad 1) | What it does |
| --- | --- |
| A | Next mode: POWER, SERVOS, AIM, TRACK |
| D-pad left / right | Pick a number |
| D-pad up / down | Change it |
| Y | Clear a turret fault |
| Left / right bumper (hold, POWER) | Turn left / right at `TEST_POWER` |
| X / B (AIM) | Move the target 30° left / right |
| Sticks (TRACK) | Drive; the turret keeps pointing at one spot 48 in away |
| X (TRACK) | Pick a new spot, where the turret points now |

1. **POWER** (nothing moves by itself): raise `TEST_POWER` until holding a bumper just moves the turret: that is `START_POWER_LEFT` / `RIGHT`. Left bumper must turn it **left**.
2. **SERVOS:** run each servo alone (bumpers) and check the encoder counts.
3. **AIM** (robot doesn't drive): press X and B. Raise `AIM_GAIN` if it's slow. Raise `STOP_LAG_SEC` if it swings past. `HOLD_DEG` is how close counts as there.
4. **TRACK:** spin the robot in place and tune `ROBOT_TURN_FF`. Then drive sideways past the spot and tune `DRIVE_FF`. Raise if the turret lags, lower if it gets ahead. Spinning a lot makes the turret wrap round at the back; that's normal.

Copy your numbers into `subsystems/Turret.java`. They're lost when the robot app restarts. The Auto Tuner sets all of them by itself and saves them; use this one to check by hand.

### Turret Auto Tuner

Tunes the turret by itself and **saves** the numbers on the Control Hub (`/sdcard/FIRST/turret_tuning.txt`). Every OpMode loads them when it starts, also after a restart or new code. Nothing to copy.

1. Point the turret **straight** (out the right side). Press A in INIT to zero there.
2. Charge the battery (above 12.5 V). Keep hands and wires clear of the turret.
3. Press Start and wait about **10 minutes**. The robot does not drive; only the turret moves. The robot's spinning and driving are pretended (with made-up Pinpoint noise).
4. Hold **B** or press STOP to stop at any time. The turret stops at once and nothing is saved.

In INIT: **A** zeroes again, **X** also finds the hard stops, **first**, before any other test, starting from straight (about 1 more minute). So the later tests use the real stops and never run into one. The limits it finds are used until the app restarts but not saved: send Claude the photo so they go in the code, **Y** deletes the saved numbers. The screen shows which numbers are in use (saved or from the code).

| Step | What it does | What it sets |
| --- | --- | --- |
| 0. SELF-CHECK | Runs each servo alone. Each must turn the turret left and make the angle go up. If not, it says which servo, or to flip `ENCODER_SIGN` or `SERVO_DIRECTION` | nothing |
| 1. FRICTION | Raises the power slowly until the turret just moves, each way | `START_POWER_LEFT` / `RIGHT`, `STALL_DEADBAND` |
| 2. SPEED TABLE | Runs the turret at 10 powers each way and measures the speed, and how far it slides after the power is cut | `SPEED_POWERS`, `SPEED_LEFT`, `SPEED_RIGHT`, `AIM_MAX_SPEED`, `STOP_LAG_SEC`, `STOP_DECEL` |
| 3. STOPS (only with X) | Pushes gently into each hard stop, sets the limits 25° inside | `MIN_ANGLE`, `MAX_ANGLE` (not saved) |
| 4. AIM | Moves 80°, 25° and 8° each way, twice, with different slides, gains and hold zones. Scores how long it is off target, overshoot, end error and shaking. The gain is also scored with the robot spinning | `STOP_LAG_SEC`, `STOP_DECEL`, `AIM_GAIN`, `HOLD_DEG` |
| 5. KEEP UP | Pretends the robot spins, then drives sideways past a spot | `ROBOT_TURN_FF`, `DRIVE_FF` |
| FINAL TEST | 20 moves to random spots, once with the new numbers and once with the old ones | saves the new numbers only if they are not worse |

It says **PASSED** (end error under 2°, overshoot under 5°, no faults, no encoder jumps) or **CHECK IT**. The last line starts with `RESULT`: send a photo of it to Claude.

- **Encoder jumps:** one tooth of the encoder gear is 6.4° of turret. If the angle jumps more than 5° in one loop, the encoder gear skipped a tooth (loose mesh, or the cable pulling the encoder). After 5 jumps it stops and says so: fix the mesh first, no tuning can aim with it.
- **Edge warning:** each number is tried from a list. If the best is the first or last on the list, it says so.
- It stops if the turret gets within 8° of a limit (except while finding the stops), or after 4 turret faults.
- Each loop takes at least 20 ms, like a TeleOp loop, so the numbers fit TeleOp.
- **Laptop check:** the tuner was run against 10 simulated turrets (gentle, steep, laggy, coasty, sticky, uneven, noisy, slow loop, a skipping encoder, and a very bad one). On all 8 realistic ones it passed and saved, with end errors under 1.5° and overshoot under 3.5°, at loop times of 12 to 30 ms (one exception: the steep turret at a 30 ms loop overshot 6.6°). It stopped correctly on the skipping encoder, and it kept the old numbers on the very bad one. **Not run on the robot yet.**

### Flywheel Auto Tuner

Tests the flywheel by itself. Press Start and wait about 3 minutes. The wheel spins to full speed, so keep hands, wires and balls clear. Hold B or press STOP to stop.

1. **Encoder:** 0.3 power for 3 s. Counts dropouts, spikes and backwards reads (the "ENCODER LOST" problem).
2. **Curve:** power 0.3 to 1.0: the real rpm, current and battery at each.
3. **Coast:** how long the wheel takes to fall to half speed with the motor off.
4. **Bang-bang:** targets of 1000 to 1800 ticks/s through the real `Flywheel` class: spin-up time, average held speed and ripple. It says if `READY_TOLERANCE_RPM` is too small for the ripple.

Send the lines on the screen (or the last "RESULT" line) to Claude.

The `Flywheel` class ignores noisy encoder reads: it keeps the last 7 speed reads and uses the 2nd highest (the encoder drops reads low at high speed) (`Flywheel.FILTER_ENCODER`, on by default), so a bad cable that sometimes reads -1900 or 7300 rpm does not make the wheel pulse or trip "ENCODER LOST". It is a backup, not a fix: fix the cable too. The Auto Tuner's curve step shows the raw readings; its bang-bang step shows the filtered ones.

### Turret Limits

Sets how far the turret may turn each way, by hand, can measure the encoder scale with full turns, and saves both on the Control Hub (`/sdcard/FIRST/turret_limits.txt`). Every OpMode uses the saved numbers after that, instead of `MIN_ANGLE` / `MAX_ANGLE` / `TICKS_PER_DEGREE` in `Turret.java`.

1. Put the turret **straight** (out the right side) and press INIT. A zeros it here again.
2. Press Start. The left stick turns the turret slowly (hold the right trigger for faster). The old limits are off while this runs, so watch the wires.
3. Turn it right as far as it should ever go. Press the **right bumper**. The screen shows a negative number.
4. Turn it left as far as it should ever go. Press the **left bumper**. The screen shows a positive number.
5. Optional, **measure the scale** (do this if the code thinks the turret is further round than it really is):
   1. Put a piece of tape on the turret and one on the frame next to it. Turn the turret right to about −220 on the screen and line the tapes up. Press **B**.
   2. The turret now turns left about 300° **by itself** and stops. Finish the turn with the left stick, slowly, until the tapes line up again. Press **B**. The screen shows the ticks per degree for that turn.
   3. It then turns back right by itself. Finish with the stick at the tapes and press **B** again. That's a second turn.
   If it stops early ("stopped moving"), finish with the stick. Moving the stick always takes over.
   4. The two turns should be under 1.5% apart. If they're further apart, the encoder gear is probably slipping: fix the gear mesh first. X forgets the turns.
   The screen also shows how far off the code was (for example "+9.5%, +26° over a 277° turn").
6. Press **A** to save. If you only set one side, the other keeps its old number. If you measured the scale, it is saved too, and the limits you marked stay at the same real spots.

Y in INIT deletes the saved file (`Turret.java`'s limits and scale come back after the robot app restarts). It refuses numbers that don't make sense: the right limit must be 5° to 450° right of straight, the left 5° to 450° left, 480° at most in all; a full turn must be within 25% of what the gears say (49 ticks per degree), and a saved scale must be 30 to 80. After saving a new scale, send Claude the number so it goes in the code too, and re-run the Turret Auto Tuner (without X): its speeds were measured in the old degrees. Save, load and the scale math are checked on a laptop, not yet on the robot.

### Odometry Direction Check

Run this **first** whenever the odometry seems wrong. The robot **drives itself** a short way three times (press A for each), so nobody has to know which end is the front:

1. **Forward** (the end the left stick drives toward in a Robot Centric TeleOp): x must go up.
2. **Left** (the side opposite the shooter): y must go up.
3. **Turn left** (counterclockwise from above): heading must go up.

After each move the screen says **OK**, or which setting to flip in `pedro/Constants.java` (`xPodDirection` / `yPodDirection`). Last, it **spins half a turn** on the spot: if x and y seem to move while it only turns, the pod offsets are wrong (the turret aim then drifts whenever the robot turns), and the screen gives the offsets to use. Watch the robot too: it must really move forward, then left, then turn counterclockwise. If it moves some other way, the drive motors are set up wrong, not the odometry. Needs about 1 m of clear floor on the robot's front and left. Hold B or press STOP to stop. It changes nothing by itself: send a photo of the screen.

### Pinpoint Heading Check

The robot spins on the spot by itself, 10 turns left (and 10 right if you press X), and stops when the Pinpoint says the turns are done. Put tape on the floor and line a robot edge up with it first. Needs 1 m of clear floor.

If the Pinpoint heading is right, the robot ends up pointing exactly where it started. Tell Claude how many degrees it is short of or past the start, and which way. It also shows how much the heading drifts while the robot stands still for 5 s.

### Flywheel Idle Test

Should the flywheel idle (spin slowly between shots), and how fast? There are three choices:
- **Idle:** the motor keeps the wheel at, say, 1500 rpm. The spin-up is quicker, but it uses battery the whole match.
- **Coast:** turn the motor off after a volley. It's free, and the wheel is still turning when the next volley starts.
- **Off:** start from a full stop. Free, and the slowest spin-up.

This OpMode measures all three and shows the current draw live. Only the flywheel runs. **Put the robot on a stand and keep balls out of the shooter.**

| Button (gamepad 1) | What it does |
| --- | --- |
| **Bumpers** | Shot distance (from the shot table), 3 rows per press. Sets the shot speed and the scoring band. **Pick it before pressing Y**: the bumpers do nothing during the automatic test |
| **Y** | Automatic test: every idle speed in `IDLE_LEVELS` (0, 1000, 1500, 2000, 2500 rpm), then one coast run. Takes about 2 to 4 minutes, mostly waiting for the heavy steel flywheels to coast down |
| **B** | Stops the automatic test, motor off |
| **D-pad up / down** | Manual idle speed, 250 rpm per press (0 = motor off) |
| **Hold A** | Manual spin-up to the shot speed. Telemetry shows how long it took to get into the band and the charge it used (mAh, average and peak current). Let go to drop back to idle |
| **X** | Clears a flywheel encoder fault |

For each idle speed the automatic test:
1. gets to that speed and waits until the wheel stays there for 0.5 s. Coming down from the shot speed, the motor is off until the wheel coasts down to the idle speed, so the motor never brakes the wheel;
2. averages the current that idle costs, for 3 s;
3. asks for the shot speed and times how long until the wheel is **steady in the scoring band**. This uses the same rule as the robot: feeding starts 20 rpm inside the band and stops only when the wheel leaves the band;
4. holds the shot speed for 1.5 s and averages that current.

Some idle speeds are skipped, and telemetry says which and why:
- **Already inside the scoring band:** that isn't idling, it's running at shot speed all match. At close distances 2500 rpm gets skipped.
- **Between 0 and 250 rpm** (`MIN_IDLE_RPM`): the flywheel shuts itself off if its encoder reads under 100 rpm for 2 s while it is driven, because it thinks the cable is unplugged. Use 0 (motor off) instead.

If the wheel doesn't coast down to an idle speed within 30 s, that level's idle current isn't measured: asking the motor for a lower speed then would just pull the wheel down. Its spin-up is still timed. A level that was stopped part-way (B, a fault, or Stop) shows as "not finished", and has `completed = false` in the results file.

Then the **coast run**: spin up to the shot speed, motor off for `COAST_SEC` (6 s, a typical gap between volleys), then time the spin-up from whatever speed the wheel is still at.

Telemetry always shows the current live: the flywheel motor and all the hubs together (what the battery supplies), each as "now" and as a 1 s average. To read a manual idle draw, set the idle with the D-pad and read the average.

After the automatic test, telemetry lists each level with:
- its **idle draw** (amps, averaged over 3 s);
- the battery it would use idling for a whole 2:30 match (mAh). That is the most it could cost: the real figure is lower, because the robot isn't idling the whole time;
- its **spin-up**: the time to get steady in the band, the charge that took (mAh), and the average and peak current on the way.

Compare the two costs: idling costs a little all the time, and saves part of every spin-up. For example, if idling at 1500 rpm costs 17 mAh a match and saves 3 mAh per spin-up, it only pays off in battery with more than about 6 spin-ups a match. Mostly, though, idling buys time, not battery. The results file also has the spin-up charge measured at the hubs (`spinup_hub_amp_s`).

Then it suggests one of these:
- **Don't idle**, if even a full stop is steady in the band within `TARGET_SPINUP_SEC` (0.5 s).
- **Turn the motor off between volleys**, if the coast run is fast enough. It also says what to idle at for longer gaps.
- **Idle at the lowest speed that is fast enough.**

Change `TARGET_SPINUP_SEC` to the spin-up your drivers can live with.

Each level is measured once, and the spin-up times are only good to about one loop. Telemetry shows the loop time (expect 15–25 ms, because reading the current costs extra messages to the hub). So:
- Run the test **twice**, once on a full battery and once on a used one (about 12.3 V).
- Trust only differences bigger than a loop or two.
- If a higher idle comes out slower than a lower one, telemetry warns you to run it again.

If the flywheel encoder faults during the test, the test stops and the saved file is marked "results NOT valid".

Every run saves two files on the Control Hub in `/sdcard/FIRST/data/`, named with the distance, date and time, so runs never overwrite each other:
- `flywheel_idle_68in_<date>_<time>_results.csv`: one line per level, plus the run's distance, shot speed and band;
- `flywheel_idle_68in_<date>_<time>_trace.csv`: every loop, for graphs.

Download them with the REV Hardware Client.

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

The code finds each part by its **name** in the robot configuration on the Driver Station, not by its port. Set up the configuration like this, with these exact names (capital letters matter):

| Where | Port | Name | Type in the configuration | What it is |
| --- | --- | --- | --- | --- |
| Control Hub, motors | 0 | `bl` | Motor | Back left drive |
| Control Hub, motors | 1 | `fl` | Motor | Front left drive |
| Control Hub, motors | 2 | `br` | Motor | Back right drive |
| Control Hub, motors | 3 | `fr` | Motor | Front right drive. The **turret encoder** cable goes in this port's encoder socket (the small 4-pin one): the turret reads it through `fr`, so it needs no name of its own |
| Expansion Hub, motors | 1 | `in2` | Motor | Intake motor 2 |
| Expansion Hub, motors | 2 | `shooter1` | Motor | Flywheel. Its **encoder cable must be plugged into port 2 too**, or the flywheel faults |
| Expansion Hub, motors | 3 | `in1` | Motor | Intake motor 1 |
| Control Hub, servos | 0 | `gate` | Servo | Shooter blocker (the gate) |
| Control Hub, servos | 2 | `turret2` | Continuous Rotation Servo | Turret servo |
| Control Hub, servos | 4 | `turret1` | Continuous Rotation Servo | Turret servo |
| Expansion Hub, servos | 0 | `flower` | Servo | Flower mech |
| Expansion Hub, servos | 2 | `turret3` | Continuous Rotation Servo | Turret servo |
| Expansion Hub, servos | 4 | `turret4` | Continuous Rotation Servo | Turret servo |
| an I2C port | any | `pinpoint` | goBILDA Pinpoint | Odometry |

- The drive's left side is reversed in code. If a wheel spins the wrong way, the Mecanum AutoTune (see Tuning checklist) finds the right directions.
- **No Servo Hub any more:** the servos are on the Control Hub and the Expansion Hub. Servo ports 1, 3 and 5 are empty on both hubs. Plug each servo with its **black ground** wire on the **−** pin marked next to the port (the SWYFT servo's light gray wire is signal). Keep the turret servos split between the two hubs: each hub can supply less servo power than the Servo Hub could.
- If the two intake motors fight each other, flip `IN1_DIRECTION` or `IN2_DIRECTION` in `subsystems/Intake.java`.
- The turret encoder is read through the front-right drive motor (`Turret.ENCODER_NAME` = `fr`), because a port has only one name. The turret only reads that count. It never resets it or changes the motor, so the drive isn't affected, and the drive motor's own encoder can't be plugged in (the drive uses the Pinpoint instead). The SDK flips a reversed motor's count; the turret code undoes that, so reversing `fr` doesn't change the turret's direction. Port 3 counts fast enough for this encoder (ports 0 and 3 are the fast ones).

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

### Connecting to the robot over Wi-Fi

1. Turn the robot on and connect your laptop to the **robot's Wi-Fi** (the Control Hub's network).
2. Open a terminal. Android Studio has one built in: the **Terminal** tab at the bottom.
3. Run the command for your computer:

   **Windows** (PowerShell, which is what Android Studio's Terminal uses on Windows):
   ```powershell
   & "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.43.1:5555
   ```

   **Mac** (Terminal):
   ```bash
   ~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555
   ```

4. It should say `connected to 192.168.43.1:5555`. The Control Hub now shows up in Android Studio's device list at the top (as "REV Robotics Control Hub" or similar).

- `192.168.43.1` is the Control Hub's address on its own Wi-Fi, and `5555` is the port for connecting. Both are always the same.
- If it says `failed to connect` or `unable to connect`, check that the laptop is on the robot's Wi-Fi, not your home or school Wi-Fi. Then run the command again.
- If Android Studio put its SDK somewhere else, the path is in **Settings → Languages & Frameworks → Android SDK** ("Android SDK Location"). Use that folder followed by `platform-tools`.
- To disconnect: same command with `disconnect` instead of `connect`.

### Putting the code on the robot

1. Connect to the robot (above, or with a USB cable).
2. In Android Studio, pick the Control Hub in the device list at the top, and **TeamCode** in the box next to it.
3. Press the green **Run** button (▶). It builds the code and installs it on the Control Hub. That takes about a minute. For quick changes use [Sloth](#quick-upload-with-sloth-a-few-seconds-instead-of-a-minute) instead.
4. On the Driver Station, the new OpModes show up in the list. If an OpMode is missing, the build put an older version on: press Run again.

### Quick upload with Sloth (a few seconds instead of a minute)

Sloth sends only the changed TeamCode code to the Control Hub and swaps it in, without reinstalling the whole app. It comes with Pedro's tuning library; `TeamCode/build.gradle` adds its deploy plugin (version 0.3.2).

**Once, to set it up:**
1. Do one normal install with the green **Run** button (TeamCode), so the robot has the Sloth version of the app.
2. In Android Studio, open the run box at the top (where it says TeamCode). Edit Configurations, pick **TeamCode**, and under **Before launch** press **+** → **Run Gradle task**. Project `:TeamCode`, task `removeSlothRemote`. Move it to the top of the list and press OK. Now a normal install always clears the old Sloth code first, so it can't hide the new install.
3. If the Control Hub has any OnBotJava files or External Libraries, delete them (Program and Manage page on the Driver Station or the hub's web page). Sloth 0.3.2 crashes if they are there.

**Every time after that:**
- Pick **Sloth Deploy** in the run box and press ▶. Stop the OpMode first if one is running: Sloth swaps the code in when the OpMode ends.
- The new code stays after the robot restarts.

**Use the normal Run (TeamCode) instead when you:**
- change `build.gradle`, `build.dependencies.gradle` or a library version,
- change anything outside the `teamcode` folder (FtcRobotController),
- see something odd after a Sloth deploy (an OpMode missing, an old version running). **Remove Sloth** in the run box clears Sloth's code from the robot by hand.

Checked here: the build makes the `deploySloth` and `removeSlothRemote` tasks and both builds work. Not tried on the robot yet.

### Sending your changes to GitHub (commit and push)

Do this from Android Studio, so the whole team gets your changes. The first time only:

- **Sign in to GitHub:** **Settings** (on a Mac: **Android Studio → Settings**) **→ Version Control → GitHub → +**, then **Log In via GitHub**. Your GitHub account must be in the team's organization.
- **Put your name on your commits:** in the Terminal tab run `git config --global user.name "Your Name"`. Otherwise your commits don't show who made them.

Every time:

1. **Get the latest code first:** **Git → Pull** (or **Update Project**: Ctrl+T on Windows, Cmd+T on a Mac). This brings in your teammates' changes, so yours go on top of them.
2. **Commit:** **Git → Commit** (Ctrl+K / Cmd+K). Tick the files you changed, write a short message that says what you changed (for example "Flywheel speed 3000 to 3200"), then press **Commit**. This saves a snapshot on your laptop only.
3. **Push:** **Git → Push** (Ctrl+Shift+K / Cmd+Shift+K), then **Push**. Now it's on GitHub for everyone.

- **"Push rejected" or "fetch first":** someone pushed since you pulled. Do step 1 again, then push.
- **"Permission denied" or error 403:** GitHub refused your login. Log out and back in under **Settings → Version Control → GitHub**. If that doesn't help, make a **classic personal access token** on GitHub (**Settings → Developer settings → Personal access tokens → Tokens (classic)**, tick `repo`) and paste it when Android Studio asks for a password. Keep the token private: never put it in the code, a commit message or a chat.
- Never commit passwords, keys or tokens. Check the file list in the Commit window before you press Commit.

---

## Tuning checklist

Every value below is a placeholder until it's checked on the robot. Go roughly in this order.

**1. Wiring and directions**
- [ ] Driver Station config names match the table above.
- [ ] Drive motors: each wheel spins forward when the robot drives forward (`pedro/Constants.java`).
- [ ] Intake motors pull balls in on the right trigger (`subsystems/Intake.java`).
- [x] Turret `SERVO_DIRECTION`: `REVERSE` (FORWARD turned it the wrong way). Positive power must turn the turret **left** (counterclockwise from above). Real stops: 90° clockwise, 360° counterclockwise (team measured). `MIN_ANGLE` −226 / `MAX_ANGLE` +170 (set with Turret Limits, 48.17 ticks per degree, then 10° shorter each side) stay inside the stops the Auto Tuner found (277° clockwise / 195° counterclockwise of straight).
- [ ] Turret `ENCODER_SIGN` and limits: INIT a turret TeleOp with the turret straight (out the right side). The servos stay off until Start, so turn the turret by hand and watch the angle on the *Turret encoder* line: it must go **up** when you turn it left (counterclockwise). If it goes down, set `ENCODER_SIGN` to `-1`. Then check the limits: about **−90** at the clockwise end, about **+360** at the counterclockwise end.
- [x] Flywheel `DIRECTION`: `FORWARD` (REVERSE then spun the wheel the wrong way). Check it shoots the right way.

**2. Pedro Pathing (AutoTune)**
- Connect to the robot's Wi-Fi, open `http://192.168.43.1:10158`, and run the tuners. See the [Pedro docs](https://pedropathing.com/docs/pathing/installation).
- [ ] Mecanum tuner.
- [ ] Pinpoint pods are set from robot v9-solar in `pedro/Constants.java`: forward pod offset (X) −60.1 mm, strafe pod offset (Y) 46.6 mm (from the Odometry Direction Check's half spin; the CAD said 142.25 and 0, and with those the robot seemed to move 16 in while only spinning), 34.311 ticks per mm, forward (X) pod FORWARD, strafe (Y) pod REVERSED (the Odometry Direction Check showed y counting down when the robot slid left; front = the end stick up drives toward in a Robot Centric TeleOp, opposite the intake). Check them with the [Odometry Direction Check](#odometry-direction-check). The X offset is how far the forward pod sits to the **side** of the centre (left = +), not forward. **Check them on the robot:** push it forward 48 in and X should read about +48 with Y about 0; push it left and Y should go up; spin it 360° on the spot and X and Y should stay within about 0.5 in. A wrong sign shows up as the position drifting about 16 in every quarter turn. If it fails, run the Pinpoint tuner (pod type **Custom**) and paste its whole block, unit lines included.
- [ ] Foresight tuner (path following, used by auto-hold).

**3. Turret** (`subsystems/Turret.java`)
- [ ] Turn it by hand to check the wiring has slack from straight to 90° clockwise and to 360° counterclockwise.
- [ ] Run the [Turret Auto Tuner](#turret-auto-tuner). It sets and saves everything below; it must say PASSED with 0 encoder jumps.
- [ ] Check it: with the robot still, nudge the aim with the D-pad. The turret should get there quickly and stop without swinging past.
- [ ] Spin the robot on the spot and drive sideways past the HIVE at about 40 in, watching the turret error on telemetry. If it trails, raise `ROBOT_TURN_FF` / `DRIVE_FF` a little in the Turret Tuner; if it runs ahead, lower it.
- [x] `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN`: where the turret center is relative to the robot center. Set from robot v9-solar: 47.9 mm (1.89 in) forward, 0 left.

**4. Shooter**
- [ ] **Shot table** (see [How shots are worked out](#how-shots-are-worked-out)):
  - Launch angle is set to **66.0°**, which is **assumed**. CAD shows a line at 24.01° from horizontal, and the ball leaves at right angles to the line through the flywheel and counter roller axles. Check that the 24° line is that one, and check the angle against slow-motion video of a real shot. A real 24° launch could not reach the raised cell from anywhere on the field.
  - In the web app, set the real flywheel centre height (floor to the middle of the flywheel axle), the gaps to the counter rollers and the hood, and the grip tape thickness, and weigh a ball.
  - Do the web app's two calibrations (launch angle, then rpm per m/s), then paste the new `ShotTable.java` and `MovingShotTable.java`. The table in the repo now uses **placeholder geometry**.
- [ ] `ShotCalculator.java`: `LATENCY_SEC`, `MAX_ACCEL_IN_PER_SEC2` and `TOP_SPEED_IN_PER_SEC` (shoot on the move; keep the top speed the same as the web app's). `Flywheel.java`: `WINDOW_MARGIN_RPM`.
- [x] Flywheel spinning inertia in the web app: 5200 g·cm² (4 SWYFT 72 mm steel flywheels). If you have the web app open from before, press *Use the robot's table settings* to load it. That keeps your calibrated efficiency.
- [ ] In the web app: the robot's real top speed after the Pedro tune.
- [ ] `Flywheel.java`: `RPM_STEP` (how much each D-pad press changes the speed).
- [ ] Flywheel speed control (see [How the flywheel holds its speed](#how-the-flywheel-holds-its-speed)). Use the Flywheel Idle Test's manual mode, which shows the motor power:
  - `KV_VOLTS_PER_RPM`: hold a speed with the D-pad and watch the power settle. KV = power × battery volts ÷ rpm. Do it at 2 or 3 speeds.
  - `KS_VOLTS`: the smallest power × volts that just keeps the wheel turning slowly.
  - `BANG_BELOW_RPM` (150): hold A and watch the top speed. If it goes past the top of the band, try a little higher or lower: overshoot can come from stopping full power too late (raise it) or from the I part building up on a slow way in (lower it, or lower `KI_VOLTS_PER_RPM_SEC`). If the wheel crawls up the last 100 rpm, lower it.
  - `KP_VOLTS_PER_RPM`, `KI_VOLTS_PER_RPM_SEC`: raise KP if the speed sags after a shot. Lower it if the speed wobbles.
- [ ] Run [**Flywheel Idle Test**](#flywheel-idle-test) twice (full battery, then a used one) to decide whether the flywheel should idle, coast or stop between volleys. The TeleOps don't idle yet: the flywheel is either at the shot speed or off (A).
- [x] `Blocker.java`: `CLOSED_POS` 0.750 and `OPEN_POS` 0.500, set by the team.
- [x] `Flower.java`: `POSITION_A` 0 (up) and `POSITION_B` 0.5 (down). Fine-tune with the [Flower Servo Tuner](#flower-and-blocker-servo-tuners) if needed.

**5. Field** (`FieldConstants.java`)
- How the field sits in the code (the same frame as the Pedro visualizer and the auto paths): the audience is at the bottom (low y), red's drivers at the left wall, blue's at the right wall. The field is the same after half a turn (the GARDENs are in opposite corners).
- [ ] `BLUE_HIVE` (84.5, 72) and `RED_HIVE` (59.5, 72): the HIVE pivots, seen from above, taken from the field drawing. Check them: drive the turret pivot right under each HIVE's pivot and copy the X/Y from telemetry.
- The code aims at a CELL's mouth: 15.7 in (`MOUTH_OFFSET_IN`) from the pivot, toward that end.
- [ ] `BLUE_RAISED_AT_START` (top end) and `RED_RAISED_AT_START` (bottom end): which end starts raised. The manual says the CELL that points at a FLOWER starts tilted down. Check this on the real field. TeleOp doesn't use this: it aims at the CELL on the robot's half of the field.
- `BLUE_START` and `RED_START` are the autos' start points, and TeleOp's too when no auto ran before it. Field-centric "forward" and the Options heading reset come from them (`forwardFor`): the way the shooter side points at the start spot, start heading + `Turret.STRAIGHT_DEG` (−90°). Blue: 0° − 90° = 270°. Red: 180° − 90° = 90°.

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
│   ├── RedRobotCentricTeleOp.java
│   └── SimpleTeleOp.java         drive, intake, flower, blocker only (no flywheel, no turret)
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
├── test/
│   ├── FlywheelIdleTest.java     test OpMode: best flywheel idle speed, current draw
│   ├── FlywheelIdleSweep.java    the automatic part of that test (no hardware)
│   ├── ServoTuner.java           finds a two-position servo's positions
│   ├── FlowerServoTuner.java     test OpMode: flower POSITION_A / POSITION_B
│   └── BlockerServoTuner.java    test OpMode: blocker CLOSED_POS / OPEN_POS
├── pedro/
│   ├── Constants.java            drivetrain, Pinpoint and Foresight config
│   └── Tuning.java               AutoTune entries
├── FieldConstants.java           HIVEs, raised ends, start spots, forward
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
