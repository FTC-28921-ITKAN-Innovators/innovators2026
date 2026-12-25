package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleTable;
import org.firstinspires.ftc.teamcode.shooting.DistanceTable;
import org.firstinspires.ftc.teamcode.shooting.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.HeadingAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PowerMonitor;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretLock;

import java.util.List;
import java.util.Locale;

/**
 * Shared TeleOp. The four Blue/Red, Field/Robot Centric TeleOps only pick the alliance and
 * the drive style; everything else is identical. The driver (gamepad 1) runs everything; the operator
 * (gamepad 2) can also adjust the turret aim.
 *
 * Gamepad 1 (the main buttons are the same as Simple TeleOp's)
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Right trigger       intake (hold)
 *   Left trigger        outtake (hold)
 *   Right bumper        SHOOT (hold): spins up the flywheel, opens the blocker and
 *                       feeds only when the shot can go in: the flywheel's actual speed is
 *                       inside the band that scores from here, and the turret is on target.
 *                       If the speed leaves that band (too slow after a shot, or too fast),
 *                       or the shot isn't possible (too close to the HIVE, too far, moving
 *                       in a way that can't score), feeding stops and the blocker closes.
 *   Left bumper (L1)    RAMP UP (hold): the flywheel spins to the shoot speed, blocker shut,
 *                       no feeding, so the shot is ready when the right bumper is pressed
 *   Y                   flower mech up / down
 *   A                   RESTART the flywheel (after it shut itself off), no robot restart needed
 *   D-pad up / down     shoot speed +/- 50 ticks/s on top of the fixed speed
 *                       (Flywheel.FIXED_TICKS_PER_SEC; DistanceTable if USE_DISTANCE_TABLE)
 *   B                   reset the speed adjustment to 0
 *   D-pad left / right  turret aim 5 degrees left / right (big steps)
 *   Back (Share)        clear a turret fault
 *   Left stick button   precision driving (hold to slow down)
 *   Right stick button  HOLD: turret goes limp. Push it straight out the right side by hand,
 *                       then let go (after at least 1 s) = re-zeroed there
 *   X                   auto-hold on/off
 *   Options (Start)     reset the heading: point the robot's FRONT straight down the field
 *                       (away from your drivers), then press. The robot now knows which way
 *                       it faces, so the turret / auto-aim track the goal correctly again,
 *                       and field-centric "forward" is reset too. Only the heading changes,
 *                       not the robot's x / y spot.
 *
 * Gamepad 2 (operator)
 *   Left / right bumper turret aim 1 degree left / right (fine steps)
 *
 *   The turret always tracks this OpMode's alliance goal, from anywhere on the field: the CELL at
 * the end of our HIVE in the half of the field the robot is in: audience half -> audience-side CELL,
 * scoring table half -> scoring-table-side CELL. No button needed when the HIVE tips.
 * The controller rumbles when the flywheel gets inside the band that scores.
 *
 * NO-TURRET versions (fixedShooter() = true, for when the turret encoder isn't fitted):
 * the turret servos only hold the turret still, straight out the right side (HeadingAim.SHOOTER_FACING_DEG),
 * and the whole robot turns to aim instead. Buttons that change:
 *   Right bumper        SHOOT (hold): also turns the robot so the shooter faces the goal
 *                       (the right stick's turning is ignored meanwhile); feeds only when
 *                       the robot is aimed, as well as the speed and shot checks above
 *   D-pad left / right  aim 2 degrees left / right
 *   Back (Share)        auto-aim on/off (off: you turn the robot yourself; it still only
 *                       feeds once the robot is aimed)
 *   Right stick button  nothing (no turret to re-zero)
 *   Gamepad 2 bumpers   aim 0.5 degrees left / right
 */
public abstract class BaseTeleOp extends OpMode {

    private static final double PRECISION_SCALE = 0.35;   // drive speed while the left stick button is held
    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;
    private static final int RUMBLE_MS = 150;
    private static final int AT_SPEED_RUMBLE_MS = 300;
    private static final double AT_SPEED_RUMBLE_COOLDOWN_SEC = 1.0;
    /**
     * When shooting stops (trigger released, or the shot can't go in) the intake stops first
     * and the blocker closes this much later, so it never shuts on a ball.
     */
    private static final double BLOCKER_CLOSE_DELAY_SEC = 0.25;
    /** Hold the right stick button this long to re-zero the turret (prevents accidental clicks). */
    private static final double REZERO_HOLD_SEC = 1.0;

    // Turn on once Foresight is tuned, otherwise holding can jitter
    private static final boolean START_AUTO_HOLD = false;

    private List<LynxModule> hubs;
    private Follower follower;
    private Intake intake;
    private Turret turret;           // null in the no-turret versions
    private TurretLock turretLock;   // only in the no-turret versions
    private Flywheel flywheel;
    private Blocker blocker;
    private Flower flower;
    private ShotCalculator shotCalculator;
    // The same screen info as Simple TeleOp
    private PowerMonitor power;                 // where the battery's power goes (bottom of the screen)
    private VoltageSensor battery;
    private double minVolts = Double.NaN;       // lowest battery voltage seen this run (brownout check)
    private int flywheelFaults = 0;             // how many times the flywheel shut itself off this run
    private int yPresses = 0;                   // Y presses seen (for checking the controller)

    /** D-pad up / down change the shoot speed by this much (ticks/s), the same as Simple TeleOp. */
    private static final double TICKS_STEP = 50.0;
    private double ticksTrim = 0.0;
    private double shotAngleDeg = Double.NaN;   // AngleTable: robot right of straight = +
    private boolean saveRow = false;   // Distance Table Tuner: X was pressed

    private boolean autoHold = START_AUTO_HOLD;
    private double driverForward = 0.0;
    private boolean turretWasZeroedHere = false;

    private boolean wasAtSpeed = false;
    private final ElapsedTime sinceAtSpeedRumble = new ElapsedTime();

    private boolean wasShooting = false;
    private boolean wasFlywheelFault = false;

    /**
     * The robot only switches which CELL it aims at once it is this far past the middle of our
     * HIVE, so the turret doesn't flick back and forth while driving along the middle.
     */
    public static double SIDE_SWITCH_IN = 3.0;
    private FieldConstants.End aimEnd = null;   // the CELL being aimed at; set from the first pose
    private final ElapsedTime sinceShootReleased = new ElapsedTime();
    private boolean wasHeld = false;
    private boolean feeding = false;
    private final ElapsedTime sinceHeld = new ElapsedTime();

    private final ElapsedTime rezeroHeld = new ElapsedTime();
    private boolean rezeroDone = false;

    // No-turret versions: the robot turns to aim
    private boolean autoAim = true;
    private double aimTrimDeg = 0.0;
    private double aimErrorDeg = Double.NaN;
    private boolean aimingNow = false;

    /** true = field-centric driving, false = robot-centric. */
    protected abstract boolean fieldCentric();

    /** Which alliance this OpMode plays for: sets the goal and the start spot. */
    protected abstract FieldConstants.Alliance alliance();

    /**
     * true = no turret: the servos hold the turret still (straight, out the right side) and the robot
     * turns to aim. For driving without the turret encoder. The turret TeleOps leave this false.
     */
    protected boolean fixedShooter() {
        return false;
    }

    /**
     * true = SIMPLE SHOOT, no auto-aim and no shot table: hold the right trigger and the flywheel
     * ramps to Flywheel.SIMPLE_SHOOT_RPM, then it feeds whenever the wheel is at that speed. The
     * turret is left still (or, with fixedShooter(), the robot is not turned to aim), and the
     * driver aims by driving. Only the "(simple shoot)" TeleOps turn this on.
     */
    protected boolean simpleShoot() {
        return false;
    }

    /** true = Distance Table Tuner: X saves a table row (instead of auto-hold). */
    protected boolean tableTuner() {
        return false;
    }

    /**
     * true = the turret TeleOps pick the flywheel speed from DistanceTable (measured Dec 24 2026),
     * plus the D-pad. false = one fixed speed, Flywheel.FIXED_TICKS_PER_SEC. The Distance Table
     * Tuner always uses the table.
     */
    public static boolean USE_DISTANCE_TABLE = true;

    /** false = the D-pad left/right and operator bumpers don't trim the turret in TeleOp (tuner still can). */
    public static boolean TURRET_TRIM_BUTTONS = false;

    /** The turret TeleOps set the flywheel speed here (D-pad = ticks/s on top). */
    private boolean distanceSpeed() {
        return !fixedShooter() && !simpleShoot();
    }

    /** The D-pad changes the speed in ticks/s (every TeleOp while bang-bang, like Simple TeleOp). */
    private boolean ticksSpeed() {
        return distanceSpeed() || Flywheel.CONTROL == Flywheel.Control.BANG_BANG;
    }

    /** Right bumper: shoot (the same button as Simple TeleOp). */
    private boolean shootHeld() {
        return gamepad1.right_bumper;
    }

    /** Left bumper (L1): spin up only, blocker shut, no feeding. */
    private boolean rampHeld() {
        return gamepad1.left_bumper && !shootHeld();
    }

    /** Flywheel speed before the D-pad: DistanceTable, or the fixed speed while the table is off. */
    private double baseTicks(double distanceIn) {
        return USE_DISTANCE_TABLE || tableTuner() ? DistanceTable.ticksFor(distanceIn) : Flywheel.FIXED_TICKS_PER_SEC;
    }

    @Override
    public void init() {
        // Read every sensor on a hub in one go per loop (cache cleared at the top of init_loop() and loop()).
        // MANUAL, not AUTO: AUTO re-reads the hub whenever a value is read twice.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        blocker = new Blocker(hardwareMap);
        flower = new Flower(hardwareMap);
        shotCalculator = new ShotCalculator();   // reads the generated ShotTable, no physics
        power = new PowerMonitor(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;

        if (fixedShooter()) {
            turretLock = new TurretLock(hardwareMap);   // never touches the turret encoder
        } else {
            turretWasZeroedHere = !OpModeStorage.turretHomed;
            turret = new Turret(hardwareMap, turretWasZeroedHere);
            OpModeStorage.turretHomed = true;
        }
        OpModeStorage.alliance = alliance();
        // The starting pose is set in start()
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();   // fresh readings during INIT too (turret angle)
        telemetry.addData("Drive", fieldCentric() ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Alliance", OpModeStorage.alliance);
        telemetry.addData("Start pose", OpModeStorage.lastPose != null
                ? "from autonomous" : "alliance start spot (place the robot there!)");
        if (fixedShooter()) {
            telemetry.addData("Turret", "NO TURRET: held still, it must be STRAIGHT (out the right side)");
        } else {
            telemetry.addData("Turret", turretWasZeroedHere
                    ? "zeroed now: it must be STRAIGHT (out the right side)" : "kept zero from earlier OpMode");
            // The servos are off until Start, so the turret can be turned by hand to check the encoder:
            // left (counterclockwise) must make this go UP; the limits are -90 (clockwise) and +270.
            telemetry.addData("Turret encoder", turret.encoderLine());
        }
        telemetry.update();
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        blocker.start();
        flower.start();
        flywheel.setEnabled(true);   // on, but it only spins while shooting (no idle in TeleOp)
        power.reset();

        // Pose from autonomous if one just ran, otherwise the alliance's start spot
        Pose allianceStart = FieldConstants.startFor(OpModeStorage.alliance);
        follower.setPose(OpModeStorage.lastPose != null ? OpModeStorage.lastPose : allianceStart);
        // Used now. Cleared here, not in stop(), so stopping during INIT keeps auto's pose
        OpModeStorage.lastPose = null;
        follower.update();
        // Field-centric "forward" = away from this alliance's drivers
        driverForward = FieldConstants.forwardFor(OpModeStorage.alliance);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        handleButtons();

        // Always our own alliance's goal, wherever the robot is on the field: the CELL on the
        // side of our HIVE the robot is on. The shot calculator gives the flywheel speed and
        // where to aim (leading the goal when moving).
        Pose goal = FieldConstants.mouthFor(OpModeStorage.alliance, aimEndFor(follower.pose()));
        Pose pose;
        ShotCalculator.Solution shot;
        if (fixedShooter()) {
            // The robot itself aims, so the aim must be known before driving: work it out
            // from the pose of the last update, then drive, then update.
            pose = follower.pose();
            shot = shotCalculator.solve(pose, goal);
            aimErrorDeg = HeadingAim.errorDeg(pose, shot.aimPoint, aimTrimDeg);
            boolean shooting = shootHeld();
            aimingNow = !simpleShoot() && shooting && autoAim && !Double.isNaN(aimErrorDeg);
            drive(aimingNow
                    ? HeadingAim.turnPower(aimErrorDeg, Math.toDegrees(follower.velocity().omega),
                            shot.aimRateDegPerSec)
                    : Double.NaN);
            follower.update();
            turretLock.update();
            pose = follower.pose();
        } else {
            drive(Double.NaN);
            follower.update();
            pose = follower.pose();
            shot = shotCalculator.solve(pose, goal);
            shotAngleDeg = AngleTable.shotAngleDeg(pose, goal);
            turret.setAngleAim(AngleTable.aimFor(shotAngleDeg));   // extra aim from the side (AngleTable)
            if (simpleShoot() || gamepad1.right_stick_button) turret.stop();   // no auto-aim, or limp to re-zero by hand
            else turret.update(pose, follower.velocity().omega, shot.aimPoint, shot.aimRateDegPerSec);
        }
        if (saveRow && Double.isFinite(shot.distanceIn)) {
            DistanceTable.save(shot.distanceIn, DistanceTable.ticksFor(shot.distanceIn) + ticksTrim);
            ticksTrim = 0.0;
            if (!fixedShooter() && turret.trim() != 0.0 && Double.isFinite(shotAngleDeg)) {
                // the D-pad left/right aim at this angle goes into the angle table
                AngleTable.save(shotAngleDeg, AngleTable.aimFor(shotAngleDeg) + turret.trim());
                turret.clearTrim();
            }
        }
        saveRow = false;
        if (distanceSpeed() && Double.isFinite(shot.distanceIn)) {
            flywheel.setBangTarget(baseTicks(shot.distanceIn) + ticksTrim);
        } else if (!distanceSpeed() && ticksSpeed()) {
            flywheel.setBangTarget(Flywheel.FIXED_TICKS_PER_SEC + ticksTrim);   // no-turret / simple shoot
        }
        runShooterAndIntake(shot);
        rumbleWhenReady(shot);

        if (tableTuner()) addTunerTelemetry(shot); else addTelemetry(pose, shot);
    }

    private void handleButtons() {
        // Drive
        if (gamepad1.xWasPressed()) {
            if (tableTuner()) saveRow = true; else autoHold = !autoHold;
            gamepad1.rumble(RUMBLE_MS);
        }
        // Both are read every loop so one press can't count twice (they're the same button
        // on a PS controller: "options" is the PS name for "start")
        boolean optionsPressed = gamepad1.optionsWasPressed();
        boolean startPressed = gamepad1.startWasPressed();
        if (optionsPressed || startPressed) {
            resetHeading();
            gamepad1.rumble(RUMBLE_MS);
        }

        // Flywheel. A: full restart (motor port on, encoder zeroed, fault cleared), like Simple TeleOp
        if (gamepad1.aWasPressed()) { flywheel.reset(); gamepad1.rumble(RUMBLE_MS); }
        if (gamepad1.dpadUpWasPressed()) {
            if (ticksSpeed()) ticksTrim += TICKS_STEP; else flywheel.increaseRpm();
        }
        if (gamepad1.dpadDownWasPressed()) {
            if (ticksSpeed()) ticksTrim -= TICKS_STEP; else flywheel.decreaseRpm();
        }
        if (gamepad1.bWasPressed()) { flywheel.resetRpmOffset(); ticksTrim = 0.0; }

        // Flower mech: Y, like Simple TeleOp
        if (gamepad1.yWasPressed()) { flower.toggle(); yPresses++; }

        // Back (Share on a PS controller): both read every loop so one press can't count twice
        boolean backPressed = gamepad1.backWasPressed();
        boolean sharePressed = gamepad1.shareWasPressed();
        boolean back = backPressed || sharePressed;

        if (fixedShooter()) {
            // No turret: Back = auto-aim on/off, D-pad and operator bumpers trim the robot's aim
            if (back) { autoAim = !autoAim; gamepad1.rumble(RUMBLE_MS); }
            if (gamepad1.dpadLeftWasPressed()) aimTrimDeg += HeadingAim.TRIM_STEP_DEG;
            if (gamepad1.dpadRightWasPressed()) aimTrimDeg -= HeadingAim.TRIM_STEP_DEG;
            if (gamepad2.leftBumperWasPressed()) aimTrimDeg += HeadingAim.FINE_TRIM_STEP_DEG;
            if (gamepad2.rightBumperWasPressed()) aimTrimDeg -= HeadingAim.FINE_TRIM_STEP_DEG;
            return;
        }

        // Turret
        if (back) { turret.clearFault(); gamepad1.rumble(RUMBLE_MS); }
        // Re-zero: hold the right stick button = turret servos off (limp), push it straight out the
        // right side by hand, let go = zeroed there. Held under REZERO_HOLD_SEC = nothing happens.
        if (gamepad1.right_stick_button) {
            if (!rezeroDone && rezeroHeld.seconds() >= REZERO_HOLD_SEC) {
                rezeroDone = true;            // held long enough: zero when it's let go
                gamepad1.rumble(200);
            }
        } else {
            if (rezeroDone) {
                turret.zero();
                for (LynxModule hub : hubs) hub.clearBulkCache();   // read the count fresh next loop
                gamepad1.rumble(400);
            }
            rezeroHeld.reset();
            rezeroDone = false;
        }
        // Turret aim: driver's D-pad moves it in big steps, operator's bumpers in small ones.
        // Off in match TeleOps (team: a stray press left a 5 degree trim that messed up shots);
        // the Distance Table Tuner still has it. Trim always starts at 0.
        if (!TURRET_TRIM_BUTTONS && !tableTuner()) return;
        if (gamepad1.dpadLeftWasPressed()) turret.adjustTrim(Turret.TRIM_STEP_DEG);
        if (gamepad1.dpadRightWasPressed()) turret.adjustTrim(-Turret.TRIM_STEP_DEG);
        if (gamepad2.leftBumperWasPressed()) turret.adjustTrim(Turret.FINE_TRIM_STEP_DEG);
        if (gamepad2.rightBumperWasPressed()) turret.adjustTrim(-Turret.FINE_TRIM_STEP_DEG);
    }

    /**
     * The robot's front points straight down the field (away from our drivers) right now:
     * set the heading to that, keep x / y. The goal tracking and field-centric drive both use it.
     */
    private void resetHeading() {
        double downField = FieldConstants.forwardFor(OpModeStorage.alliance);
        Pose now = follower.pose();
        Pose fixed = new Pose(now.x(), now.y(), downField);
        follower.setPose(fixed);
        // Auto-hold keeps the pose it saved. Save the new one, or it would turn back to the old heading
        if (follower.holding()) follower.hold(fixed);
        driverForward = downField;
        // The turret pivot sits in front of the robot's centre, so a new heading moves it on paper:
        // don't read that as the robot moving
        shotCalculator.reset();
    }

    /** @param aimTurn turn power from auto-aim (replaces the right stick), or NaN for none */
    private void drive(double aimTurn) {
        double scale = gamepad1.left_stick_button ? PRECISION_SCALE : 1.0;
        boolean aiming = !Double.isNaN(aimTurn);

        // Pedro: +strafe = left, +turn = counterclockwise, so the strafe axis is negated.
        // The turn axis is NOT negated: the team found the turning flipped (right stick right
        // must turn the robot clockwise), so it was flipped back. Check it on the robot.
        double forward = deadzone(-gamepad1.left_stick_y) * scale;
        double strafe = deadzone(-gamepad1.left_stick_x) * scale;
        double turn = aiming ? aimTurn : deadzone(-gamepad1.right_stick_x) * scale * TURN_SCALE;

        DrivePowers powers = fieldCentric()
                ? ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading() - driverForward)
                : new DrivePowers(forward, strafe, turn);

        if (autoHold && !aiming) {   // holding would fight the auto-aim turn
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
    }

    /** The end of our HIVE on the side the robot is on (along the HIVE's beam: field y). */
    private FieldConstants.End aimEndFor(Pose robot) {
        double fromMiddle = robot.y() - FieldConstants.hiveFor(OpModeStorage.alliance).y();
        if (aimEnd == null) aimEnd = fromMiddle >= 0 ? FieldConstants.End.HIGH_Y : FieldConstants.End.LOW_Y;
        else if (fromMiddle > SIDE_SWITCH_IN) aimEnd = FieldConstants.End.HIGH_Y;
        else if (fromMiddle < -SIDE_SWITCH_IN) aimEnd = FieldConstants.End.LOW_Y;
        return aimEnd;
    }

    private void runShooterAndIntake(ShotCalculator.Solution shot) {
        boolean shooting = shootHeld();
        boolean ramping = rampHeld();
        // A fresh press of shoot also retries after an encoder fault, so the driver doesn't
        // have to know about A. The fault trips again within 2 s if the encoder still reads nothing.
        if (shooting && !wasShooting) flywheel.clearFault();
        if (shooting || ramping) flywheel.setEnabled(true);

        // Shooting or ramping up (and until the blocker has closed behind the last ball): the shot's
        // speed. Otherwise no idle (the team asked): the flywheel coasts to a stop, saving battery
        if (shooting || ramping || blocker.isOpen()) flywheel.update(simpleShoot() ? Flywheel.SIMPLE_SHOOT_RPM : shot.rpm);
        else flywheel.update(0.0);
        // Tell the driver straight away when the flywheel shuts itself off
        if (flywheel.encoderFault() && !wasFlywheelFault) { gamepad1.rumbleBlips(3); flywheelFaults++; }
        wasFlywheelFault = flywheel.encoderFault();

        // Only feed when the shot can actually go in from here: a possible shot, the wheel's
        // real speed inside the band that scores, and the turret on target
        boolean ready = shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm) && aimed();
        // Hold fire: no possible shot, or the wheel left the scoring band
        boolean hold = !shot.valid || flywheel.outsideWindow(shot.minRpm, shot.maxRpm);
        if (simpleShoot()) {
            // Only the wheel speed matters, one ball at a time (Flywheel.FEED_STOP_DROP_RPM)
            ready = flywheel.inWindow(Double.NaN, Double.NaN);
            hold = flywheel.outsideWindow(Double.NaN, Double.NaN);
        }
        // Start feeding once ready; keep feeding until the speed actually leaves the band
        feeding = shooting && (ready || (feeding && !hold && (simpleShoot() || aimed())));

        if (!shooting && wasShooting) sinceShootReleased.reset();
        wasShooting = shooting;
        if (hold && !wasHeld) sinceHeld.reset();
        wasHeld = hold;

        if (shooting) {
            if (hold) {
                // The ball wouldn't go in (e.g. the wheel dropped after a shot, or the robot is
                // too close): stop feeding right away, then close the blocker once any ball in
                // the gap has cleared. It opens again as soon as the shot is good.
                intake.stop();
                // A short wait for the wheel between balls keeps the blocker open (one ball at a time)
                boolean speedDipOnly = shot.valid || simpleShoot();
                if (blocker.isOpen() && !speedDipOnly && sinceHeld.seconds() >= BLOCKER_CLOSE_DELAY_SEC) {
                    blocker.close();
                }
            } else {
                if (feeding) blocker.open();
                if (feeding && blocker.fullyOpen()) intake.feed();
                else intake.stop();
            }
        } else if (blocker.isOpen()) {
            // Just let go of shoot: stop pushing first, close once the last ball is clear
            intake.stop();
            if (sinceShootReleased.seconds() >= BLOCKER_CLOSE_DELAY_SEC) blocker.close();
        } else {
            if (gamepad1.right_trigger > TRIGGER_PRESSED) intake.intake();
            else if (gamepad1.left_trigger > TRIGGER_PRESSED) intake.outtake();
            else intake.stop();
        }
    }

    /** Turret on target, or in the no-turret versions, the robot turned to the aim. */
    private boolean aimed() {
        return fixedShooter() ? HeadingAim.onTarget(aimErrorDeg) : turret.onTarget();
    }

    /** Rumble once each time the flywheel gets inside the band that scores while shoot or ramp is held. */
    private void rumbleWhenReady(ShotCalculator.Solution shot) {
        boolean shooting = shootHeld() || rampHeld();
        boolean atSpeed = shooting && (simpleShoot() ? flywheel.atSpeed()
                : shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm));
        if (atSpeed && !wasAtSpeed && sinceAtSpeedRumble.seconds() > AT_SPEED_RUMBLE_COOLDOWN_SEC) {
            gamepad1.rumble(AT_SPEED_RUMBLE_MS);
            sinceAtSpeedRumble.reset();
        }
        wasAtSpeed = atSpeed;
    }

    /** A short screen for the Distance Table Tuner, so the table fits. */
    private void addTunerTelemetry(ShotCalculator.Solution shot) {
        if (turret.fault() != null) telemetry.addLine("!! TURRET STOPPED: " + turret.fault());
        if (flywheel.encoderFault()) telemetry.addLine("!! ENCODER LOST: press A to retry. " + flywheel.faultReason());
        telemetry.addData("Distance", "%.0f in", shot.distanceIn);
        telemetry.addData("Speed", "%.0f ticks/s (table %+.0f)  actual %.0f",
                DistanceTable.ticksFor(shot.distanceIn) + ticksTrim, ticksTrim,
                flywheel.currentTicksPerSec());
        telemetry.addData("Turret", turret.onTarget() ? "ON TARGET" : "aiming");
        telemetry.addData("Shot angle", "%+.0f°  aim %+.1f° (table %+.1f, D-pad %+.0f)",
                shotAngleDeg, turret.angleAim() + turret.trim(), turret.angleAim(), turret.trim());
        if (!shot.valid) telemetry.addData("Won't feed", shot.problem);
        telemetry.addLine();
        telemetry.addLine("D-pad up/down: speed   left/right: aim   X: save   B: undo speed");
        telemetry.addData("DISTANCE_IN", DistanceTable.list(DistanceTable.DISTANCE_IN));
        telemetry.addData("TICKS_PER_SEC", DistanceTable.list(DistanceTable.TICKS_PER_SEC));
        telemetry.addData("ANGLE_DEG", AngleTable.list(AngleTable.ANGLE_DEG));
        telemetry.addData("AIM_DEG", AngleTable.list(AngleTable.AIM_DEG));
        telemetry.update();
    }

    private void addTelemetry(Pose pose, ShotCalculator.Solution shot) {
        if (turret != null && turret.fault() != null) {
            telemetry.addLine("!! TURRET STOPPED: " + turret.fault());
        }
        if (turret != null && !fixedShooter() && gamepad1.right_stick_button) {
            telemetry.addLine(rezeroDone
                    ? ">> Turret limp. Push it straight out the RIGHT side, then let go to re-zero"
                    : ">> Turret limp. Keep holding 1 s to re-zero (let go now = cancel)");
        }
        if (turret != null && turret.isOutsideLimits()) {
            telemetry.addLine("Turret is past a limit: driving back inside");
        }
        if (turret != null && !fixedShooter()) {
            // So the team can tell us how slow the turret really is, and which numbers it runs
            telemetry.addData("Turret aim time", "last %s from %.0f°%s  nudges %d  rests %d",
                    Double.isNaN(turret.lastAimSec()) ? "-" : String.format(java.util.Locale.US, "%.2f s", turret.lastAimSec()),
                    turret.lastAimFromDeg(),
                    Double.isNaN(turret.aimingForSec()) ? "" : String.format(java.util.Locale.US, " (aiming %.1f s)", turret.aimingForSec()),
                    turret.nudgeCount(), turret.restCount());
            telemetry.addData("Turret settings", "%s  gain %.1f  max %.0f°/s",
                    Turret.tuningNote(), Turret.AIM_GAIN, Turret.AIM_MAX_SPEED);
        }
        if (turret != null && turret.restCount() > 0) {
            telemetry.addData("Turret stall rests", "%d%s (servos pushed but it didn't move)",
                    turret.restCount(), turret.isResting() ? ", resting now" : "");
        }
        if (flywheel.encoderFault()) {
            telemetry.addLine("!! FLYWHEEL OFF: encoder read ~0 RPM or backwards. Check the encoder cable "
                    + "(Expansion Hub encoder port 2). Press shoot again or A to retry");
            telemetry.addData("Fault was", flywheel.faultReason());
        }
        telemetry.addData("Drive", "%s, auto-hold %s",
                fieldCentric() ? "FIELD-centric" : "robot-centric", autoHold ? "ON" : "off");
        telemetry.addData("Alliance", OpModeStorage.alliance);
        telemetry.addLine();
        boolean shootHeld = shootHeld() || rampHeld();
        telemetry.addData("Flywheel", "%s%s  adjust %+.0f  target %.0f / actual %.0f RPM  (%.0f ticks/s)  power %.0f%%%s",
                flywheel.enabled() ? "ON" : "off", flywheel.enabled() && !shootHeld ? " (idle)" : "",
                flywheel.rpmOffset(), flywheel.targetRpm(), flywheel.currentRpm(),
                flywheel.currentTicksPerSec(), flywheel.power() * 100.0,
                shootHeld && (simpleShoot() ? flywheel.atSpeed()
                        : shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm))
                        ? "  AT SPEED" : "");
        if (simpleShoot()) telemetry.addLine("SIMPLE SHOOT: no auto-aim, fixed speed. Aim by driving.");
        if (fixedShooter()) {
            telemetry.addData("Aim", "NO TURRET  auto-aim %s%s  off by %.1f°  trim %+.1f°%s",
                    autoAim ? "ON" : "off", aimingNow ? " (turning)" : "", aimErrorDeg, aimTrimDeg,
                    HeadingAim.onTarget(aimErrorDeg) ? "  ON TARGET" : "");
            telemetry.addData("Turn rate", "%.0f°/s", Math.toDegrees(follower.velocity().omega));
        } else {
            telemetry.addData("Turret", "angle %.1f / target %.1f  trim %.0f  shot angle %+.0f° (table %+.1f°)%s",
                    turret.angle(), turret.targetAngle(), turret.trim(), shotAngleDeg, turret.angleAim(),
                    (turret.onTarget() ? "  ON TARGET"
                            : (!turret.goalInRange() ? "  GOAL OUT OF RANGE" : ""))
                            + (turret.quiet() ? "  (quiet)" : ""));
        }
        telemetry.addData("Aiming at", "%s HIVE, %s cell (the half the robot is in)",
                OpModeStorage.alliance,
                aimEnd == FieldConstants.End.HIGH_Y ? "SCORING TABLE side" : "AUDIENCE side");
        telemetry.addData("Intake", intake.state());
        if (distanceSpeed()) {
            telemetry.addData("Flywheel speed", "%.0f in: %.0f ticks/s (%s %.0f %+.0f)",
                    shot.distanceIn, baseTicks(shot.distanceIn) + ticksTrim,
                    USE_DISTANCE_TABLE ? "table" : "fixed", baseTicks(shot.distanceIn), ticksTrim);
        } else if (ticksSpeed()) {
            telemetry.addData("Flywheel speed", "%.0f ticks/s (fixed %.0f %+.0f)",
                    Flywheel.FIXED_TICKS_PER_SEC + ticksTrim, Flywheel.FIXED_TICKS_PER_SEC, ticksTrim);
        }
        telemetry.addData("Ball speeds (rpm)", flywheel.shotLog());
        if (rampHeld()) telemetry.addLine("RAMPING (L1): spinning up, blocker shut");
        if (shot.valid) {
            telemetry.addData("Shot", "%.0f in  %.0f rpm (scores %.0f-%.0f)  lead %+.1f°  robot %.0f in/s",
                    shot.distanceIn, shot.rpm + flywheel.rpmOffset(), shot.minRpm + flywheel.rpmOffset(),
                    shot.maxRpm + flywheel.rpmOffset(), shot.leadDeg, shot.robotSpeedInPerSec());
        } else {
            telemetry.addData("Shot", "NO SHOT: %s (%.0f in)", shot.problem, shot.distanceIn);
        }
        telemetry.addLine();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        addSimpleTeleOpInfo();
        telemetry.update();
    }

    /** The same lines as Simple TeleOp shows: battery, flywheel stops and current, servos, power use. */
    private void addSimpleTeleOpInfo() {
        double volts = battery == null ? Double.NaN : battery.getVoltage();
        if (!Double.isNaN(volts) && (Double.isNaN(minVolts) || volts < minVolts)) minVolts = volts;
        telemetry.addData("Battery", "%.1f V (lowest this run %.1f V)", volts, minVolts);
        telemetry.addData("Flywheel stops", "%d  (last: %s)", flywheelFaults,
                flywheel.faultReason().isEmpty() ? "none" : flywheel.faultReason());
        telemetry.addData("Flywheel power / current", "%.2f / %.1f A", flywheel.power(), flywheel.currentAmps());
        telemetry.addData("Blocker / flower", String.format(Locale.US, "%s (%.3f) / %s (%.3f)",
                blocker.isOpen() ? "OPEN" : "closed", blocker.isOpen() ? Blocker.OPEN_POS : Blocker.CLOSED_POS,
                flower.atPositionB() ? "DOWN" : "up", flower.atPositionB() ? Flower.POSITION_B : Flower.POSITION_A));
        telemetry.addData("Y button / Y presses", "%s / %d", gamepad1.y ? "HELD" : "not pressed", yPresses);
        power.update();
        power.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (turretLock != null) turretLock.hold();
        intake.stop();
        flywheel.stop();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
