package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooting.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;

/**
 * Shared TeleOp. The four Blue/Red, Field/Robot Centric TeleOps only pick the alliance and
 * the drive style; everything else is identical. The driver (gamepad 1) runs everything; the operator
 * (gamepad 2) can also adjust the turret aim.
 *
 * Gamepad 1
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake (hold)
 *   Left bumper         outtake (hold)
 *   Right bumper        precision driving (hold to slow down)
 *   Right trigger       SHOOT (hold): spins up the flywheel, opens the blocker and
 *                       feeds only when the shot can go in: the flywheel's actual speed is
 *                       inside the band that scores from here, and the turret is on target.
 *                       If the speed leaves that band (too slow after a shot, or too fast),
 *                       or the shot isn't possible (too close to the HIVE, too far, moving
 *                       in a way that can't score), feeding stops and the blocker closes.
 *   A                   flywheel on/off
 *   D-pad up / down     flywheel speed +/- 100 RPM (on top of the distance-based speed)
 *   B                   reset the flywheel speed adjustment to 0
 *   D-pad left / right  turret aim 5 degrees left / right (big steps)
 *   Y                   clear a turret fault
 *   Left stick button   flower mech: switch position
 *   Right stick button  HOLD 1 s: re-zero turret (turret must be pointing forward)
 *   X                   auto-hold on/off
 *   Start               field-centric only: "forward" = the way the robot faces now
 *
 * Gamepad 2 (operator)
 *   Left / right bumper turret aim 1 degree left / right (fine steps)
 *
 * The turret always tracks this OpMode's alliance goal, from anywhere on the field.
 * The controller rumbles when the flywheel gets inside the band that scores.
 */
public abstract class BaseTeleOp extends OpMode {

    private static final double PRECISION_SCALE = 0.35;   // drive speed while right bumper is held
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
    private Turret turret;
    private Flywheel flywheel;
    private Blocker blocker;
    private Flower flower;
    private ShotCalculator shotCalculator;

    private boolean autoHold = START_AUTO_HOLD;
    private double driverForward = 0.0;
    private boolean turretWasZeroedHere = false;

    private boolean wasAtSpeed = false;
    private final ElapsedTime sinceAtSpeedRumble = new ElapsedTime();

    private boolean wasShooting = false;
    private final ElapsedTime sinceShootReleased = new ElapsedTime();
    private boolean wasHeld = false;
    private boolean feeding = false;
    private final ElapsedTime sinceHeld = new ElapsedTime();

    private final ElapsedTime rezeroHeld = new ElapsedTime();
    private boolean rezeroDone = false;

    /** true = field-centric driving, false = robot-centric. */
    protected abstract boolean fieldCentric();

    /** Which alliance this OpMode plays for: sets the goal and the start spot. */
    protected abstract FieldConstants.Alliance alliance();

    @Override
    public void init() {
        // Read every sensor on a hub in one go per loop (cache cleared at the top of loop()).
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

        turretWasZeroedHere = !OpModeStorage.turretHomed;
        turret = new Turret(hardwareMap, turretWasZeroedHere);
        OpModeStorage.turretHomed = true;
        OpModeStorage.alliance = alliance();
        // The starting pose is set in start()
    }

    @Override
    public void init_loop() {
        telemetry.addData("Drive", fieldCentric() ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Alliance", OpModeStorage.alliance);
        telemetry.addData("Start pose", OpModeStorage.lastPose != null
                ? "from autonomous" : "alliance start spot (place the robot there!)");
        telemetry.addData("Turret", turretWasZeroedHere
                ? "zeroed now: it must be pointing FORWARD" : "kept zero from earlier OpMode");
        telemetry.update();
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        blocker.start();
        flower.start();

        // Pose from autonomous if one just ran, otherwise the alliance's start spot
        Pose allianceStart = FieldConstants.startFor(OpModeStorage.alliance);
        follower.setPose(OpModeStorage.lastPose != null ? OpModeStorage.lastPose : allianceStart);
        // Used now. Cleared here, not in stop(), so stopping during INIT keeps auto's pose
        OpModeStorage.lastPose = null;
        follower.update();
        // Field-centric "forward" = away from this alliance's drivers
        driverForward = allianceStart.heading();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        handleButtons();
        drive();

        follower.update();
        Pose pose = follower.pose();

        // Always our own alliance's goal, wherever the robot is on the field. The shot
        // calculator gives the flywheel speed and where to aim (leading the goal when moving).
        Pose goal = FieldConstants.goalFor(OpModeStorage.alliance);
        ShotCalculator.Solution shot = shotCalculator.solve(pose, goal);

        turret.update(pose, follower.velocity().omega, shot.aimPoint, shot.aimRateDegPerSec);
        runShooterAndIntake(shot);
        rumbleWhenReady(shot);

        addTelemetry(pose, shot);
    }

    private void handleButtons() {
        // Drive
        if (gamepad1.xWasPressed()) { autoHold = !autoHold; gamepad1.rumble(RUMBLE_MS); }
        if (gamepad1.startWasPressed() && fieldCentric()) {
            driverForward = follower.pose().heading();
            gamepad1.rumble(RUMBLE_MS);
        }

        // Flywheel
        if (gamepad1.aWasPressed()) flywheel.toggle();
        if (gamepad1.dpadUpWasPressed()) flywheel.increaseRpm();
        if (gamepad1.dpadDownWasPressed()) flywheel.decreaseRpm();
        if (gamepad1.bWasPressed()) flywheel.resetRpmOffset();

        // Turret
        if (gamepad1.yWasPressed()) { turret.clearFault(); gamepad1.rumble(RUMBLE_MS); }
        if (!gamepad1.right_stick_button) {
            rezeroHeld.reset();
            rezeroDone = false;
        } else if (!rezeroDone && rezeroHeld.seconds() >= REZERO_HOLD_SEC) {
            turret.zero();
            for (LynxModule hub : hubs) hub.clearBulkCache();   // drop the pre-reset count
            rezeroDone = true;
            gamepad1.rumble(400);
        }
        // Turret aim: driver's D-pad moves it in big steps, operator's bumpers in small ones
        if (gamepad1.dpadLeftWasPressed()) turret.adjustTrim(Turret.TRIM_STEP_DEG);
        if (gamepad1.dpadRightWasPressed()) turret.adjustTrim(-Turret.TRIM_STEP_DEG);
        if (gamepad2.leftBumperWasPressed()) turret.adjustTrim(Turret.FINE_TRIM_STEP_DEG);
        if (gamepad2.rightBumperWasPressed()) turret.adjustTrim(-Turret.FINE_TRIM_STEP_DEG);

        // Flower mech
        if (gamepad1.leftStickButtonWasPressed()) flower.toggle();
    }

    private void drive() {
        double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;

        // Pedro: +strafe = left, +turn = counterclockwise, so the X axes are negated
        double forward = deadzone(-gamepad1.left_stick_y) * scale;
        double strafe = deadzone(-gamepad1.left_stick_x) * scale;
        double turn = deadzone(-gamepad1.right_stick_x) * scale * TURN_SCALE;

        DrivePowers powers = fieldCentric()
                ? ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading() - driverForward)
                : new DrivePowers(forward, strafe, turn);

        if (autoHold) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
    }

    private void runShooterAndIntake(ShotCalculator.Solution shot) {
        boolean shooting = gamepad1.right_trigger > TRIGGER_PRESSED;
        if (shooting) flywheel.setEnabled(true);

        flywheel.update(shot.rpm);

        // Only feed when the shot can actually go in from here: a possible shot, the wheel's
        // real speed inside the band that scores, and the turret on target
        boolean ready = shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm) && turret.onTarget();
        // Hold fire: no possible shot, or the wheel left the scoring band
        boolean hold = !shot.valid || flywheel.outsideWindow(shot.minRpm, shot.maxRpm);
        // Start feeding once ready; keep feeding until the speed actually leaves the band
        feeding = shooting && (ready || (feeding && !hold && turret.onTarget()));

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
                if (blocker.isOpen() && sinceHeld.seconds() >= BLOCKER_CLOSE_DELAY_SEC) {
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
            if (gamepad1.left_trigger > TRIGGER_PRESSED) intake.intake();
            else if (gamepad1.left_bumper) intake.outtake();
            else intake.stop();
        }
    }

    /** Rumble once each time the flywheel gets inside the band that scores. */
    private void rumbleWhenReady(ShotCalculator.Solution shot) {
        boolean atSpeed = shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm);
        if (atSpeed && !wasAtSpeed && sinceAtSpeedRumble.seconds() > AT_SPEED_RUMBLE_COOLDOWN_SEC) {
            gamepad1.rumble(AT_SPEED_RUMBLE_MS);
            sinceAtSpeedRumble.reset();
        }
        wasAtSpeed = atSpeed;
    }

    private void addTelemetry(Pose pose, ShotCalculator.Solution shot) {
        if (turret.fault() != null) {
            telemetry.addLine("!! TURRET STOPPED: " + turret.fault());
        }
        if (flywheel.encoderFault()) {
            telemetry.addLine("!! FLYWHEEL OFF: encoder read ~0 RPM or backwards, check its cable and wiring (A to retry)");
        }
        telemetry.addData("Drive", "%s, auto-hold %s",
                fieldCentric() ? "FIELD-centric" : "robot-centric", autoHold ? "ON" : "off");
        telemetry.addData("Alliance", OpModeStorage.alliance);
        telemetry.addLine();
        telemetry.addData("Flywheel", "%s  adjust %+.0f  target %.0f / actual %.0f RPM  power %.0f%%%s",
                flywheel.enabled() ? "ON" : "off", flywheel.rpmOffset(),
                flywheel.targetRpm(), flywheel.currentRpm(), flywheel.power() * 100.0,
                shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm) ? "  IN SCORING BAND" : "");
        telemetry.addData("Turret", "angle %.1f / target %.1f  trim %.0f%s",
                turret.angle(), turret.targetAngle(), turret.trim(),
                turret.onTarget() ? "  ON TARGET"
                        : (!turret.goalInRange() ? "  GOAL OUT OF RANGE" : ""));
        telemetry.addData("Aiming at", OpModeStorage.alliance + " goal");
        telemetry.addData("Intake", intake.state());
        telemetry.addData("Blocker", blocker.isOpen() ? "OPEN" : "closed");
        telemetry.addData("Flower", flower.atPositionB() ? "position B" : "position A");
        if (shot.valid) {
            telemetry.addData("Shot", "%.0f in  %.0f rpm (scores %.0f-%.0f)  lead %+.1f°  robot %.0f in/s",
                    shot.distanceIn, flywheel.targetRpm(), shot.minRpm + flywheel.rpmOffset(),
                    shot.maxRpm + flywheel.rpmOffset(), shot.leadDeg, shot.robotSpeedInPerSec());
        } else {
            telemetry.addData("Shot", "NO SHOT: %s (%.0f in)", shot.problem, shot.distanceIn);
        }
        telemetry.addLine();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
        intake.stop();
        flywheel.stop();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
