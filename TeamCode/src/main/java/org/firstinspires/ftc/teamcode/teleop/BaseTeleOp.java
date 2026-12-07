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
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;

/**
 * Shared one-driver TeleOp. FieldCentricTeleOp and RobotCentricTeleOp only pick the
 * drive style; everything else is identical.
 *
 * During INIT:   X = Blue alliance, B = Red alliance
 *
 * Gamepad 1
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake (hold)
 *   Left bumper         outtake (hold)
 *   Right bumper        precision driving (hold to slow down)
 *   Right trigger       SHOOT (hold): spins up the flywheel, opens the blocker and
 *                       feeds whenever the flywheel is at speed and the turret is on the goal
 *   A                   flywheel on/off
 *   B                   flywheel speed from distance to goal
 *   D-pad up / down     flywheel FAR / CLOSE preset
 *   Y                   clear a turret fault
 *   D-pad left / right  nudge the aim 2 degrees left / right
 *   Left stick button   flower mech: switch position
 *   Right stick button  HOLD 1 s: re-zero turret (turret must be pointing forward)
 *   X                   auto-hold on/off
 *   Start               field-centric only: "forward" = the way the robot faces now
 *
 * The turret always tracks YOUR alliance's goal (picked in INIT), from anywhere on the field.
 * The controller rumbles when the flywheel reaches its target speed.
 */
public abstract class BaseTeleOp extends OpMode {

    private static final double PRECISION_SCALE = 0.35;   // drive speed while right bumper is held
    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;
    private static final int RUMBLE_MS = 150;
    private static final int AT_SPEED_RUMBLE_MS = 300;
    private static final double AT_SPEED_RUMBLE_COOLDOWN_SEC = 1.0;
    /** After letting go of shoot, the intake stops first and the blocker closes this much later. */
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

    private boolean autoHold = START_AUTO_HOLD;
    private double driverForward = 0.0;
    private boolean turretWasZeroedHere = false;

    private boolean wasAtSpeed = false;
    private final ElapsedTime sinceAtSpeedRumble = new ElapsedTime();

    private boolean wasShooting = false;
    private final ElapsedTime sinceShootReleased = new ElapsedTime();

    private final ElapsedTime rezeroHeld = new ElapsedTime();
    private boolean rezeroDone = false;

    /** true = field-centric driving, false = robot-centric. */
    protected abstract boolean fieldCentric();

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

        turretWasZeroedHere = !OpModeStorage.turretHomed;
        turret = new Turret(hardwareMap, turretWasZeroedHere);
        OpModeStorage.turretHomed = true;
        // The starting pose is set in start(), once the alliance has been picked
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) OpModeStorage.alliance = FieldConstants.Alliance.BLUE;
        if (gamepad1.bWasPressed()) OpModeStorage.alliance = FieldConstants.Alliance.RED;

        telemetry.addData("Drive", fieldCentric() ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Alliance", OpModeStorage.alliance + "   (X = Blue, B = Red)");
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

        // Always our own alliance's goal, wherever the robot is on the field
        Pose goal = FieldConstants.goalFor(OpModeStorage.alliance);
        double distance = Turret.distanceToGoal(pose, goal);

        turret.update(pose, follower.velocity().omega, goal);
        runShooterAndIntake(distance);
        rumbleWhenAtSpeed();

        addTelemetry(pose, distance);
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
        if (gamepad1.bWasPressed()) flywheel.setMode(Flywheel.Mode.DISTANCE);
        if (gamepad1.dpadUpWasPressed()) flywheel.setMode(Flywheel.Mode.FAR);
        if (gamepad1.dpadDownWasPressed()) flywheel.setMode(Flywheel.Mode.CLOSE);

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
        if (gamepad1.dpadLeftWasPressed()) turret.trimLeft();
        if (gamepad1.dpadRightWasPressed()) turret.trimRight();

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

    private void runShooterAndIntake(double distance) {
        boolean shooting = gamepad1.right_trigger > TRIGGER_PRESSED;
        if (shooting) flywheel.setEnabled(true);

        flywheel.update(distance);

        boolean ready = flywheel.atSpeed() && turret.onTarget();

        if (!shooting && wasShooting) sinceShootReleased.reset();
        wasShooting = shooting;

        if (shooting) {
            // Open once ready, then stay open for the rest of this trigger press so
            // the blocker never snaps shut on a ball if the speed dips between shots
            if (ready) blocker.open();
            if (ready && blocker.fullyOpen()) intake.feed();
            else intake.stop();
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

    /** Rumble once each time the flywheel gets up to speed. */
    private void rumbleWhenAtSpeed() {
        boolean atSpeed = flywheel.atSpeed();
        if (atSpeed && !wasAtSpeed && sinceAtSpeedRumble.seconds() > AT_SPEED_RUMBLE_COOLDOWN_SEC) {
            gamepad1.rumble(AT_SPEED_RUMBLE_MS);
            sinceAtSpeedRumble.reset();
        }
        wasAtSpeed = atSpeed;
    }

    private void addTelemetry(Pose pose, double distance) {
        if (turret.fault() != null) {
            telemetry.addLine("!! TURRET STOPPED: " + turret.fault());
        }
        if (flywheel.encoderFault()) {
            telemetry.addLine("!! FLYWHEEL OFF: encoder read ~0 RPM, check its cable (A to retry)");
        }
        telemetry.addData("Drive", "%s, auto-hold %s",
                fieldCentric() ? "FIELD-centric" : "robot-centric", autoHold ? "ON" : "off");
        telemetry.addData("Alliance", OpModeStorage.alliance);
        telemetry.addLine();
        telemetry.addData("Flywheel", "%s  %s  target %.0f / actual %.0f RPM%s",
                flywheel.enabled() ? "ON" : "off", flywheel.mode(),
                flywheel.targetRpm(), flywheel.currentRpm(), flywheel.atSpeed() ? "  READY" : "");
        telemetry.addData("Turret", "angle %.1f / target %.1f  trim %.0f%s",
                turret.angle(), turret.targetAngle(), turret.trim(),
                turret.onTarget() ? "  ON TARGET"
                        : (!turret.goalInRange() ? "  GOAL OUT OF RANGE" : ""));
        telemetry.addData("Aiming at", OpModeStorage.alliance + " goal");
        telemetry.addData("Intake", intake.state());
        telemetry.addData("Blocker", blocker.isOpen() ? "OPEN" : "closed");
        telemetry.addData("Flower", flower.atPositionB() ? "position B" : "position A");
        telemetry.addData("Goal distance (in)", "%.1f", distance);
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
