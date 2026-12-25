package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.HeadingAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;

/**
 * Simple TeleOp with ODOMETRY AUTO-ALIGN. Robot-centric driving, the intake, the flower mech, the blocker
 * and the shooter, like Simple TeleOp, plus:
 *   - Hold B: the robot turns by itself so the SHOOTER SIDE points at the goal (your alliance's HIVE CELL),
 *     using the odometry position and heading. You can keep driving with the left stick. While it is
 *     aligning, the right stick turn is ignored and the shot only feeds once it is aimed (within
 *     HeadingAim.ON_TARGET_DEG). It picks the CELL on the robot's side of the HIVE, like the main TeleOps.
 *   - Press X: RESET THE POSITION. Push the robot into the bottom right corner of the field, square against
 *     both walls (see the corner numbers below), then press X: the odometry position and heading are set to
 *     the known corner pose. The controller buzzes. Do it whenever the robot has drifted.
 * It starts from the alliance's auto start spot (or where auto ended), like the main TeleOps. One file for
 * Blue and one for Red; only the HIVE it aims at differs.
 *
 * Needs HeadingAim's gains tuned on the robot (they are untuned placeholders), and the shooter side set in
 * HeadingAim.SHOOTER_FACING_DEG (-90 = out the right side).
 *
 * Controls (gamepad 1):
 *   Left stick          drive (up = robot's front), robot-centric
 *   Right stick X       turn (ignored while B aligns)
 *   B (hold)            AUTO-ALIGN: turn the shooter side toward the goal
 *   X                   RESET position and heading to the bottom right corner
 *   Right trigger       HOLD: intake on
 *   Left trigger        HOLD: intake reversed (outtake)
 *   Right bumper        SHOOT (hold): the flywheel spins up to the shoot speed (starts at 1000 ticks/s).
 *                       Once it is at speed the blocker opens and the intake feeds balls in. Let go: the
 *                       blocker closes and the flywheel switches off (no idle).
 *   Left bumper (L1)    HOLD: ramp the flywheel up to the shoot speed, gate shut, no feeding (so the shot is ready)
 *   D-pad up / down     shoot speed +50 / -50 ticks/s (shown on the Driver Station)
 *   A                   RESTART the flywheel after it shut itself off (encoder fault), no robot restart needed
 *   Y                   flower mech up / down
 *
 * The flower and blocker positions come from Flower.java and Blocker.java, the same as every
 * other TeleOp and auto: change them there.
 */
public abstract class SimpleAlignTeleOp extends OpMode {

    /** Which alliance's HIVE to aim at. */
    protected abstract FieldConstants.Alliance alliance();


    /**
     * TEMPORARY: this TeleOp has its own flywheel speeds, in ticks per second (28 ticks = 1 turn of the
     * motor). Every other TeleOp and auto keeps Flywheel.FIXED_TICKS_PER_SEC. To go back, delete these
     * and the lines that use them (savedFixedTps, in init, loop and stop).
     */
    /** Speed while shooting. The D-pad changes it while the TeleOp runs. */
    public static double SHOOT_TPS = 1000.0;
    /** How much one D-pad press changes the shoot speed, ticks per second. */
    public static double TPS_STEP = 50.0;
    private double shootTps = SHOOT_TPS;
    private double savedFixedTps;

    // ---- The bottom right corner reset. Field frame: audience at the bottom (low y), x 0 to 144, y 0 to 144 ----
    /** The robot's centre is this far from each wall when it sits square in the corner, inches. Measure it. */
    public static double CORNER_INSET_IN = 9.0;
    /** The heading the robot has in the corner, degrees (0 = facing right, 90 = facing up the field). */
    public static double CORNER_HEADING_DEG = 90.0;
    /** Switch the aim between the two CELLs only when the robot is this far from the HIVE's middle, inches. */
    public static double SIDE_SWITCH_IN = 3.0;

    private static final double MIN_TPS = 200.0, MAX_TPS = 2200.0;   // the D-pad keeps the shoot speed in here
    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;

    private Follower follower;
    private FieldConstants.End aimEnd = null;
    private double aimErrorDeg = Double.NaN;
    private Intake intake;
    private Flywheel flywheel;
    private Servo flower;
    private Servo blocker;
    private boolean flowerDown = false;
    private int yPresses = 0;                   // how many Y presses the code has seen (for checking the controller)
    private boolean blockerOpen = false;
    private boolean feeding = false;
    private boolean feedPaused = false;   // a ball just went: wait for the wheel (one ball at a time)
    /** The gate opens first. The intake / transfer starts feeding only this long after (seconds). */
    public static double GATE_OPEN_DELAY_SEC = 0.3;
    private boolean wasFeeding = false;
    private final ElapsedTime sinceFeedStart = new ElapsedTime();
    private final ElapsedTime sinceBlockerSend = new ElapsedTime();
    private VoltageSensor battery;
    private double minVolts = Double.NaN;       // lowest battery voltage seen this run (brownout check)
    private int flywheelFaults = 0;             // how many times the flywheel shut itself off this run
    private boolean wasFault = false;

    @Override
    public void init() {
        OpModeStorage.alliance = alliance();
        savedFixedTps = Flywheel.FIXED_TICKS_PER_SEC;
        Flywheel.openLoopOnFault = true;   // if the encoder drops out, keep shooting open loop instead of stopping
        // Flywheel.FIXED_TICKS_PER_SEC is set every loop; the old value is restored in stop()
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        // No position is sent here: servos must not move during INIT.
        flower = hardwareMap.get(Servo.class, Flower.HARDWARE_NAME);
        blocker = hardwareMap.get(Servo.class, Blocker.HARDWARE_NAME);
        telemetry.addLine("Simple Align TeleOp (" + alliance() + "): left stick drive, B hold = auto-align, X = corner reset, right stick turn, RT intake, LT outtake, RB shoot, "
                + "Y flower up/down, D-pad up/down shoot speed, A restart the flywheel.");
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        flower.setPosition(Flower.POSITION_A);   // up
        blocker.setPosition(Blocker.CLOSED_POS);
        flywheel.setEnabled(true);               // off until the shoot bumper is held
        // Where the odometry starts: where auto ended, else the alliance's start spot (the main TeleOps do the same)
        follower.setPose(OpModeStorage.lastPose != null ? OpModeStorage.lastPose
                : FieldConstants.startFor(alliance()));
        OpModeStorage.lastPose = null;
        follower.update();
    }

    @Override
    public void loop() {
        // Drive. Pedro: +strafe = left, +turn = counterclockwise, so the X axes are negated.
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(-gamepad1.left_stick_x);
        double turn = deadzone(-gamepad1.right_stick_x) * TURN_SCALE;   // Pedro: +turn = counterclockwise

        // X: the robot is square in the bottom right corner: tell the odometry where it is
        if (gamepad1.xWasPressed()) {
            follower.setPose(cornerPose());
            gamepad1.rumble(300);
        }

        // B (hold): auto-align. Aim at the CELL mouth of our HIVE on the robot's side, from the odometry pose
        Pose pose = follower.pose();
        Pose goal = FieldConstants.mouthFor(alliance(), aimEndFor(pose));
        aimErrorDeg = HeadingAim.errorDeg(pose, goal, 0.0);
        boolean aligning = gamepad1.b && !Double.isNaN(aimErrorDeg);
        if (aligning) {
            turn = HeadingAim.turnPower(aimErrorDeg, Math.toDegrees(follower.velocity().omega), 0.0);
        }
        follower.manual(new DrivePowers(forward, strafe, turn));
        follower.update();

        // A: the flywheel shuts itself off if its encoder reads about zero while it is driven (so it can't
        // run at full power forever). This brings it back, without restarting the robot.
        if (gamepad1.aWasPressed()) {
            flywheel.reset();   // like INIT: motor port on, encoder zeroed, fault cleared, enabled
        }

        // D-pad: change the shoot speed
        if (gamepad1.dpadUpWasPressed()) shootTps = Math.min(shootTps + TPS_STEP, MAX_TPS);
        if (gamepad1.dpadDownWasPressed()) shootTps = Math.max(shootTps - TPS_STEP, MIN_TPS);

        // Shooter: hold the right bumper. The flywheel spins up to the shoot speed; once it is at speed,
        // feed until the bumper is let go. Not shooting: the flywheel is off (no idle).
        // Left bumper (L1): RAMP UP only. The flywheel spins to the shoot speed with the gate shut, so the
        // shot is ready when the right bumper is pressed.
        boolean shooting = gamepad1.right_bumper;
        boolean ramping = gamepad1.left_bumper && !shooting;
        if (shooting || ramping) {
            Flywheel.FIXED_TICKS_PER_SEC = shootTps;
            flywheel.update(Flywheel.SIMPLE_SHOOT_RPM);   // bang-bang turns this into the fixed speed
            // While aligning, wait until the shooter is aimed too
            if (shooting && flywheel.atSpeed() && (!aligning || HeadingAim.onTarget(aimErrorDeg))) feeding = true;
            if (ramping) feeding = false;
        } else {
            flywheel.update(0.0);   // no idle: the flywheel coasts to a stop
            feeding = false;
        }

        // The gate opens the moment feeding starts, but the intake / transfer waits GATE_OPEN_DELAY_SEC
        if (feeding && !wasFeeding) sinceFeedStart.reset();
        wasFeeding = feeding;

        // Intake: hold the right trigger (or feeding a shot). Left trigger: outtake
        // One ball at a time: a ball slows the wheel, so pause the intake until it's back up to speed
        // (Flywheel.FEED_STOP_DROP_RPM / FEED_START_RPM). The team saw balls 2 to 4 fall short.
        if (!feeding) feedPaused = false;
        else if (feedPaused && flywheel.feedStart()) feedPaused = false;
        else if (!feedPaused && flywheel.feedStop()) feedPaused = true;
        if (feeding) {
            if (sinceFeedStart.seconds() >= GATE_OPEN_DELAY_SEC && !feedPaused) intake.feed();
            else intake.stop();   // gate still opening: don't push balls into it yet
        }
        else if (gamepad1.right_trigger > TRIGGER_PRESSED) intake.intake();
        else if (gamepad1.left_trigger > TRIGGER_PRESSED) intake.outtake();
        else intake.stop();

        // Blocker: open only while feeding a shot. The position is sent again every 0.25 s, so if the hub
        // ever resets or misses a command the servo still gets to the right place.
        boolean open = feeding;
        if (open != blockerOpen || sinceBlockerSend.seconds() > 0.25) {
            blockerOpen = open;
            blocker.setPosition(open ? Blocker.OPEN_POS : Blocker.CLOSED_POS);
            sinceBlockerSend.reset();
        }

        // Flower: Y flips it
        if (gamepad1.yWasPressed()) {
            yPresses++;
            flowerDown = !flowerDown;
            flower.setPosition(flowerDown ? Flower.POSITION_B : Flower.POSITION_A);
        }

        Pose now = follower.pose();
        telemetry.addData("Position", "x %.1f  y %.1f  heading %.0f deg   (X = reset to the corner)", now.x(), now.y(),
                Math.toDegrees(now.heading()));
        telemetry.addData("Align (hold B)", Double.isNaN(aimErrorDeg) ? "no goal" : String.format(Locale.US,
                "%s  error %.1f deg  %s", alliance(), aimErrorDeg, aligning ? (HeadingAim.onTarget(aimErrorDeg)
                        ? "ALIGNED" : "turning") : "off"));
        telemetry.addData("Intake", intake.state());
        telemetry.addData("Ball speeds (rpm)", flywheel.shotLog());
        telemetry.addData("Flywheel", "%.0f ticks/s (%.0f rpm), %s", flywheel.currentTicksPerSec(),
                flywheel.currentRpm(), feeding ? "FEEDING" : shooting ? "spinning up" : ramping ? "RAMPING (L1)" : "off");
        boolean fault = flywheel.encoderFault();
        if (fault && !wasFault) flywheelFaults++;
        wasFault = fault;
        if (fault) {
            gamepad1.rumble(1.0, 1.0, 250);   // both motors, full strength, for as long as the encoder is lost
            telemetry.addLine("!! ENCODER LOST (read about 0 while driven). Running OPEN LOOP: speed is a guess. "
                    + "Check the shooter1 encoder cable. A = try the encoder again.");
        } else if (!flywheel.enabled()) {
            telemetry.addLine("!! FLYWHEEL OFF. Press A to restart it.");
        }
        double volts = battery == null ? Double.NaN : battery.getVoltage();
        if (!Double.isNaN(volts) && (Double.isNaN(minVolts) || volts < minVolts)) minVolts = volts;
        telemetry.addData("Battery", "%.1f V (lowest this run %.1f V)", volts, minVolts);
        telemetry.addData("Flywheel stops", "%d  (last: %s)", flywheelFaults,
                flywheel.faultReason().isEmpty() ? "none" : flywheel.faultReason());
        telemetry.addData("Flywheel power / current", "%.2f / %.1f A  (target %.0f ticks/s)", flywheel.power(),
                flywheel.currentAmps(), shootTps);
        telemetry.addData("Shoot speed (D-pad)", "%.0f ticks/s", shootTps);
        telemetry.addData("Blocker", String.format(Locale.US, "%s (%.3f)",
                blockerOpen ? "OPEN" : "closed", blockerOpen ? Blocker.OPEN_POS : Blocker.CLOSED_POS));
        telemetry.addData("Flower", String.format(Locale.US, "%s (%.3f)",
                flowerDown ? "DOWN" : "up", flowerDown ? Flower.POSITION_B : Flower.POSITION_A));
        telemetry.addData("Y button / Y presses", "%s / %d", gamepad1.y ? "HELD" : "not pressed", yPresses);
    }

    @Override
    public void stop() {
        intake.stop();
        flywheel.stop();
        Flywheel.FIXED_TICKS_PER_SEC = savedFixedTps;   // the other OpModes keep their own speed
        Flywheel.openLoopOnFault = false;
    }

    /** The pose of the robot sitting square in the bottom right corner (x 144, y 0). */
    private static Pose cornerPose() {
        return new Pose(144.0 - CORNER_INSET_IN, CORNER_INSET_IN, Math.toRadians(CORNER_HEADING_DEG));
    }

    /** The end of our HIVE on the side the robot is on (along the HIVE's beam: field y), with a little hysteresis. */
    private FieldConstants.End aimEndFor(Pose robot) {
        double fromMiddle = robot.y() - FieldConstants.hiveFor(alliance()).y();
        if (aimEnd == null) aimEnd = fromMiddle >= 0 ? FieldConstants.End.HIGH_Y : FieldConstants.End.LOW_Y;
        else if (fromMiddle > SIDE_SWITCH_IN) aimEnd = FieldConstants.End.HIGH_Y;
        else if (fromMiddle < -SIDE_SWITCH_IN) aimEnd = FieldConstants.End.LOW_Y;
        return aimEnd;
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
