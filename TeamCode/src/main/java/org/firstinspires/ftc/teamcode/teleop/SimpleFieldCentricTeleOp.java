package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PowerMonitor;

import java.util.Locale;

/**
 * The simplest TeleOp, FIELD-CENTRIC (a copy of SimpleTeleOp with only the driving changed): field-centric driving, the intake, the flower mech, the blocker and the shooter.
 * No turret, no aiming. Works for either alliance.
 *
 * Controls (gamepad 1):
 *   Left stick          drive (up = robot's front), robot-centric
 *   Right stick X       turn
 *   Right trigger       HOLD: intake on
 *   Left trigger        HOLD: intake reversed (outtake)
 *   Right bumper        SHOOT (hold): the flywheel spins up to the shoot speed (starts at 1000 ticks/s).
 *                       Once it is at speed the blocker opens and the intake feeds balls in. Let go: the
 *                       blocker closes and the flywheel switches off (no idle).
 *   Left bumper (L1)    HOLD: ramp the flywheel up to the shoot speed, gate shut, no feeding (so the shot is ready)
 *   D-pad up / down     shoot speed +50 / -50 ticks/s (shown on the Driver Station)
 *   A                   RESTART the flywheel after it shut itself off (encoder fault), no robot restart needed
 *   Y                   flower mech up / down
 *   Options (Start)     RESET the forward direction: whichever way the INTAKE side points right now becomes "up"
 *                       (the controller buzzes once). Also set automatically at Start.
 *
 * The flower and blocker positions come from Flower.java and Blocker.java, the same as every
 * other TeleOp and auto: change them there.
 */
@TeleOp(name = "Simple TeleOp (field centric)", group = "Simple")
public class SimpleFieldCentricTeleOp extends OpMode {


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

    private static final double MIN_TPS = 200.0, MAX_TPS = 2200.0;   // the D-pad keeps the shoot speed in here
    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;

    private Follower follower;
    private Intake intake;
    private Flywheel flywheel;
    private PowerMonitor power;                 // where the battery's power goes (bottom of the screen)
    private Servo flower;
    private Servo blocker;
    private boolean flowerDown = false;
    /**
     * Where the INTAKE side is, in degrees from the robot's front, counterclockwise positive:
     * 0 = the front, 90 = the left side, 180 = the back, -90 = the right side. Stick up drives toward the
     * intake side. The robot's front is the side stick up drives in the robot-centric TeleOp.
     * *** If the intake is not on the front, change this number. ***
     */
    public static double INTAKE_SIDE_DEG = 180.0;
    private double driverForward = 0.0;        // heading that counts as "stick up" (radians)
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
        savedFixedTps = Flywheel.FIXED_TICKS_PER_SEC;
        Flywheel.openLoopOnFault = true;   // if the encoder drops out, keep shooting open loop instead of stopping
        // Flywheel.FIXED_TICKS_PER_SEC is set every loop; the old value is restored in stop()
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        power = new PowerMonitor(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        // No position is sent here: servos must not move during INIT.
        flower = hardwareMap.get(Servo.class, Flower.HARDWARE_NAME);
        blocker = hardwareMap.get(Servo.class, Blocker.HARDWARE_NAME);
        telemetry.addLine("Simple TeleOp (FIELD centric): left stick drive, right stick turn, RT intake, LT outtake, RB shoot, "
                + "Y flower up/down, D-pad up/down shoot speed, A restart the flywheel, Options resets forward.");
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        flower.setPosition(Flower.POSITION_A);   // up
        blocker.setPosition(Blocker.CLOSED_POS);
        flywheel.setEnabled(true);               // off until the shoot bumper is held
        // Whichever way the robot's INTAKE side points at Start is "forward" for the stick. Options resets it.
        follower.update();
        resetForward();
        power.reset();
    }

    @Override
    public void loop() {
        // Drive. Pedro: +strafe = left, +turn = counterclockwise, so the X axes are negated.
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(-gamepad1.left_stick_x);
        double turn = deadzone(-gamepad1.right_stick_x) * TURN_SCALE;   // Pedro: +turn = counterclockwise
        // Field-centric: the stick directions are turned by how far the robot has rotated from "forward"
        follower.manual(ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading() - driverForward));
        follower.update();

        // Options (Start): the intake side points the way the driver faces right now: make that "forward"
        if (gamepad1.optionsWasPressed() || gamepad1.startWasPressed()) {
            resetForward();
            gamepad1.rumble(200);   // a short buzz: the reset happened
        }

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
            if (shooting && flywheel.atSpeed()) feeding = true;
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

        telemetry.addData("Drive", "FIELD-centric: stick up = the intake side at the last reset (Options)");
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
        power.update();
        power.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        intake.stop();
        flywheel.stop();
        Flywheel.FIXED_TICKS_PER_SEC = savedFixedTps;   // the other OpModes keep their own speed
        Flywheel.openLoopOnFault = false;
    }

    /** The way the intake side points right now becomes "stick up". */
    private void resetForward() {
        driverForward = follower.pose().heading() + Math.toRadians(INTAKE_SIDE_DEG);
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
