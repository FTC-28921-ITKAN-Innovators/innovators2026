package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;

/**
 * The simplest TeleOp: robot-centric driving, the intake, the flower mech, the blocker and the shooter.
 * No turret, no aiming. Works for either alliance.
 *
 * Controls (gamepad 1):
 *   Left stick          drive (up = robot's front), robot-centric
 *   Right stick X       turn
 *   Right trigger       HOLD: intake on
 *   Left trigger        HOLD: intake reversed (outtake)
 *   Right bumper        SHOOT (hold): the flywheel spins up to its fixed speed (Flywheel.java,
 *                       1300 ticks/s, set in this file). Once it is at speed the blocker opens and the intake feeds
 *                       balls in. Let go: the flywheel coasts down and the blocker closes.
 *   Y                   flower mech up / down
 *
 * The flower and blocker positions come from Flower.java and Blocker.java, the same as every
 * other TeleOp and auto: change them there.
 */
@TeleOp(name = "Simple TeleOp (robot centric)", group = "Simple")
public class SimpleTeleOp extends OpMode {


    /**
     * TEMPORARY: this TeleOp shoots at its own speed, 1300 ticks/s (about 2786 rpm). Every other
     * TeleOp and auto keeps Flywheel.FIXED_TICKS_PER_SEC. To go back, delete this number and the
     * lines that use it (savedFixedTps, in init and stop).
     */
    private static final double SIMPLE_SHOOT_TPS = 1300.0;
    private double savedFixedTps;

    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;

    private Follower follower;
    private Intake intake;
    private Flywheel flywheel;
    private Servo flower;
    private Servo blocker;
    private boolean flowerDown = false;
    private boolean blockerOpen = false;
    private boolean feeding = false;
    private boolean wasShooting = false;

    @Override
    public void init() {
        savedFixedTps = Flywheel.FIXED_TICKS_PER_SEC;
        Flywheel.FIXED_TICKS_PER_SEC = SIMPLE_SHOOT_TPS;   // restored in stop()
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        // No position is sent here: servos must not move during INIT.
        flower = hardwareMap.get(Servo.class, Flower.HARDWARE_NAME);
        blocker = hardwareMap.get(Servo.class, Blocker.HARDWARE_NAME);
        telemetry.addLine("Simple TeleOp: left stick drive, right stick turn, RT intake, LT outtake, RB shoot, "
                + "Y flower up/down.");
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        flower.setPosition(Flower.POSITION_A);   // up
        blocker.setPosition(Blocker.CLOSED_POS);
        follower.update();
    }

    @Override
    public void loop() {
        // Drive. Pedro: +strafe = left, +turn = counterclockwise, so the X axes are negated.
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(-gamepad1.left_stick_x);
        double turn = deadzone(gamepad1.right_stick_x) * TURN_SCALE;
        follower.manual(new DrivePowers(forward, strafe, turn));
        follower.update();

        // Shooter: hold the right bumper. The flywheel spins up; once it is at speed, feed until the bumper is let go
        boolean shooting = gamepad1.right_bumper;
        if (shooting) {
            flywheel.setEnabled(true);
            flywheel.update(Flywheel.SIMPLE_SHOOT_RPM);   // bang-bang turns this into the fixed speed
            if (flywheel.atSpeed()) feeding = true;
        } else {
            if (wasShooting) flywheel.stop();
            feeding = false;
        }
        wasShooting = shooting;

        // Intake: hold the right trigger (or feeding a shot). Left trigger: outtake
        if (feeding) intake.feed();
        else if (gamepad1.right_trigger > TRIGGER_PRESSED) intake.intake();
        else if (gamepad1.left_trigger > TRIGGER_PRESSED) intake.outtake();
        else intake.stop();

        // Blocker: open only while feeding a shot
        boolean open = feeding;
        if (open != blockerOpen) {
            blockerOpen = open;
            blocker.setPosition(open ? Blocker.OPEN_POS : Blocker.CLOSED_POS);
        }

        // Flower: Y flips it
        if (gamepad1.yWasPressed()) {
            flowerDown = !flowerDown;
            flower.setPosition(flowerDown ? Flower.POSITION_B : Flower.POSITION_A);
        }

        telemetry.addData("Intake", intake.state());
        telemetry.addData("Flywheel", "%.0f ticks/s (%.0f rpm), %s", flywheel.currentTicksPerSec(),
                flywheel.currentRpm(), feeding ? "FEEDING" : shooting ? "spinning up" : "off");
        telemetry.addData("Blocker", String.format(Locale.US, "%s (%.3f)",
                blockerOpen ? "OPEN" : "closed", blockerOpen ? Blocker.OPEN_POS : Blocker.CLOSED_POS));
        telemetry.addData("Flower", String.format(Locale.US, "%s (%.3f)",
                flowerDown ? "DOWN" : "up", flowerDown ? Flower.POSITION_B : Flower.POSITION_A));
    }

    @Override
    public void stop() {
        intake.stop();
        flywheel.stop();
        Flywheel.FIXED_TICKS_PER_SEC = savedFixedTps;   // the other OpModes keep their own speed
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
