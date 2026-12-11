package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Locale;

/**
 * The simplest TeleOp: robot-centric driving, the intake, the flower mech and the blocker.
 * No flywheel, no turret, no aiming. Works for either alliance.
 *
 * Controls (gamepad 1):
 *   Left stick          drive (up = robot's front), robot-centric
 *   Right stick X       turn
 *   Left trigger        HOLD: intake on
 *   Right trigger       HOLD: blocker open (let go: closed)
 *   Right bumper        flower mech up / down
 *
 * The flower and blocker positions are this OpMode's own, below. The other TeleOps and auto
 * still use the ones in Flower.java and Blocker.java.
 */
@TeleOp(name = "Simple TeleOp (robot centric)", group = "Simple")
public class SimpleTeleOp extends OpMode {

    public static double FLOWER_UP = 0.1;      // where it starts
    public static double FLOWER_DOWN = 0.620;
    public static double BLOCKER_CLOSED = 0.750;  // where it starts
    public static double BLOCKER_OPEN = 0.590;

    private static final double TURN_SCALE = 0.75;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;

    private Follower follower;
    private Intake intake;
    private Servo flower;
    private Servo blocker;
    private boolean flowerDown = false;
    private boolean blockerOpen = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        // No position is sent here: servos must not move during INIT.
        flower = hardwareMap.get(Servo.class, Flower.HARDWARE_NAME);
        blocker = hardwareMap.get(Servo.class, Blocker.HARDWARE_NAME);
        telemetry.addLine("Simple TeleOp: left stick drive, right stick turn, LT intake, RT blocker open, "
                + "RB flower up/down.");
    }

    @Override
    public void start() {
        // Servos get their first position here, not during INIT
        flower.setPosition(FLOWER_UP);
        blocker.setPosition(BLOCKER_CLOSED);
        follower.update();
    }

    @Override
    public void loop() {
        // Drive. Pedro: +strafe = left, +turn = counterclockwise, so the X axes are negated.
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(-gamepad1.left_stick_x);
        double turn = deadzone(-gamepad1.right_stick_x) * TURN_SCALE;
        follower.manual(new DrivePowers(forward, strafe, turn));
        follower.update();

        // Intake: hold the left trigger
        if (gamepad1.left_trigger > TRIGGER_PRESSED) intake.intake();
        else intake.stop();

        // Blocker: open while the right trigger is held
        boolean open = gamepad1.right_trigger > TRIGGER_PRESSED;
        if (open != blockerOpen) {
            blockerOpen = open;
            blocker.setPosition(open ? BLOCKER_OPEN : BLOCKER_CLOSED);
        }

        // Flower: the right bumper flips it
        if (gamepad1.rightBumperWasPressed()) {
            flowerDown = !flowerDown;
            flower.setPosition(flowerDown ? FLOWER_DOWN : FLOWER_UP);
        }

        telemetry.addData("Intake", intake.state());
        telemetry.addData("Blocker", String.format(Locale.US, "%s (%.3f)",
                blockerOpen ? "OPEN" : "closed", blockerOpen ? BLOCKER_OPEN : BLOCKER_CLOSED));
        telemetry.addData("Flower", String.format(Locale.US, "%s (%.3f)",
                flowerDown ? "DOWN" : "up", flowerDown ? FLOWER_DOWN : FLOWER_UP));
    }

    @Override
    public void stop() {
        intake.stop();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
