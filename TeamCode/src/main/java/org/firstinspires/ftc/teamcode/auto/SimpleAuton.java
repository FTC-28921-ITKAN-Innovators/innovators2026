package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Simple Auton: SHOOT, then GO FORWARD. Same for Red and Blue. Everything is in this one file and it
 * uses nothing else from the repo: no Pedro, no odometry, no turret, no aiming.
 *
 * Put the robot where it can score from, facing the way it should drive forward (forward = the robot's
 * front, the same as pushing the left stick up in TeleOp). Then press Start. It does this, in order:
 *   1. Spins the flywheel up to SHOOT_TPS (bang-bang: full power under the speed, off above it).
 *   2. Opens the blocker, waits GATE_OPEN_DELAY_SEC, then runs the intake for FEED_SEC to push the balls in.
 *   3. Stops the flywheel and the intake, closes the blocker.
 *   4. Drives forward at DRIVE_POWER for DRIVE_SEC.
 *
 * *** TO CHANGE ANYTHING, EDIT THE NUMBERS BELOW. ***
 * The distance it drives is set by DRIVE_SEC (time) and DRIVE_POWER, not by inches: there is no
 * odometry in this file. Try it, see how far it goes, then adjust DRIVE_SEC.
 */
@Autonomous(name = "Simple Auton", group = "Simple")
public class SimpleAuton extends LinearOpMode {

    // ---- Shooting ----
    /** Flywheel speed, ticks per second (28 ticks = 1 turn of the motor). */
    static final double SHOOT_TPS = 1000;
    /** "At speed" from here up. */
    static final double READY_TPS = SHOOT_TPS - 50;
    /** If the flywheel is not at speed after this long, feed anyway (so it still drives forward), seconds. */
    static final double SPINUP_TIMEOUT_SEC = 3.0;
    /** How long to feed the balls in, seconds. */
    static final double FEED_SEC = 3.0;
    static final double FEED_POWER = 0.8;
    /** The gate opens first. The intake / transfer starts this long after, seconds. */
    static final double GATE_OPEN_DELAY_SEC = 0.3;

    // ---- Driving ----
    /** Forward power, 0 to 1. */
    static final double DRIVE_POWER = 0.4;
    /** How long to drive forward, seconds. */
    static final double DRIVE_SEC = 1.0;

    // ---- Blocker ("gate") positions, same as Blocker.java ----
    static final double BLOCKER_CLOSED = 0.750;
    static final double BLOCKER_OPEN = 0.500;

    private DcMotor fl, bl, fr, br, in1, in2;
    private DcMotorEx shooter;
    private Servo blocker;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, "fl");
        bl = hardwareMap.get(DcMotor.class, "bl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        br = hardwareMap.get(DcMotor.class, "br");
        // Same directions as pedro/Constants.java and the One File TeleOps
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Intake (in1) and transfer (in2), same as Intake.java
        in1 = hardwareMap.get(DcMotor.class, "in1");
        in2 = hardwareMap.get(DcMotor.class, "in2");
        in1.setDirection(DcMotorSimple.Direction.REVERSE);
        in2.setDirection(DcMotorSimple.Direction.FORWARD);
        in1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        in2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Flywheel, same as Flywheel.java
        shooter = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        blocker = hardwareMap.get(Servo.class, "gate");

        telemetry.addLine("Simple Auton: shoot, then drive forward. Press Start.");
        telemetry.update();
        waitForStart();   // servos must not move during INIT
        if (isStopRequested()) return;

        try {
            blocker.setPosition(BLOCKER_CLOSED);
            ElapsedTime timer = new ElapsedTime();

            // 1. Spin the flywheel up
            while (opModeIsActive() && shooter.getVelocity() < READY_TPS && timer.seconds() < SPINUP_TIMEOUT_SEC) {
                holdFlywheel("Spinning up");
            }

            // 2. Feed the balls in
            blocker.setPosition(BLOCKER_OPEN);
            timer.reset();
            while (opModeIsActive() && timer.seconds() < GATE_OPEN_DELAY_SEC) {
                holdFlywheel("Opening the gate");
            }
            setIntake(FEED_POWER);
            timer.reset();
            while (opModeIsActive() && timer.seconds() < FEED_SEC) {
                holdFlywheel("Shooting");
            }

            // 3. Stop shooting
            setIntake(0.0);
            shooter.setPower(0.0);
            blocker.setPosition(BLOCKER_CLOSED);

            // 4. Drive forward
            setDrive(DRIVE_POWER);
            timer.reset();
            while (opModeIsActive() && timer.seconds() < DRIVE_SEC) {
                telemetry.addData("Doing", "Driving forward");
                telemetry.update();
            }
        } finally {
            // Always leave everything off, also if Stop is pressed in the middle
            setDrive(0.0);
            setIntake(0.0);
            shooter.setPower(0.0);
        }
    }

    /** One bang-bang step: full power under the speed, off above it. Also shows the speed. */
    private void holdFlywheel(String doing) {
        double speed = shooter.getVelocity();
        shooter.setPower(speed < SHOOT_TPS ? 1.0 : 0.0);
        telemetry.addData("Doing", doing);
        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s", speed, SHOOT_TPS);
        telemetry.update();
    }

    private void setIntake(double power) {
        in1.setPower(power);
        in2.setPower(power);
    }

    private void setDrive(double power) {
        fl.setPower(power);
        bl.setPower(power);
        fr.setPower(power);
        br.setPower(power);
    }
}
