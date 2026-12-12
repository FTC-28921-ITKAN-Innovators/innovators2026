package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

/**
 * Everything in one file, nothing else from the repo is used.
 * v3: like v2, but the hub's own velocity control (PIDF) holds the flywheel speed. No bang-bang.
 *
 * Gamepad 1:
 *   Left stick      drive / strafe
 *   Right stick X   turn
 *   Right trigger   intake (hold)
 *   Left trigger    outtake (hold)
 *   Right bumper    SHOOT (hold): spins the flywheel up. Once it is at speed, the blocker
 *                   opens and the intake + transfer push balls into it.
 *
 * Flywheel speed: the hub runs its velocity PIDF at 1425 ticks/s (setVelocity).
 */
@TeleOp(name = "One File TeleOp v3 (velocity)", group = "Simple")
public class OneFileTeleOpV3 extends OpMode {

    // Flywheel: 1425 ticks/s (about 3054 rpm), same as Flywheel.FIXED_TICKS_PER_SEC
    static final double TARGET_TPS = 1425;
    static final double PID_P = 1.2, PID_I = 0.12, PID_D = 0.0;
    static final double READY_TPS = 1375;       // "at speed" from here up (about 100 rpm under)

    // Blocker ("gate") positions, same as Blocker.java
    static final double BLOCKER_CLOSED = 0.750;
    static final double BLOCKER_OPEN = 0.550;

    static final double INTAKE_POWER = 1.0;
    static final double OUTTAKE_POWER = -0.8;
    static final double FEED_POWER = 0.6;       // intake speed while shooting (slower than INTAKE_POWER)

    DcMotor fl, bl, fr, br, in1, in2;
    DcMotorEx shooter;
    Servo blocker;
    List<LynxModule> hubs;
    boolean feeding = false;
    long lastLoopNs = 0;

    @Override
    public void init() {
        // Read every sensor on a hub in one message per loop, not one message per reading
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        fl = hardwareMap.get(DcMotor.class, "fl");
        bl = hardwareMap.get(DcMotor.class, "bl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        br = hardwareMap.get(DcMotor.class, "br");
        // Same directions as pedro/Constants.java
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
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Same gains as Flywheel.java's HUB_PIDF. F = 32767 / max speed (6000 rpm = 2800 ticks/s)
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(PID_P, PID_I, PID_D, 32767.0 / 2800.0));

        blocker = hardwareMap.get(Servo.class, "gate");
    }

    @Override
    public void start() {
        blocker.setPosition(BLOCKER_CLOSED);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        long now = System.nanoTime();
        double loopMs = (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        // Drive (mecanum)
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        double max = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        fl.setPower((forward + strafe + turn) / max);
        bl.setPower((forward - strafe + turn) / max);
        fr.setPower((forward - strafe - turn) / max);
        br.setPower((forward + strafe - turn) / max);

        // Shooter
        double speed = shooter.getVelocity();
        boolean shooting = gamepad1.right_bumper;
        if (shooting) {
            shooter.setVelocity(TARGET_TPS);                    // the hub holds this speed
            if (speed >= READY_TPS) feeding = true;             // at speed: start feeding
        } else {
            shooter.setPower(0.0);
            feeding = false;
        }

        // Blocker + intake/transfer
        double intakePower;
        if (feeding) {
            blocker.setPosition(BLOCKER_OPEN);
            intakePower = FEED_POWER;
        } else {
            blocker.setPosition(BLOCKER_CLOSED);
            if (gamepad1.right_trigger > 0.5) intakePower = INTAKE_POWER;
            else if (gamepad1.left_trigger > 0.5) intakePower = OUTTAKE_POWER;
            else intakePower = 0.0;
        }
        in1.setPower(intakePower);
        in2.setPower(intakePower);

        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s (%.0f rpm)", speed, TARGET_TPS, speed * 60 / 28);
        telemetry.addData("Feeding", feeding);
        telemetry.addData("Loop", "%.0f ms", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setPower(0.0);
        in1.setPower(0.0);
        in2.setPower(0.0);
    }
}
