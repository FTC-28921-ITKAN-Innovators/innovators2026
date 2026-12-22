package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Sets the turret limits by hand and saves them on the Control Hub (/sdcard/FIRST/turret_limits.txt).
 * Every OpMode uses the saved limits after this; they win over MIN_ANGLE / MAX_ANGLE in Turret.java.
 *
 * INIT: turret STRAIGHT (out the right side). A = zero here again. Y = delete the saved limits.
 * Play:
 *   left stick left / right   turn the turret slowly (right trigger held = faster)
 *   right bumper              this spot is the RIGHT (clockwise) limit
 *   left bumper               this spot is the LEFT (counterclockwise) limit
 *   A                         save both limits
 * While this runs the old limits are off, so you can reach further. Watch the wires.
 */
@TeleOp(name = "Turret Limits", group = "Test")
public class TurretLimits extends LinearOpMode {

    private static final double SLOW_POWER = 0.10;
    private static final double FAST_POWER = 0.20;
    private static final double OPEN_DEG = 450.0;   // limits while moving by hand

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, true);   // zero now: the turret must be straight
        OpModeStorage.turretHomed = true;
        String note = "";

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.aWasPressed()) { turret.zero(); note = "Zeroed here."; }
            if (gamepad1.yWasPressed()) {
                note = Turret.deleteLimits()
                        ? "Saved limits deleted: Turret.java's limits are used after the robot app restarts."
                        : "Could not delete the saved limits.";
            }
            telemetry.addLine("TURRET LIMITS");
            telemetry.addLine("1. Turret STRAIGHT (out the right side). A = zero here again.");
            telemetry.addLine("2. Press Start. Left stick turns the turret.");
            telemetry.addLine("3. Right bumper = right limit, left bumper = left limit, A = save.");
            telemetry.addData("Y", "delete the saved limits");
            telemetry.addData("Limits now", "%.0f / %.0f  (%s)", Turret.MIN_ANGLE, Turret.MAX_ANGLE, Turret.limitsNote());
            telemetry.addData("Encoder", turret.encoderLine());
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.update();
        }
        if (isStopRequested()) return;

        double oldMin = Turret.MIN_ANGLE, oldMax = Turret.MAX_ANGLE;
        double right = Double.NaN, left = Double.NaN;
        boolean saved = false;
        note = "";
        Turret.MIN_ANGLE = -OPEN_DEG;
        Turret.MAX_ANGLE = OPEN_DEG;

        while (opModeIsActive()) {
            double fromStraight = turret.angle() - Turret.STRAIGHT_DEG;
            double stick = -gamepad1.left_stick_x;   // stick left = turret left (+)
            double power = gamepad1.right_trigger > 0.5 ? FAST_POWER : SLOW_POWER;
            turret.testPower(Math.abs(stick) > 0.2 ? Math.signum(stick) * power : 0.0);

            if (gamepad1.rightBumperWasPressed()) {
                if (fromStraight < -5.0) { right = Math.round(fromStraight); note = ""; }
                else note = "The right limit must be to the RIGHT of straight (a negative number).";
            }
            if (gamepad1.leftBumperWasPressed()) {
                if (fromStraight > 5.0) { left = Math.round(fromStraight); note = ""; }
                else note = "The left limit must be to the LEFT of straight (a positive number).";
            }
            if (gamepad1.aWasPressed()) {
                double min = Double.isNaN(right) ? oldMin : right;
                double max = Double.isNaN(left) ? oldMax : left;
                String when = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date());
                String error = Turret.saveLimits(min, max, when);   // sets MIN/MAX_ANGLE if it worked
                if (error == null) {
                    saved = true;
                    oldMin = min;
                    oldMax = max;
                    note = String.format(Locale.US, "SAVED: %.0f / %.0f. Every OpMode uses these now.", min, max);
                } else {
                    note = "NOT saved: " + error;
                }
                Turret.MIN_ANGLE = -OPEN_DEG;   // keep moving freely until Stop
                Turret.MAX_ANGLE = OPEN_DEG;
            }

            telemetry.addData("Turret", "%.1f° from straight (right = -, left = +)", fromStraight);
            telemetry.addData("Right limit (RB)", Double.isNaN(right) ? "not set, keeps " + Math.round(oldMin) : String.format(Locale.US, "%.0f", right));
            telemetry.addData("Left limit (LB)", Double.isNaN(left) ? "not set, keeps " + Math.round(oldMax) : String.format(Locale.US, "%.0f", left));
            telemetry.addLine("A = save.  Left stick = turn (hold RT = faster).");
            if (!Double.isNaN(right) && !Double.isNaN(left)) {
                telemetry.addData("Range", "%.0f° in all%s", left - right, left - right > 360 ? " (more than a full turn: OK)" : "");
            }
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.addData("Saved this run", saved ? "yes" : "no");
            telemetry.update();
        }
        turret.stop();
        Turret.MIN_ANGLE = oldMin;   // the last saved (or the old) limits, for the next OpMode
        Turret.MAX_ANGLE = oldMax;
    }
}
