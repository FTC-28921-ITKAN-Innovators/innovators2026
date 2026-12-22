package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Sets the turret limits by hand, measures the encoder scale with full turns, and saves both on the
 * Control Hub (/sdcard/FIRST/turret_limits.txt). Every OpMode uses the saved numbers after this; they
 * win over MIN_ANGLE / MAX_ANGLE / TICKS_PER_DEGREE in Turret.java.
 *
 * INIT: turret STRAIGHT (out the right side). A = zero here again. Y = delete the saved file.
 * Play:
 *   left stick left / right   turn the turret slowly (right trigger held = faster)
 *   right bumper              this spot is the RIGHT (clockwise) limit
 *   left bumper               this spot is the LEFT (counterclockwise) limit
 *   B                         full turn: press at a tape mark. The turret turns about 300 degrees by
 *                             itself (toward the side with more room), then you finish with the left
 *                             stick until the tapes line up and press B again. That also starts the
 *                             next turn, back the other way; press B once more at the tape.
 *   X                         forget the full turns
 *   A                         save the limits (and the scale, if there are full turns)
 * While this runs the old limits are off, so you can reach further. Watch the wires.
 *
 * The limits are kept as encoder counts, so a new scale keeps them at the same real spots.
 */
@TeleOp(name = "Turret Limits", group = "Test")
public class TurretLimits extends LinearOpMode {

    private static final double SLOW_POWER = 0.10;
    private static final double FAST_POWER = 0.20;
    private static final double OPEN_DEG = 450.0;          // limits while moving by hand
    private static final double MAX_SPREAD_PERCENT = 1.5;  // full turns must agree this well to save
    private static final double AUTO_TURN_DEG = 300.0;     // B turns the turret this far by itself (by the code's count)
    private static final double AUTO_STALL_SEC = 1.5;      // ... and stops if it moves under 3 deg in this long

    /** Counts from zero, signed like the angle (+ = left). */
    private double counts(Turret turret) {
        return (turret.angle() - Turret.STRAIGHT_DEG) * Turret.TICKS_PER_DEGREE;
    }

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, true);   // zero now: the turret must be straight
        OpModeStorage.turretHomed = true;
        String note = "";

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.aWasPressed()) { turret.zero(); note = "Zeroed here."; }
            if (gamepad1.yWasPressed()) {
                note = Turret.deleteLimits()
                        ? "Saved file deleted: Turret.java's limits and scale are used after the robot app restarts."
                        : "Could not delete the saved file.";
            }
            telemetry.addLine("TURRET LIMITS");
            telemetry.addLine("1. Turret STRAIGHT (out the right side). A = zero here again.");
            telemetry.addLine("2. Press Start. Left stick turns the turret.");
            telemetry.addLine("3. Right bumper = right limit, left bumper = left limit.");
            telemetry.addLine("4. B at a tape mark, one full turn, B again = measure the scale.");
            telemetry.addLine("5. A = save.");
            telemetry.addData("Y", "delete the saved file");
            telemetry.addData("Now", "%.0f / %.0f, %.2f ticks/deg  (%s)",
                    Turret.MIN_ANGLE, Turret.MAX_ANGLE, Turret.TICKS_PER_DEGREE, Turret.limitsNote());
            telemetry.addData("Encoder", turret.encoderLine());
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.update();
        }
        if (isStopRequested()) return;

        double oldMin = Turret.MIN_ANGLE, oldMax = Turret.MAX_ANGLE;
        double rightCounts = Double.NaN, leftCounts = Double.NaN;
        double turnStart = Double.NaN;
        List<Double> turns = new ArrayList<>();   // ticks per degree, one per full turn
        boolean saved = false;
        int autoDir = 0;                  // +1 / -1 while B's turn runs by itself, 0 = off
        double autoFrom = 0.0, checkCounts = 0.0, checkSec = 0.0;
        note = "";
        Turret.MIN_ANGLE = -OPEN_DEG;
        Turret.MAX_ANGLE = OPEN_DEG;

        while (opModeIsActive()) {
            double tpdNow = Turret.TICKS_PER_DEGREE;
            double here = counts(turret);
            double fromStraight = here / tpdNow;
            double stick = -gamepad1.left_stick_x;   // stick left = turret left (+)
            double power = gamepad1.right_trigger > 0.5 ? FAST_POWER : SLOW_POWER;
            double nowSec = System.nanoTime() * 1e-9;
            if (Math.abs(stick) > 0.2) {
                autoDir = 0;   // the stick always wins
                turret.testPower(Math.signum(stick) * power);
            } else if (autoDir != 0) {
                if (Math.abs(here - autoFrom) / tpdNow >= AUTO_TURN_DEG) {
                    autoDir = 0;
                    turret.testPower(0.0);
                    note = "Almost one full turn. Finish with the LEFT STICK until the tapes line up, then press B.";
                } else if (nowSec - checkSec > AUTO_STALL_SEC) {
                    if (Math.abs(here - checkCounts) / tpdNow < 3.0) {
                        autoDir = 0;
                        turret.testPower(0.0);
                        note = "The turret stopped moving (a hard stop or the wires?). Finish with the left stick.";
                    } else {
                        checkCounts = here;
                        checkSec = nowSec;
                        turret.testPower(autoDir * SLOW_POWER);
                    }
                } else {
                    turret.testPower(autoDir * SLOW_POWER);
                }
            } else {
                turret.testPower(0.0);
            }

            if (gamepad1.rightBumperWasPressed()) {
                if (fromStraight < -5.0) { rightCounts = here; note = ""; }
                else note = "The right limit must be to the RIGHT of straight (a negative number).";
            }
            if (gamepad1.leftBumperWasPressed()) {
                if (fromStraight > 5.0) { leftCounts = here; note = ""; }
                else note = "The left limit must be to the LEFT of straight (a positive number).";
            }

            if (gamepad1.bWasPressed()) {
                if (Double.isNaN(turnStart)) {
                    note = "Turn started: the turret turns most of the way by itself.";
                } else {
                    double tpd = Turret.ticksPerDegreeFromTurn(here - turnStart);
                    if (Double.isNaN(tpd)) {
                        note = String.format(Locale.US, "That was %.0f° by the code, not a full turn: not counted. Started again here.",
                                Math.abs(here - turnStart) / tpdNow);
                    } else {
                        turns.add(tpd);
                        note = String.format(Locale.US, "Turn %d: %.2f ticks/deg. Now turning back the other way by itself.",
                                turns.size(), tpd);
                    }
                }
                turnStart = here;   // the end of one turn is the start of the next
                // Turn most of the way by itself, toward the side with more room (from the right
                // side go left, from the left side go right); the driver finishes with the stick.
                autoDir = fromStraight < 0 ? 1 : -1;
                autoFrom = here;
                checkCounts = here;
                checkSec = nowSec;
            }
            if (gamepad1.xWasPressed()) {
                turns.clear();
                turnStart = Double.NaN;
                autoDir = 0;
                note = "Full turns forgotten.";
            }

            double average = Double.NaN, spread = 0.0;
            if (!turns.isEmpty()) {
                double sum = 0, lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
                for (double t : turns) { sum += t; lo = Math.min(lo, t); hi = Math.max(hi, t); }
                average = sum / turns.size();
                spread = 100.0 * (hi - lo) / average;
            }
            boolean scaleOk = !Double.isNaN(average) && spread <= MAX_SPREAD_PERCENT;

            if (gamepad1.aWasPressed()) {
                double tpdNew = scaleOk ? average : tpdNow;
                double min = Math.round((Double.isNaN(rightCounts) ? oldMin * tpdNow : rightCounts) / tpdNew);
                double max = Math.round((Double.isNaN(leftCounts) ? oldMax * tpdNow : leftCounts) / tpdNew);
                String when = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date());
                String error = Turret.saveLimits(min, max, scaleOk ? tpdNew : Double.NaN, when);
                if (error == null) {
                    saved = true;
                    oldMin = min;
                    oldMax = max;
                    note = String.format(Locale.US, "SAVED: limits %.0f / %.0f, %.2f ticks/deg%s. Every OpMode uses these now.",
                            min, max, Turret.TICKS_PER_DEGREE,
                            !Double.isNaN(average) && !scaleOk ? " (scale NOT saved: the turns disagree)" : "");
                } else {
                    note = "NOT saved: " + error;
                }
                Turret.MIN_ANGLE = -OPEN_DEG;   // keep moving freely until Stop
                Turret.MAX_ANGLE = OPEN_DEG;
            }

            double tpdShow = scaleOk ? average : tpdNow;
            telemetry.addData("Turret", "%.1f° from straight (right = -, left = +)", fromStraight);
            telemetry.addData("Right limit (RB)", Double.isNaN(rightCounts)
                    ? "not set, keeps " + Math.round(oldMin) : String.format(Locale.US, "%.0f", rightCounts / tpdShow));
            telemetry.addData("Left limit (LB)", Double.isNaN(leftCounts)
                    ? "not set, keeps " + Math.round(oldMax) : String.format(Locale.US, "%.0f", leftCounts / tpdShow));
            telemetry.addLine("");
            telemetry.addData("Scale in use", "%.2f ticks/deg", tpdNow);
            if (turns.isEmpty()) {
                telemetry.addData("Full turns", Double.isNaN(turnStart) ? "none (B at a tape mark to start)"
                        : autoDir != 0 ? "turning by itself..." : "finish with the left stick, B at the tape mark");
            } else {
                StringBuilder list = new StringBuilder();
                for (double t : turns) list.append(String.format(Locale.US, "%.2f  ", t));
                telemetry.addData("Full turns", list.toString());
                telemetry.addData("Measured", "%.2f ticks/deg, turns %.1f%% apart%s", average, spread,
                        scaleOk ? (turns.size() < 2 ? " (do one the other way too)" : " OK") : " TOO FAR APART: gear slipping?");
                telemetry.addData("Code counted too far by", "%+.1f%% (%+.0f° over a 277° turn)",
                        100.0 * (average / tpdNow - 1.0), 277.0 * (average / tpdNow - 1.0));
            }
            telemetry.addLine("A = save.  X = forget the turns.  Left stick = turn (RT = faster).");
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.addData("Saved this run", saved ? "yes" : "no");
            telemetry.update();
        }
        turret.stop();
        Turret.MIN_ANGLE = oldMin;   // the last saved (or the old) limits, for the next OpMode
        Turret.MAX_ANGLE = oldMax;
    }
}
