package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.Locale;

/**
 * Tunes the turret by itself. Press Start and wait about 13 minutes. Nothing else to press.
 *
 * The robot does NOT drive. The turret moves only; the robot's spinning and driving are pretended
 * (a made-up robot pose is fed to the turret), so it needs no space and no Pinpoint.
 *
 * It runs a wiring check, six tuning steps and a final test:
 *   0. SELF-CHECK runs each servo alone: all four must turn the turret left and the angle must go up.
 *   1. FRICTION   ramps the servo power up until the turret just moves (each way), then down until
 *                 it just stops. Sets STALL_DEADBAND and the KS candidates.
 *   2. SPEED      runs at half power each way and reports the turret's speed (a wiring check).
 *   3. LIMITS     pushes slowly into each hard stop until the encoder stops moving, then sets
 *                 MIN_ANGLE and MAX_ANGLE 15 degrees back from where it stopped.
 *   4. GAINS      tries different KS, KD, KP: moves the turret 80, 25 and 8 degrees each way and
 *                 scores each try on overshoot, settling time, shaking and the error left at the end.
 *   5. SPIN FF    pretends the robot spins left and right and tries ROBOT_TURN_FF values.
 *   6. DRIVE FF   pretends the robot drives sideways and tries DRIVE_FF values.
 *   Then a FINAL TEST of 20 moves to random spots with the new numbers (PASSED or CHECK IT).
 *   The LIMITS step also checks the encoder scale: the stops should be about 450 degrees apart.
 *
 * Before Start: turret STRAIGHT (out the right side). A zeroes it again (in INIT).
 * To stop at any time: hold B, or press STOP. The turret stops at once.
 *
 * When it finishes it SETS the numbers in Turret (until the robot app restarts) and shows them.
 * Send them to Claude, or copy them into subsystems/Turret.java. Nothing is written to disk.
 *
 * If the turret faults more than 4 times it gives up. The best numbers found so far are NOT
 * applied when it stops early: the turret goes back to the numbers it started with.
 */
@TeleOp(name = "Turret Auto Tuner", group = "Test")
public class TurretAutoTuner extends LinearOpMode {

    /** Thrown to leave a step early (B, STOP, a limit, too many faults). */
    private static class Abort extends RuntimeException {
        Abort(String message) { super(message); }
    }

    private static final double FRONT = 0.0;                 // aim straight ahead of the robot: the middle of the range
    private static final Pose ROBOT = new Pose(72.0, 72.0, 0.0);
    private static final double SPOT_DISTANCE_IN = 48.0;
    private static final double EDGE_MARGIN_DEG = 8.0;       // abort if the turret gets this near a limit
    private static final int MAX_FAULTS = 4;
    private static final double EXPECTED_TRAVEL_DEG = 450.0;   // the team's hand measurement: 90 right + 360 left
    private static final double SCALE_TOLERANCE = 0.03;
    private static final double LIMIT_MARGIN_DEG = 25.0;    // set the limits this far inside the real stops
    private static final double SEARCH_RANGE_DEG = 520.0;   // give up if no stop within this far of straight
    private static final int REPEATS = 2;                   // every candidate is tried this many times and averaged
    private static final double OMEGA_NOISE_RAD = 0.08;     // pretend Pinpoint spin speed noise (about 4.6 deg/s)
    private static final double POS_NOISE_IN = 0.03;        // pretend Pinpoint position noise per loop

    private static final double[] KD_VALUES = {0.0001, 0.0002, 0.0003, 0.0004, 0.0006, 0.0009};
    private static final double[] KP_VALUES = {0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004};

    private Turret turret;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> lines = new ArrayList<>();
    private String phase = "";
    private double lastShow = -1.0;
    private int faults = 0;
    private boolean searchingLimits = false;
    private double startMinAngle, startMaxAngle;
    private double limitMin, limitMax;
    private double startTicksPerDegree;
    private String validation = "";

    // The numbers the turret had when we started
    private double startKp, startKd, startKs, startDeadband, startRobotFf, startDriveFf, startMaxDps;
    // The best numbers found so far
    private double kp, kd, ks, deadband, robotFf, driveFf, maxDps;

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap, true);   // zero now: the turret must be straight
        OpModeStorage.turretHomed = true;
        startKp = Turret.KP; startKd = Turret.KD; startKs = Turret.KS;
        startDeadband = Turret.STALL_DEADBAND;
        startMinAngle = Turret.MIN_ANGLE; startMaxAngle = Turret.MAX_ANGLE;
        limitMin = startMinAngle; limitMax = startMaxAngle;
        startTicksPerDegree = Turret.TICKS_PER_DEGREE;
        startRobotFf = Turret.ROBOT_TURN_FF; startDriveFf = Turret.DRIVE_FF;
        startMaxDps = Turret.MAX_DEG_PER_SEC;
        kp = startKp; kd = startKd; ks = startKs; deadband = startDeadband;
        robotFf = startRobotFf; driveFf = startDriveFf; maxDps = startMaxDps;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.aWasPressed()) turret.zero();
            telemetry.addLine("TURRET AUTO TUNER: takes about 13 minutes.");
            telemetry.addLine("1. Turret STRAIGHT (out the right side). Press A to zero here again.");
            telemetry.addLine("2. Keep your hands and wires clear: the turret will move by itself.");
            telemetry.addLine("3. Battery should be charged (above 12.5 V).");
            telemetry.addLine("4. Press Start. Hold B or press STOP to stop at any time.");
            telemetry.addData("Turret encoder", turret.encoderLine());
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        boolean finished = false;
        try {
            runAll();
            finished = true;
        } catch (Abort e) {
            turret.stop();
            lines.add("STOPPED EARLY in step \"" + phase + "\": " + e.getMessage());
        }
        turret.stop();
        if (!finished) restoreStartNumbers();

        phase = finished ? "DONE" : "STOPPED";
        String result = resultText();
        lines.add(result);
        RobotLog.ii("TurretAutoTuner", result);
        while (opModeIsActive()) {
            show(true);
            sleep(200);
        }
    }

    // ---------------------------------------------------------------- the six steps

    private void runAll() {
        phase = "Moving to the middle";
        show(true);
        useSafeNumbers();
        goTo(FRONT, 6.0);

        // 0. Wiring check
        phase = "0/6 SELF-CHECK";
        selfCheck();

        // 1. Friction
        phase = "1/6 FRICTION";
        double breakLeft = breakaway(+1);
        double breakRight = breakaway(-1);
        double keepLeft = keepMoving(+1, breakLeft);
        double keepRight = keepMoving(-1, breakRight);
        double breakAvg = 0.5 * (breakLeft + breakRight);
        double keepAvg = 0.5 * (keepLeft + keepRight);
        lines.add(String.format(Locale.US, "Starts moving: left %.3f, right %.3f. Keeps moving: left %.3f, right %.3f",
                breakLeft, breakRight, keepLeft, keepRight));
        deadband = Math.max(0.12, Math.round(2.0 * breakAvg * 100.0) / 100.0);
        Turret.STALL_DEADBAND = deadband;
        double ksCenter = 0.5 * (breakAvg + keepAvg);

        // 2. Speed: two slow powers, so the line through them gives deg/s per unit of power
        phase = "2/6 SPEED";
        double s15 = 0.5 * (speedAt(0.15, +1) + speedAt(0.15, -1));
        double s25 = 0.5 * (speedAt(0.25, +1) + speedAt(0.25, -1));
        lines.add(String.format(Locale.US, "Speed: %.0f deg/s at 0.15 power, %.0f deg/s at 0.25 power", s15, s25));
        if (s15 < 5.0 || s25 < 10.0) {
            throw new Abort("the turret is very slow at 0.15 to 0.25 power: check the servos and the wiring");
        }
        double perPower = (s25 - s15) / 0.10;
        if (s15 < 900.0 && s25 < 900.0 && perPower > 100.0 && perPower < 8000.0) {
            maxDps = Math.round(perPower);
            Turret.MAX_DEG_PER_SEC = maxDps;      // the feedforwards are scaled by this, so it must be the real speed
            lines.add(String.format(Locale.US, "MAX_DEG_PER_SEC measured %.0f (the code assumed %.0f). The feedforwards now start from 1.0.",
                    maxDps, startMaxDps));
        } else {
            maxDps = startMaxDps;
            lines.add("Speed too fast to time well: MAX_DEG_PER_SEC left at " + Math.round(startMaxDps));
        }

        // 3. Limits
        phase = "3/6 LIMITS";
        findLimits(Math.max(0.10, 1.3 * Math.max(breakLeft, breakRight)));

        // 4. Gains: KS, then KD, then KP, then KD again
        phase = "4/6 GAINS";
        double[] ksFractions = {0.4, 0.55, 0.7, 0.85, 1.0, 1.15};
        double bestCost = Double.MAX_VALUE;
        for (double f : ksFractions) {
            double candidate = Math.round(ksCenter * f * 1000.0) / 1000.0;
            double cost = evaluate(candidate, kp, kd);
            note("KS", candidate, cost);
            if (cost < bestCost) { bestCost = cost; ks = candidate; }
        }
        bestCost = pickBest("KD", KD_VALUES, 2);
        bestCost = pickBest("KP", KP_VALUES, 1);
        bestCost = pickBest("KD", KD_VALUES, 2);
        lines.add(String.format(Locale.US, "Gains: KS %.3f, KP %.4f, KD %.4f (score %.1f, lower is better)", ks, kp, kd, bestCost));

        // 5. Spin feedforward
        phase = "5/6 SPIN FF";
        robotFf = searchFeedforward(true);
        lines.add(String.format(Locale.US, "ROBOT_TURN_FF %.2f", robotFf));

        // 6. Drive feedforward
        phase = "6/6 DRIVE FF";
        driveFf = searchFeedforward(false);
        lines.add(String.format(Locale.US, "DRIVE_FF %.2f", driveFf));

        applyBestNumbers();
        goTo(FRONT, 6.0);

        // 7. Final test
        phase = "FINAL TEST";
        try {
            validation = compareWithStart();
        } catch (Abort e) {
            if (isStopRequested() || gamepad1.b) throw e;
            validation = "FINAL TEST FAILED: " + e.getMessage();
        }
        lines.add(validation);
        goTo(FRONT, 6.0);
    }

    // ---------------------------------------------------------------- step 0: wiring check

    /** Runs each servo alone and checks it turns the turret left and the angle goes up. Stops the tuner if not. */
    private void selfCheck() {
        double[] delta = new double[4];
        for (int i = 0; i < 4; i++) {
            goTo(FRONT, 6.0);
            pause(0.3);
            double a0 = turret.angle();
            double t0 = clock.seconds();
            while (clock.seconds() - t0 < 0.5) {
                check();
                turret.testServo(i, 0.5);
                tick();
                if (Math.abs(turret.angle() - FRONT) > 60.0) break;   // never near a limit
            }
            turret.stop();
            delta[i] = turret.angle() - a0;
            lines.add(String.format(Locale.US, "Servo %d (turret%d) alone: %+.0f deg", i + 1, i + 1, delta[i]));
            show(true);
        }
        goTo(FRONT, 6.0);
        int wrong = 0, dead = 0;
        StringBuilder bad = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (delta[i] < -5.0) { wrong++; bad.append(" servo ").append(i + 1).append(" turned the wrong way;"); }
            else if (delta[i] < 5.0) { dead++; bad.append(" servo ").append(i + 1).append(" did not move it;"); }
        }
        if (wrong == 4) {
            throw new Abort("the angle went DOWN for all four servos at positive power. Turn the turret by hand: if it went left, flip ENCODER_SIGN; if it went right, flip SERVO_DIRECTION.");
        }
        if (wrong + dead > 0) {
            throw new Abort("wiring problem:" + bad + " check the plug, the direction and the servo.");
        }
        lines.add("Wiring OK: all four servos turn the turret left and the angle goes up.");
    }

    // ---------------------------------------------------------------- step 1 and 2: friction, speed

    /** Raises the power slowly until the turret moves 1.5 degrees. Returns that power. */
    private double breakaway(int dir) {
        goTo(FRONT, 6.0);
        pause(0.3);
        double start = turret.angle();
        for (double p = 0.02; p <= 0.30; p += 0.005) {
            double stepStart = clock.seconds();
            while (clock.seconds() - stepStart < 0.35) {
                check();
                turret.testPower(dir * p);
                tick();
                if (Math.abs(turret.angle() - start) >= 1.5) {
                    turret.testPower(0.0);
                    return p;
                }
            }
        }
        turret.testPower(0.0);
        throw new Abort("the turret did not move even at 0.30 power: check the servos and the encoder");
    }

    /**
     * Lowers the power step by step until the turret stops. Each power level starts from the
     * middle again: a short kick to get it moving, then the power being tested. Returns the lowest
     * power that kept it moving.
     */
    private double keepMoving(int dir, double breakPower) {
        double kick = Math.min(0.30, breakPower * 2.0);
        double lowestMoving = Math.min(0.30, breakPower * 1.6);
        for (double p = lowestMoving; p >= 0.02; p -= 0.005) {
            goTo(FRONT, 6.0);
            pause(0.3);
            double t0 = clock.seconds();
            double mid = Double.NaN;
            double midT = 0.0;
            boolean tooFar = false;
            while (clock.seconds() - t0 < 0.6) {
                check();
                double t = clock.seconds() - t0;
                turret.testPower(dir * (t < 0.2 ? kick : p));
                tick();
                if (Double.isNaN(mid) && t >= 0.35) { mid = turret.angle(); midT = t; }
                if (Math.abs(turret.angle() - FRONT) > 70.0) { tooFar = true; break; }
            }
            double end = turret.angle();
            double endT = clock.seconds() - t0;
            turret.testPower(0.0);
            double speed = (tooFar || Double.isNaN(mid)) ? 999.0 : Math.abs(end - mid) / Math.max(1e-3, endT - midT);
            if (speed < 5.0) break;
            lowestMoving = p;
        }
        turret.testPower(0.0);
        return lowestMoving;
    }

    /** The turret's speed at this power, degrees per second. Stops after 60 degrees so it never gets near a limit. */
    private double speedAt(double power, int dir) {
        goTo(FRONT, 6.0);
        pause(0.3);
        double t0 = clock.seconds();
        double startAngle = Double.NaN;
        double endAngle = turret.angle();
        double startTime = 0.0;
        double endTime = 0.0;
        while (clock.seconds() - t0 < 0.5) {
            check();
            turret.testPower(dir * power);
            tick();
            double t = clock.seconds() - t0;
            if (Double.isNaN(startAngle) && t >= 0.1) { startAngle = turret.angle(); startTime = t; }
            endAngle = turret.angle();
            endTime = t;
            if (Math.abs(endAngle - FRONT) > 60.0) break;
        }
        turret.testPower(0.0);
        if (Double.isNaN(startAngle) || endTime - startTime < 0.02) return 999.0;   // too fast to time: certainly moving
        return Math.abs(endAngle - startAngle) / (endTime - startTime);
    }

    // ---------------------------------------------------------------- step 3: limits

    /**
     * Drives slowly into each end until the turret stops against its hard stop, then sets the
     * limits LIMIT_MARGIN_DEG back from where it stopped. Returns the new limits through MIN/MAX_ANGLE.
     */
    private void findLimits(double power) {
        double oldMin = Turret.MIN_ANGLE;
        double oldMax = Turret.MAX_ANGLE;
        goTo(FRONT, 6.0);
        pause(0.3);
        searchingLimits = true;
        Turret.MIN_ANGLE = -SEARCH_RANGE_DEG;     // wide, so the software limit does not stop it first
        Turret.MAX_ANGLE = SEARCH_RANGE_DEG;
        double left;
        double right;
        try {
            left = driveToStop(+1, power);
            backToMiddle(-1);          // the limits are still wide here, so nothing stops it on the way
            goTo(FRONT, 8.0);
            pause(0.3);
            right = driveToStop(-1, power);
            backToMiddle(+1);
            goTo(FRONT, 8.0);
        } catch (Abort e) {
            searchingLimits = false;
            Turret.MIN_ANGLE = oldMin;
            Turret.MAX_ANGLE = oldMax;
            throw e;
        }
        searchingLimits = false;
        double travel = left - right;
        lines.add(String.format(Locale.US, "Hard stops: %.0f (left) and %.0f (right) from the front = %.0f deg of travel",
                left, right, travel));
        if (travel < 150.0) {
            Turret.MIN_ANGLE = oldMin;
            Turret.MAX_ANGLE = oldMax;
            throw new Abort("the stops are only " + Math.round(travel) + " deg apart: was the turret straight at the start?");
        }
        // Encoder scale check: the real travel is about 450 deg (measured by hand)
        double f = travel / EXPECTED_TRAVEL_DEG;
        if (Math.abs(f - 1.0) > SCALE_TOLERANCE) {
            double newTpd = Turret.TICKS_PER_DEGREE * f;
            lines.add(String.format(Locale.US,
                    "ENCODER SCALE OFF: measured %.0f deg of travel, expected %.0f. TICKS_PER_DEGREE %.2f should be about %.2f (check the gear teeth). Using it for the rest of this run.",
                    travel, EXPECTED_TRAVEL_DEG, Turret.TICKS_PER_DEGREE, newTpd));
            Turret.TICKS_PER_DEGREE = newTpd;
            left = Turret.STRAIGHT_DEG + (left - Turret.STRAIGHT_DEG) / f;
            right = Turret.STRAIGHT_DEG + (right - Turret.STRAIGHT_DEG) / f;
        } else {
            lines.add(String.format(Locale.US, "Encoder scale OK (%.0f deg measured, %.0f expected).", travel, EXPECTED_TRAVEL_DEG));
        }
        double newMax = left - Turret.STRAIGHT_DEG - LIMIT_MARGIN_DEG;
        double newMin = right - Turret.STRAIGHT_DEG + LIMIT_MARGIN_DEG;
        Turret.MIN_ANGLE = newMin;
        Turret.MAX_ANGLE = newMax;
        limitMin = newMin;
        limitMax = newMax;
        lines.add(String.format(Locale.US, "New limits: MIN_ANGLE %.0f, MAX_ANGLE %.0f (%.0f deg inside the stops)",
                newMin, newMax, LIMIT_MARGIN_DEG));
        goTo(FRONT, 8.0);
    }

    /** Moves slowly one way (testPower, so the wide limits do not matter) until it is within 10 degrees of the front. */
    private void backToMiddle(int dir) {
        double t0 = clock.seconds();
        while (true) {
            check();
            turret.testPower(dir * 0.4);
            tick();
            double a = turret.angle();
            if (dir < 0 ? a <= FRONT + 10.0 : a >= FRONT - 10.0) break;
            if (clock.seconds() - t0 > 20.0) {
                turret.testPower(0.0);
                throw new Abort("the turret did not come back from the stop within 20 s");
            }
        }
        turret.testPower(0.0);
    }

    /** Pushes slowly one way until the encoder stops moving for half a second. Returns the angle it stopped at. */
    private double driveToStop(int dir, double power) {
        double t0 = clock.seconds();
        double refAngle = turret.angle();
        double refT = t0 + 0.4;                 // let it get moving first
        while (true) {
            check();
            turret.testPower(dir * power);
            tick();
            double now = clock.seconds();
            double angle = turret.angle();
            if (Math.abs(angle - Turret.STRAIGHT_DEG) > SEARCH_RANGE_DEG) {
                turret.testPower(0.0);
                throw new Abort("no hard stop found within " + Math.round(SEARCH_RANGE_DEG) + " deg: check the encoder");
            }
            if (now - t0 > 40.0) {
                turret.testPower(0.0);
                throw new Abort("the turret took more than 40 s to reach a stop");
            }
            if (now >= refT + 0.5) {
                if (Math.abs(angle - refAngle) < 0.7) {
                    turret.testPower(0.0);
                    return angle;
                }
                refAngle = angle;
                refT = now;
            }
        }
    }

    // ---------------------------------------------------------------- step 3: gains

    /**
     * Tries each value for one gain (which = 1 is KP, 2 is KD), keeps the best and returns its score.
     */
    private double pickBest(String name, double[] values, int which) {
        double best = Double.MAX_VALUE;
        double bestValue = which == 1 ? kp : kd;
        int bestIndex = 0;
        for (int i = 0; i < values.length; i++) {
            double v = values[i];
            double cost = which == 1 ? evaluate(ks, v, kd) : evaluate(ks, kp, v);
            note(name, v, cost);
            if (cost < best) { best = cost; bestValue = v; bestIndex = i; }
        }
        if (bestIndex == 0 || bestIndex == values.length - 1) {
            lines.add(name + " best was at the edge of the values tried: the true best may be outside them.");
        }
        if (which == 1) kp = bestValue; else kd = bestValue;
        return best;
    }

    /**
     * Seven moves in a row with these numbers: two big ones (80 degrees each way, where the turret
     * is fast and overshoots most), then 25 and 8 degrees each way. Lower is better.
     */
    private double evaluate(double tryKs, double tryKp, double tryKd) {
        double[][] moves = {{-40.0, 40.0}, {40.0, -40.0}, {-40.0, -12.5}, {-12.5, 12.5},
                {12.5, -12.5}, {-12.5, -4.5}, {-4.5, -12.5}};
        useSafeNumbers();
        goTo(-40.0, 6.0);
        setGains(tryKs, tryKp, tryKd);
        double total = 0.0;
        for (int r = 0; r < REPEATS; r++) {
            for (double[] m : moves) total += runStep(m[0], m[1]);
        }
        useSafeNumbers();
        return total / REPEATS;
    }

    /** One move from one angle to another, using whichever gains are set. Returns its score. */
    private double runStep(double from, double to) {
        double direction = Math.signum(to - from);
        double length = 1.3;
        double t0 = clock.seconds();
        double overshoot = 0.0;
        double lastOutside = 0.0;
        double finalSum = 0.0;
        int finalCount = 0;
        int crossings = 0;
        int lastSign = (int) Math.signum(to - from);
        double penalty = 0.0;
        Pose goal = spotAt(ROBOT, to);
        while (true) {
            double t = clock.seconds() - t0;
            if (t >= length) break;
            check();
            turret.update(ROBOT, 0.0, goal, 0.0);
            tick();
            if (handleFault()) { penalty += 100.0; break; }
            double angle = turret.angle();
            double error = to - angle;                       // positive: still has to move in the move's direction
            overshoot = Math.max(overshoot, direction * (angle - to));
            if (Math.abs(error) > 3.0) lastOutside = t;
            if (t >= length - 0.3) { finalSum += Math.abs(error); finalCount++; }
            if (Math.abs(error) > 1.0) {
                int sign = (int) Math.signum(error);
                if (sign != lastSign) { crossings++; lastSign = sign; }
            }
        }
        double finalError = finalCount > 0 ? finalSum / finalCount : 10.0;
        return penalty + 2.0 * overshoot + 1.5 * finalError + 3.0 * lastOutside + 3.0 * crossings;
    }

    // ---------------------------------------------------------------- steps 4 and 5: feedforward

    /** Tries ROBOT_TURN_FF (spin = true) or DRIVE_FF values, then fine steps around the best. Returns the best value. */
    private double searchFeedforward(boolean spin) {
        double[] coarse = {0.4, 0.6, 0.8, 1.0, 1.2, 1.4};
        double best = Double.MAX_VALUE;
        double bestValue = spin ? robotFf : driveFf;
        for (double v : coarse) {
            double cost = ffCost(spin, v);
            note(spin ? "ROBOT_TURN_FF" : "DRIVE_FF", v, cost);
            if (cost < best) { best = cost; bestValue = v; }
        }
        double center = bestValue;
        for (double d : new double[]{-0.1, 0.1}) {
            double v = center + d;
            if (v < 0.0) continue;
            double cost = ffCost(spin, v);
            note(spin ? "ROBOT_TURN_FF" : "DRIVE_FF", v, cost);
            if (cost < best) { best = cost; bestValue = v; }
        }
        return Math.round(bestValue * 100.0) / 100.0;
    }

    private double ffCost(boolean spin, double value) {
        if (spin) { Turret.ROBOT_TURN_FF = value; Turret.DRIVE_FF = driveFf; }
        else { Turret.ROBOT_TURN_FF = robotFf; Turret.DRIVE_FF = value; }
        double total = 0.0;
        for (int r = 0; r < REPEATS; r++) total += runMotion(spin, +1.0) + runMotion(spin, -1.0);
        return total / REPEATS;
    }

    /**
     * Pretends the robot spins (35 degrees out and back) or drives sideways (36 in out and back)
     * past a spot 48 in ahead, over 2.4 s, and scores how far the turret falls behind or gets ahead.
     */
    private double runMotion(boolean spin, double sign) {
        useSafeNumbers();
        goTo(FRONT, 6.0);
        pause(0.2);
        setGains(ks, kp, kd);
        Pose spot = spotAt(ROBOT, FRONT);
        double period = 2.4;
        double total = period + 0.6;
        double heading = Math.toRadians(35.0) * sign;
        double sideways = 36.0 * sign;
        double sumSq = 0.0;
        double peak = 0.0;
        int count = 0;
        double vx = 0.0, vy = 0.0;
        Pose lastPivot = null;
        double lastT = 0.0;
        double t0 = clock.seconds();
        double penalty = 0.0;
        Random noise = new Random(11);   // the same noise for every candidate, so the comparison is fair
        while (true) {
            double t = clock.seconds() - t0;
            if (t >= total) break;
            check();
            double phaseAngle = t < period ? 2.0 * Math.PI * t / period : 0.0;
            double s = t < period ? (1.0 - Math.cos(phaseAngle)) / 2.0 : 0.0;
            double ds = t < period ? Math.PI / period * Math.sin(phaseAngle) : 0.0;
            Pose pose = spin ? new Pose(ROBOT.x() + POS_NOISE_IN * noise.nextGaussian(), ROBOT.y() + POS_NOISE_IN * noise.nextGaussian(), heading * s)
                             : new Pose(ROBOT.x() + POS_NOISE_IN * noise.nextGaussian(), ROBOT.y() + sideways * s + POS_NOISE_IN * noise.nextGaussian(), 0.0);
            // The real spin speed is worked out from pose changes and is jumpy: pretend that too
            double omega = (spin ? heading * ds : 0.0) + OMEGA_NOISE_RAD * noise.nextGaussian();
            Pose pivot = Turret.pivotPose(pose);
            double dt = Math.max(t - lastT, 1e-3);
            if (lastPivot != null) {                                   // smoothed, like the TRACK mode
                vx += 0.3 * ((pivot.x() - lastPivot.x()) / dt - vx);
                vy += 0.3 * ((pivot.y() - lastPivot.y()) / dt - vy);
            }
            lastPivot = pivot;
            lastT = t;
            double swing = Turret.goalSwingDegPerSec(pivot.x(), pivot.y(), spot.x(), spot.y(), vx, vy);
            turret.update(pose, omega, spot, swing);
            tick();
            if (handleFault()) { penalty += 100.0; break; }
            double error = turret.targetAngle() - turret.angle();
            sumSq += error * error;
            peak = Math.max(peak, Math.abs(error));
            count++;
        }
        double rms = count > 0 ? Math.sqrt(sumSq / count) : 50.0;
        useSafeNumbers();
        return penalty + rms + 0.3 * peak;
    }

    // ---------------------------------------------------------------- final test

    /**
     * 20 aims at random spots with the numbers now set. Returns {worst end error, worst overshoot,
     * average settle, new faults}.
     */
    private double[] finalTest() {
        Random random = new Random(7);
        double current = FRONT;
        double worstFinal = 0.0, worstOvershoot = 0.0, settleSum = 0.0;
        int moves = 20;
        int faultsBefore = faults;
        for (int n = 0; n < moves; n++) {
            double to;
            do {
                to = Math.max(-100.0, Math.min(100.0, current + (random.nextDouble() * 2.0 - 1.0) * 90.0));
            } while (Math.abs(to - current) < 15.0);
            double direction = Math.signum(to - current);
            Pose goal = spotAt(ROBOT, to);
            double t0 = clock.seconds();
            double lastOutside = 0.0, overshoot = 0.0, finalSum = 0.0;
            int finalCount = 0;
            while (clock.seconds() - t0 < 1.8) {
                check();
                turret.update(ROBOT, 0.0, goal, 0.0);
                tick();
                handleFault();
                double t = clock.seconds() - t0;
                double err = to - turret.angle();
                overshoot = Math.max(overshoot, -direction * err);
                if (Math.abs(err) > 3.0) lastOutside = t;
                if (t >= 1.5) { finalSum += Math.abs(err); finalCount++; }
            }
            double fin = finalCount > 0 ? finalSum / finalCount : 99.0;
            worstFinal = Math.max(worstFinal, fin);
            worstOvershoot = Math.max(worstOvershoot, overshoot);
            settleSum += lastOutside;
            current = to;
            phase = "FINAL TEST " + (n + 1) + "/" + moves;
        }
        return new double[]{worstFinal, worstOvershoot, settleSum / moves, faults - faultsBefore};
    }

    /** Lower is better: the error left, the overshoot and the settling time, with a big penalty for faults. */
    private static double finalScore(double[] r) {
        return r[0] + r[1] + 2.0 * r[2] + 100.0 * r[3];
    }

    private static String finalLine(String label, double[] r) {
        return String.format(Locale.US, "%s: worst end error %.1f deg, worst overshoot %.1f deg, average settle %.2f s, faults %.0f",
                label, r[0], r[1], r[2], r[3]);
    }

    /**
     * Runs the final test with the new numbers and again with the numbers the turret started with.
     * Keeps the new gains only if they are not worse. The limits and the speed scale always stay.
     */
    private String compareWithStart() {
        double[] tuned = finalTest();
        lines.add(finalLine("FINAL TEST new numbers", tuned));
        double[] oldNums;
        Turret.KS = startKs; Turret.KP = startKp; Turret.KD = startKd; Turret.STALL_DEADBAND = Math.max(startDeadband, deadband);
        goTo(FRONT, 6.0);
        try {
            oldNums = finalTest();
        } finally {
            applyBestNumbers();
        }
        lines.add(finalLine("FINAL TEST old numbers", oldNums));
        if (finalScore(tuned) <= 1.1 * finalScore(oldNums) + 0.5) {
            boolean pass = tuned[0] < 3.0 && tuned[1] < 8.0 && tuned[3] == 0.0;
            return "NEW GAINS KEPT (not worse than the old ones)" + (pass ? ", and the test PASSED." : ", but the end error is still over 3 deg: CHECK IT.");
        }
        ks = startKs; kp = startKp; kd = startKd;
        Turret.KS = ks; Turret.KP = kp; Turret.KD = kd;
        return "NEW GAINS WORSE THAN THE OLD ONES: KS, KP, KD put back. Limits and speed scale kept.";
    }

    // ---------------------------------------------------------------- helpers

    /** Moves the turret to this angle (from the robot's front) with the numbers it started with, and waits until it is close. */
    private void goTo(double degrees, double timeoutSeconds) {
        useSafeNumbers();
        Pose goal = spotAt(ROBOT, degrees);
        double t0 = clock.seconds();
        double closeSince = -1.0;
        while (clock.seconds() - t0 < timeoutSeconds) {
            check();
            turret.update(ROBOT, 0.0, goal, 0.0);
            tick();
            if (handleFault()) continue;
            if (Math.abs(turret.angle() - degrees) < 3.0) {
                if (closeSince < 0.0) closeSince = clock.seconds();
                if (clock.seconds() - closeSince > 0.3) break;
            } else {
                closeSince = -1.0;
            }
        }
        turret.testPower(0.0);
    }

    /** The numbers the turret started with: known to be calm enough to move it around safely. */
    private void useSafeNumbers() {
        setGains(startKs, startKp, startKd);
        Turret.STALL_DEADBAND = Math.max(startDeadband, deadband);
    }

    private void setGains(double newKs, double newKp, double newKd) {
        Turret.KS = newKs;
        Turret.KP = newKp;
        Turret.KD = newKd;
    }

    private void applyBestNumbers() {
        Turret.KS = ks;
        Turret.KP = kp;
        Turret.KD = kd;
        Turret.STALL_DEADBAND = deadband;
        Turret.ROBOT_TURN_FF = robotFf;
        Turret.DRIVE_FF = driveFf;
    }

    private void restoreStartNumbers() {
        Turret.KS = startKs;
        Turret.KP = startKp;
        Turret.KD = startKd;
        Turret.STALL_DEADBAND = startDeadband;
        Turret.ROBOT_TURN_FF = startRobotFf;
        Turret.DRIVE_FF = startDriveFf;
        Turret.MAX_DEG_PER_SEC = startMaxDps;
        Turret.MIN_ANGLE = startMinAngle;
        Turret.MAX_ANGLE = startMaxAngle;
        Turret.TICKS_PER_DEGREE = startTicksPerDegree;
    }

    /** True if the turret had a fault (it is cleared). Gives up after too many. */
    private boolean handleFault() {
        String fault = turret.fault();
        if (fault == null) return false;
        faults++;
        turret.clearFault();
        lines.add("Fault " + faults + ": " + fault);
        if (faults > MAX_FAULTS) throw new Abort("the turret faulted " + faults + " times: " + fault);
        return true;
    }

    /** Stops the whole tuner if B is held, STOP is pressed, or the turret is too near a limit. */
    private void check() {
        if (isStopRequested()) throw new Abort("STOP pressed");
        if (gamepad1.b) throw new Abort("B held");
        double a = turret.angle();
        if (!searchingLimits && (a > Turret.maxAngle() - EDGE_MARGIN_DEG || a < Turret.minAngle() + EDGE_MARGIN_DEG)) {
            throw new Abort(String.format(Locale.US, "the turret got too close to a limit (angle %.0f)", a));
        }
    }

    private void pause(double seconds) {
        double t0 = clock.seconds();
        while (clock.seconds() - t0 < seconds) {
            check();
            turret.testPower(0.0);
            tick();
        }
    }

    /** A point SPOT_DISTANCE_IN from the turret, this many degrees from the robot's front. */
    private static Pose spotAt(Pose robot, double degreesFromFront) {
        Pose pivot = Turret.pivotPose(robot);
        double field = robot.heading() + Math.toRadians(degreesFromFront);
        return new Pose(pivot.x() + SPOT_DISTANCE_IN * Math.cos(field),
                pivot.y() + SPOT_DISTANCE_IN * Math.sin(field), 0.0);
    }

    private void note(String name, double value, double cost) {
        String text = String.format(Locale.US, "%s %.4f  score %.1f", name, value, cost);
        lines.add(text);
        show(true);
    }

    /** Refreshes the screen a few times a second. */
    private void tick() {
        show(false);
    }

    private void show(boolean force) {
        double now = clock.seconds();
        if (!force && now - lastShow < 0.3) return;
        lastShow = now;
        telemetry.addData("Step", phase);
        telemetry.addData("Turret angle", "%.1f deg from the front, faults %d", turret.angle(), faults);
        telemetry.addLine("Hold B or press STOP to stop.");
        int from = Math.max(0, lines.size() - 14);
        for (int i = from; i < lines.size(); i++) telemetry.addLine(lines.get(i));
        telemetry.update();
    }

    private String resultText() {
        boolean done = "DONE".equals(phase);
        String scale = done && Math.abs(Turret.TICKS_PER_DEGREE - startTicksPerDegree) > 0.01
                ? String.format(Locale.US, ", TICKS_PER_DEGREE %.2f (was %.2f)", Turret.TICKS_PER_DEGREE, startTicksPerDegree)
                : "";
        return scale.isEmpty() ? resultCore(done) : resultCore(done) + scale;
    }

    private String resultCore(boolean done) {
        return String.format(Locale.US,
                "%s: STALL_DEADBAND %.2f, KS %.3f, KP %.4f, KD %.4f, MAX_DEG_PER_SEC %.0f, ROBOT_TURN_FF %.2f, DRIVE_FF %.2f, MIN_ANGLE %.0f, MAX_ANGLE %.0f",
                done ? "RESULT (set until the robot app restarts, send these to Claude)"
                     : "NOT APPLIED (numbers put back)",
                done ? deadband : startDeadband, done ? ks : startKs, done ? kp : startKp,
                done ? kd : startKd, done ? maxDps : startMaxDps, done ? robotFf : startRobotFf, done ? driveFf : startDriveFf,
                done ? limitMin : startMinAngle, done ? limitMax : startMaxAngle);
    }
}
