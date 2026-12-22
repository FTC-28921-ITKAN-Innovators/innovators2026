package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.DoubleConsumer;

/**
 * Tunes the turret by itself and SAVES the result on the Control Hub. Press Start and wait about
 * 10 minutes. Nothing else to press.
 *
 * The robot does NOT drive. The turret moves only; the robot's spinning and driving are pretended
 * (a made-up robot pose is fed to the turret), so it needs no space and no Pinpoint.
 *
 *   STOPS FIRST    only if X was pressed in INIT, and before anything else: from straight, pushes
 *                  gently into each hard stop and sets MIN_ANGLE / MAX_ANGLE 25 degrees inside
 *                  them, so no later step can run into a stop.
 *   0. SELF-CHECK  each servo alone must turn the turret left and make the angle go up.
 *   1. FRICTION    the power that just gets the turret moving, each way (START_POWER_LEFT / RIGHT).
 *   2. SPEED TABLE the turret's speed at 10 powers each way, and how far it slides after the
 *                  power is cut (STOP_LAG_SEC, STOP_DECEL). This is what the aim is built on.
 *   3. AIM         tries a smaller or bigger slide, AIM_GAIN and HOLD_DEG on moves of 80, 25
 *                  and 8 degrees, scoring overshoot, settling time, shaking and the error left.
 *                  AIM_GAIN is also scored with the robot spinning (a low gain falls behind).
 *                  Then the slide once more next to the best, as the best gain can change it.
 *   4. KEEP UP     pretends the robot spins (up to 140 deg/s) to pick ROBOT_TURN_FF, and drives
 *                  sideways past a spot to pick DRIVE_FF.
 *   Then a FINAL TEST of 20 moves with the new numbers and with the numbers it started with. The
 *   new numbers are kept and saved only if they are not worse.
 *
 * It also watches for ENCODER JUMPS: the angle jumping more than 5 degrees in one loop. One tooth
 * of the encoder gear is 6.4 degrees, so a jump means the encoder gear is skipping teeth (loose
 * mesh, or the cable pulling on the encoder). Fix that first: no tuning can aim with it.
 *
 * Before Start: turret STRAIGHT (out the right side). A zeroes it again (in INIT).
 * X in INIT: also find the hard stops. Y in INIT: delete the saved numbers.
 * To stop at any time: hold B, or press STOP. The turret stops at once and nothing is saved.
 */
@TeleOp(name = "Turret Auto Tuner", group = "Test")
public class TurretAutoTuner extends LinearOpMode {

    /** Thrown to leave a step early (B, STOP, a limit, too many faults). */
    private static class Abort extends RuntimeException {
        Abort(String message) { super(message); }
    }

    private static final Pose ROBOT = new Pose(72.0, 72.0, 0.0);
    private static final double SPOT_DISTANCE_IN = 48.0;
    private static final double EDGE_MARGIN_DEG = 8.0;       // abort if the turret gets this near a limit
    private static final int MAX_FAULTS = 4;
    private static final double LIMIT_MARGIN_DEG = 25.0;     // set the limits this far inside the real stops
    private static final double SEARCH_RANGE_DEG = 520.0;    // give up if no stop within this far of straight
    private static final int REPEATS = 2;                    // every gain is tried this many times and averaged
    private static final double OMEGA_NOISE_RAD = 0.08;      // pretend Pinpoint spin speed noise (about 4.6 deg/s)
    private static final double POS_NOISE_IN = 0.03;        // pretend Pinpoint position noise per loop
    private static final double JUMP_DEG = 5.0;              // a bigger jump in one loop = encoder skipping teeth
    private static final double JUMP_ACCEL = 10000.0;        // deg/s^2 the turret could really speed up or slow down
    private static final int MAX_JUMPS = 5;                  // stop the tuner after this many jumps
    /** Each loop takes at least this long, like a TeleOp loop (drive, Pinpoint, flywheel), so the numbers fit TeleOp. */
    private static final double LOOP_SEC = 0.020;
    /** How the tuner waits out the rest of a loop. Only a laptop test replaces it. */
    public static DoubleConsumer WAIT = seconds -> {
        try {
            Thread.sleep(Math.max(0L, Math.round(seconds * 1000.0)));
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    };
    private static final double COAST_MAX_POWER = 0.40;      // above this the run ends with braking, not coasting

    private static final double[] AIM_GAINS = {6.0, 9.0, 13.0, 19.0, 27.0};
    /** How much the spin test counts in the AIM_GAIN score (the step moves add up to about 50 to 100). */
    private static final double SPIN_WEIGHT = 2.0;
    private static final double[] SLIDE_SCALES = {0.0, 0.1, 0.2, 0.35, 0.55, 0.8, 1.1};
    private static final double[] HOLD_VALUES = {0.6, 1.0, 1.5};
    private static final double[] FF_VALUES = {0.7, 0.85, 1.0, 1.15, 1.3};

    private Turret turret;
    private double t0Sec;
    private final List<String> lines = new ArrayList<>();
    private static final int SHOW_LINES = 14;
    private int scroll = 0;   // lines back from the end
    private String phase = "";
    private double lastShow = -1.0;
    private int faults = 0;
    private boolean searchingLimits = false;
    private boolean findStops = false;
    private String startNumbers;
    private double startMinAngle, startMaxAngle;
    private boolean saved = false;
    private String finalVerdict = "";

    // Encoder jump watch
    private double lastA = Double.NaN, lastT = 0.0, lastV = Double.NaN;
    private int jumps = 0;
    private double lastTickSec = 0.0;

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap, true);   // zero now: the turret must be straight
        OpModeStorage.turretHomed = true;
        startNumbers = Turret.tuningText();
        startMinAngle = Turret.MIN_ANGLE;
        startMaxAngle = Turret.MAX_ANGLE;
        t0Sec = Turret.now();
        String initNote = "";

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.aWasPressed()) turret.zero();
            if (gamepad1.xWasPressed()) findStops = !findStops;
            if (gamepad1.yWasPressed()) {
                initNote = Turret.deleteTuning()
                        ? "Saved numbers deleted: Turret.java's numbers are used after the robot app restarts."
                        : "Could not delete the saved numbers.";
            }
            telemetry.addLine("TURRET AUTO TUNER: takes about 10 minutes (11 with the stops).");
            telemetry.addLine("1. Turret STRAIGHT (out the right side). Press A to zero here again.");
            telemetry.addLine("2. Keep hands and wires clear: the turret moves by itself.");
            telemetry.addLine("3. Battery above 12.5 V.");
            telemetry.addLine("4. Press Start. Hold B or press STOP to stop at any time.");
            telemetry.addData("X: also find the hard stops", findStops ? "YES" : "no (limits stay "
                    + Math.round(Turret.MIN_ANGLE) + " / " + Math.round(Turret.MAX_ANGLE) + ")");
            telemetry.addData("Y", "delete the saved numbers");
            telemetry.addData("Turret numbers now", Turret.tuningNote());
            telemetry.addData("Turret encoder", turret.encoderLine());
            if (!initNote.isEmpty()) telemetry.addLine(initNote);
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;
        t0Sec = Turret.now();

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
        String result = resultText(finished);
        lines.add(result);
        try { for (String line : lines) RobotLog.ii("TurretAutoTuner", line); } catch (Throwable ignored) { }
        // Done: D-pad up / down scrolls through ALL the results (the screen shows 14 lines)
        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) scroll = Math.min(Math.max(0, lines.size() - SHOW_LINES), scroll + 10);
            if (gamepad1.dpadDownWasPressed()) scroll = Math.max(0, scroll - 10);
            show(true);
            sleep(50);
        }
    }

    // ---------------------------------------------------------------- the steps

    private void runAll() {
        if (findStops) {
            // First, from straight (where the turret was put), so every later step knows the real stops.
            phase = "STOPS (first)";
            findLimits(Math.max(0.10, 1.3 * Math.max(Turret.START_POWER_LEFT, Turret.START_POWER_RIGHT)));
        }

        phase = "Moving to the middle";
        show(true);
        goTo(front(), 3.0, 6.0);

        phase = "0/4 SELF-CHECK";
        selfCheck();

        phase = "1/4 FRICTION";
        double breakLeft = breakaway(+1);
        double breakRight = breakaway(-1);
        Turret.START_POWER_LEFT = round(breakLeft + 0.005, 1000.0);
        Turret.START_POWER_RIGHT = round(breakRight + 0.005, 1000.0);
        Turret.STALL_DEADBAND = Math.max(0.12, round(breakLeft + breakRight, 100.0));   // about 2x the start power
        lines.add(String.format(Locale.US, "Starts moving at: left %.3f, right %.3f", breakLeft, breakRight));

        phase = "2/4 SPEED TABLE";
        measureSpeedTable(Math.min(breakLeft, breakRight));

        phase = "3/4 AIM";
        // The slide measured with the power cut is the most it can slide; while the aim still
        // pushes (just less) it stops sooner. So try smaller slides too.
        double lag = Turret.STOP_LAG_SEC, decel = Turret.STOP_DECEL;
        // (0 means: no slide at all, the turret brakes itself fast enough.)
        DoubleConsumer setSlide = v -> {
            Turret.STOP_LAG_SEC = lag * v;
            Turret.STOP_DECEL = v > 0.0 ? decel / v : 1e6;
        };
        double scale = pickBest("Slide x", SLIDE_SCALES, true, false, setSlide);
        // The gain is also scored with the robot spinning: a low gain stops well but falls behind.
        pickBest("AIM_GAIN", AIM_GAINS, true, true, v -> Turret.AIM_GAIN = v);
        // The best slide can change with the gain: try its neighbours once more.
        int at = indexOf(SLIDE_SCALES, scale);
        int lo = Math.max(0, at - 1), hi = Math.min(SLIDE_SCALES.length - 1, at + 1);
        double[] near = java.util.Arrays.copyOfRange(SLIDE_SCALES, lo, hi + 1);
        scale = pickBest("Slide x again", near, false, false, setSlide);
        Turret.STOP_LAG_SEC = round(lag * scale, 1000.0);
        Turret.STOP_DECEL = scale > 0.0 ? Math.min(1e6, Math.max(1.0, Math.round(decel / scale))) : 1e6;
        pickBest("HOLD_DEG", HOLD_VALUES, false, false, v -> Turret.HOLD_DEG = v);

        phase = "4/4 KEEP UP";
        Turret.ROBOT_TURN_FF = pickBestFeedforward(true);
        Turret.DRIVE_FF = pickBestFeedforward(false);

        goTo(front(), 3.0, 6.0);
        phase = "FINAL TEST";
        try {
            finalVerdict = compareWithStart();
        } catch (Abort e) {
            if (isStopRequested() || gamepad1.b) throw e;
            restoreStartNumbers();
            finalVerdict = "FINAL TEST FAILED (" + e.getMessage() + "): nothing saved, numbers put back.";
        }
        lines.add(finalVerdict);
        goTo(front(), 3.0, 6.0);
    }

    // ---------------------------------------------------------------- step 0: wiring check

    /** Runs each servo alone and checks it turns the turret left and the angle goes up. Stops the tuner if not. */
    private void selfCheck() {
        double[] delta = new double[4];
        for (int i = 0; i < 4; i++) {
            goTo(front(), 3.0, 6.0);
            pause(0.3);
            double a0 = turret.angle();
            double t0 = now();
            while (now() - t0 < 0.5) {
                check();
                turret.testServo(i, 0.5);
                tick();
                if (Math.abs(turret.angle() - front()) > 60.0) break;   // never near a limit
            }
            turret.stop();
            pause(0.3);
            delta[i] = turret.angle() - a0;
            lines.add(String.format(Locale.US, "Servo %d (turret%d) alone: %+.0f deg", i + 1, i + 1, delta[i]));
            show(true);
        }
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

    // ---------------------------------------------------------------- step 1: friction

    /** Raises the power slowly until the turret moves 1.5 degrees. Returns that power. */
    private double breakaway(int dir) {
        goTo(front(), 3.0, 6.0);
        pause(0.4);
        double start = turret.angle();
        for (double p = 0.03; p <= 0.30; p += 0.005) {
            double stepStart = now();
            while (now() - stepStart < 0.25) {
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

    // ---------------------------------------------------------------- step 2: speed table and slide

    /**
     * Runs the turret across its range at 10 powers each way and times it. Runs up to 0.40 power
     * end by cutting the power and measuring how far it slides; faster runs end by braking.
     */
    private void measureSpeedTable(double startPower) {
        double base = Math.max(0.02, Math.floor((startPower - 0.01) * 200.0) / 200.0);   // just under the start power
        double[] wanted = {base, base + 0.01, base + 0.02, base + 0.035, base + 0.055, base + 0.085,
                0.20, 0.35, 0.60, 1.00};
        List<Double> list = new ArrayList<>();
        for (double p : wanted) {
            p = round(p, 1000.0);
            if (p <= 1.0 && (list.isEmpty() || p > list.get(list.size() - 1) + 0.004)) list.add(p);
        }
        double[] powers = new double[list.size()];
        for (int i = 0; i < powers.length; i++) powers[i] = list.get(i);
        double[] left = new double[powers.length];
        double[] right = new double[powers.length];
        List<double[]> slides = new ArrayList<>();   // {speed, slide distance}
        for (int i = 0; i < powers.length; i++) {
            left[i] = speedRun(powers[i], +1, slides);
            right[i] = speedRun(powers[i], -1, slides);
            lines.add(String.format(Locale.US, "Power %.3f: left %.0f deg/s, right %.0f deg/s", powers[i], left[i], right[i]));
            show(true);
        }
        // More power never means slower: smooth out small timing errors
        for (int i = 1; i < powers.length; i++) {
            left[i] = Math.max(left[i], left[i - 1]);
            right[i] = Math.max(right[i], right[i - 1]);
        }
        double topLeft = left[powers.length - 1], topRight = right[powers.length - 1];
        if (topLeft < 60.0 || topRight < 60.0) {
            throw new Abort(String.format(Locale.US, "top speed only %.0f left / %.0f right deg/s: check the servos", topLeft, topRight));
        }
        for (int i = 0; i < powers.length; i++) { left[i] = Math.round(left[i]); right[i] = Math.round(right[i]); }
        Turret.SPEED_POWERS = powers;
        Turret.SPEED_LEFT = left;
        Turret.SPEED_RIGHT = right;
        Turret.AIM_MAX_SPEED = Math.round(Math.min(300.0, 0.75 * Math.min(topLeft, topRight)));

        // Slide = a * speed + b * speed^2, both at least 0 (least squares)
        double svv = 0, svvv = 0, svvvv = 0, svd = 0, svvd = 0;
        for (double[] s : slides) {
            double v = s[0], d = Math.max(0.0, s[1]);
            svv += v * v; svvv += v * v * v; svvvv += v * v * v * v; svd += v * d; svvd += v * v * d;
        }
        if (slides.size() >= 2 && svv > 0) {
            double det = svv * svvvv - svvv * svvv;
            double a = det > 1e-9 ? (svd * svvvv - svvd * svvv) / det : svd / svv;
            double b = det > 1e-9 ? (svv * svvd - svvv * svd) / det : 0.0;
            if (b < 0) { b = 0.0; a = svd / svv; }
            if (a < 0) { a = 0.0; b = svvd / svvvv; }
            Turret.STOP_LAG_SEC = round(Math.min(1.0, a), 1000.0);
            Turret.STOP_DECEL = b > 1e-7 ? Math.min(1e6, Math.round(1.0 / (2.0 * b))) : 1e6;
            lines.add(String.format(Locale.US, "Slide after cutting power: %.1f deg at 100 deg/s, %.1f deg at 250 deg/s (%d runs)",
                    Turret.stopDistance(100.0), Turret.stopDistance(250.0), slides.size()));
        } else {
            lines.add("Slide not measured (too few runs): STOP_LAG_SEC / STOP_DECEL left as they were.");
        }
    }

    /**
     * Lowest and highest angle the tuner aims at: inside the limits, and outside the overlap where
     * an angle can be reached both ways (there the turret would take the nearer way, not the one
     * the tuner asked for).
     */
    /** The middle of the safe range: where each test starts. */
    private static double front() { return 0.5 * (safeLo() + safeHi()); }

    private static double safeLo() { return Math.max(Turret.minAngle(), Turret.maxAngle() - 360.0) + EDGE_MARGIN_DEG + 5.0; }
    private static double safeHi() { return Math.min(Turret.maxAngle(), Turret.minAngle() + 360.0) - EDGE_MARGIN_DEG - 5.0; }

    /** One run across the range at this power. Returns the speed, adds a slide measurement if it coasted. */
    private double speedRun(double power, int dir, List<double[]> slides) {
        double lo = Turret.minAngle() + EDGE_MARGIN_DEG;
        double hi = Turret.maxAngle() - EDGE_MARGIN_DEG;
        double from = dir > 0 ? safeLo() : safeHi();
        double to = dir > 0 ? safeHi() - 70.0 : safeLo() + 70.0;
        if (dir * (to - from) < 90.0) throw new Abort("the turret's range is too small for the speed runs");
        goTo(from, 3.0, 5.0);
        if (Math.abs(turret.angle() - from) > 10.0) {
            throw new Abort(String.format(Locale.US, "could not get to %.0f deg for a speed run (at %.0f)", from, turret.angle()));
        }
        pause(0.25);
        double start = dir > 0 ? Turret.START_POWER_LEFT : Turret.START_POWER_RIGHT;
        double kick = Math.min(0.30, 2.0 * start);
        List<double[]> samples = new ArrayList<>();   // {time, angle}
        double t0 = now();
        double t = 0.0;
        while (true) {
            check();
            turret.testPower(dir * (power < start && t < 0.15 ? kick : power));
            tick();
            double a = turret.angle();
            t = now() - t0;                       // the time of this angle
            samples.add(new double[]{t, a});
            if (dir * (a - to) >= 0.0 || t > 3.0) break;
        }
        boolean coast = power <= COAST_MAX_POWER;
        if (coast) turret.testPower(0.0);         // cut now: the slide is measured from here
        double tEnd = samples.get(samples.size() - 1)[0];
        double tFrom = Math.min(0.35, 0.5 * tEnd);
        double[] first = null;
        double[] last = samples.get(samples.size() - 1);
        for (double[] s : samples) if (s[0] >= tFrom) { first = s; break; }
        double speed = (first == null || last[0] - first[0] < 0.05) ? 0.0 : Math.abs(last[1] - first[1]) / (last[0] - first[0]);
        // Speed right at the end (last 0.1 s), for the slide
        double[] recent = last;
        for (int i = samples.size() - 1; i >= 0; i--) { if (last[0] - samples.get(i)[0] >= 0.1) { recent = samples.get(i); break; } }
        double endSpeed = last[0] - recent[0] > 0.02 ? Math.abs(last[1] - recent[1]) / (last[0] - recent[0]) : speed;

        double edge = dir > 0 ? hi : lo;
        double cutAngle = turret.angle();
        boolean braked = !coast;
        double tc = now();
        double ref = cutAngle, refT = tc;
        while (now() - tc < 1.5) {
            check();
            double a = turret.angle();
            boolean nearEdge = dir * (edge - a) < 30.0;
            if (braked || nearEdge) {
                braked = true;
                double v = (a - ref) / Math.max(now() - refT, 1e-3);
                turret.testPower(dir * v > 15.0 ? -dir * 0.25 : 0.0);
            } else {
                turret.testPower(0.0);
            }
            tick();
            if (now() - refT >= 0.12) {
                if (Math.abs(turret.angle() - ref) < 0.3) break;   // stopped
                ref = turret.angle();
                refT = now();
            }
        }
        turret.testPower(0.0);
        if (coast && !braked && endSpeed >= 40.0) {
            slides.add(new double[]{endSpeed, dir * (turret.angle() - cutAngle)});
        }
        return speed;
    }

    // ---------------------------------------------------------------- step 3: stops (only with X)

    /** Pushes gently into each hard stop, then sets the limits LIMIT_MARGIN_DEG inside them. */
    private void findLimits(double power) {
        double oldMin = Turret.MIN_ANGLE;
        double oldMax = Turret.MAX_ANGLE;
        turret.stop();   // starts from straight, where the turret was put: the old limits may be wrong
        pause(0.3);
        searchingLimits = true;
        Turret.MIN_ANGLE = -SEARCH_RANGE_DEG;     // wide, so the software limit does not stop it first
        Turret.MAX_ANGLE = SEARCH_RANGE_DEG;
        double left;
        double right;
        try {
            left = driveToStop(+1, power);
            backToStraight(-1);
            right = driveToStop(-1, power);
            backToStraight(+1);
        } catch (Abort e) {
            searchingLimits = false;
            Turret.MIN_ANGLE = oldMin;
            Turret.MAX_ANGLE = oldMax;
            throw e;
        }
        searchingLimits = false;
        double travel = left - right;
        lines.add(String.format(Locale.US, "Hard stops: %.0f right and %.0f left of straight = %.0f deg of travel",
                Turret.STRAIGHT_DEG - right, left - Turret.STRAIGHT_DEG, travel));
        if (travel < 150.0) {
            Turret.MIN_ANGLE = oldMin;
            Turret.MAX_ANGLE = oldMax;
            throw new Abort("the stops are only " + Math.round(travel) + " deg apart: was the turret straight at the start?");
        }
        Turret.MIN_ANGLE = Math.round(right - Turret.STRAIGHT_DEG + LIMIT_MARGIN_DEG);
        Turret.MAX_ANGLE = Math.round(left - Turret.STRAIGHT_DEG - LIMIT_MARGIN_DEG);
        lines.add(String.format(Locale.US, "New limits (until the robot app restarts, NOT saved): MIN_ANGLE %.0f, MAX_ANGLE %.0f",
                Turret.MIN_ANGLE, Turret.MAX_ANGLE));
        goTo(front(), 3.0, 8.0);
    }

    /** Moves one way (testPower, so the wide limits do not matter) until it is within 10 degrees of straight. */
    private void backToStraight(int dir) {
        double t0 = now();
        while (true) {
            check();
            turret.testPower(dir * 0.3);
            tick();
            double a = turret.angle();
            if (dir < 0 ? a <= Turret.STRAIGHT_DEG + 10.0 : a >= Turret.STRAIGHT_DEG - 10.0) break;
            if (now() - t0 > 20.0) {
                turret.testPower(0.0);
                throw new Abort("the turret did not come back from the stop within 20 s");
            }
        }
        turret.testPower(0.0);
        pause(0.5);
    }

    /** Pushes slowly one way until the encoder stops moving for half a second. Returns the angle it stopped at. */
    private double driveToStop(int dir, double power) {
        double t0 = now();
        double refAngle = turret.angle();
        double refT = t0 + 0.4;                 // let it get moving first
        while (true) {
            check();
            turret.testPower(dir * power);
            tick();
            double t = now();
            double angle = turret.angle();
            if (Math.abs(angle - Turret.STRAIGHT_DEG) > SEARCH_RANGE_DEG) {
                turret.testPower(0.0);
                throw new Abort("no hard stop found within " + Math.round(SEARCH_RANGE_DEG) + " deg: check the encoder");
            }
            if (t - t0 > 40.0) {
                turret.testPower(0.0);
                throw new Abort("the turret took more than 40 s to reach a stop");
            }
            if (t >= refT + 0.5) {
                if (Math.abs(angle - refAngle) < 0.7) {
                    turret.testPower(0.0);
                    return angle;
                }
                refAngle = angle;
                refT = t;
            }
        }
    }

    // ---------------------------------------------------------------- step 4: aim

    /**
     * Tries each value (set through setter), keeps the best and returns it. Prints each score and
     * warns if the best is at the end of the list (the low end only if warnLow).
     */
    private double pickBest(String name, double[] values, boolean warnEnds, boolean withSpin, DoubleConsumer setter) {
        double[] costs = new double[values.length];
        for (int i = 0; i < values.length; i++) {
            setter.accept(values[i]);
            costs[i] = evaluate();
            if (withSpin) costs[i] += SPIN_WEIGHT * (runMotion(true, +1.0)[0] + runMotion(true, -1.0)[0]);
            note(name, values[i], costs[i]);
        }
        int bestIndex = bestOf(costs);
        double bestValue = values[bestIndex];
        setter.accept(bestValue);
        if (warnEnds && (bestIndex == 0 || bestIndex == values.length - 1)) {
            lines.add(name + ": best was at the end of the values tried.");
        }
        return bestValue;
    }

    private static int indexOf(double[] values, double v) {
        for (int i = 0; i < values.length; i++) if (values[i] == v) return i;
        return 0;
    }

    /** Seven moves in a row (80, 25 and 8 degrees each way) with the numbers now set. Lower is better. */
    private double evaluate() {
        double[][] moves = {{-40.0, 40.0}, {40.0, -40.0}, {-40.0, -12.5}, {-12.5, 12.5},
                {12.5, -12.5}, {-12.5, -4.5}, {-4.5, -12.5}};
        goTo(-40.0, 3.0, 6.0);
        double total = 0.0;
        for (int r = 0; r < REPEATS; r++) {
            for (double[] m : moves) total += runStep(m[0], m[1]);
        }
        return total / REPEATS;
    }

    /** One move from one angle to another with the numbers now set. Returns its score. */
    private double runStep(double from, double to) {
        double direction = Math.signum(to - from);
        double length = 1.3;
        double t0 = now();
        double overshoot = 0.0;
        double nearSum = 0.0;          // error over time once near: how fast and how cleanly it settles
        double finalSum = 0.0;
        int finalCount = 0;
        int crossings = 0;
        int lastSign = (int) direction;
        double penalty = 0.0;
        double lastT = 0.0;
        Pose goal = spotAt(ROBOT, to);
        while (true) {
            double t = now() - t0;
            if (t >= length) break;
            check();
            turret.update(ROBOT, 0.0, goal, 0.0);
            tick();
            if (handleFault()) { penalty += 100.0; break; }
            double angle = turret.angleAtLastUpdate();
            double error = to - angle;
            double tNow = now() - t0;
            nearSum += Math.min(Math.abs(error), 5.0) * (tNow - lastT);
            lastT = tNow;
            overshoot = Math.max(overshoot, direction * (angle - to));
            if (tNow >= length - 0.3) { finalSum += Math.abs(error); finalCount++; }
            if (Math.abs(error) > 1.0) {
                int sign = (int) Math.signum(error);
                if (sign != lastSign) { crossings++; lastSign = sign; }
            }
        }
        double finalError = finalCount > 0 ? finalSum / finalCount : 10.0;
        return penalty + 4.0 * nearSum + 1.5 * overshoot + 1.5 * finalError + 1.0 * crossings;
    }

    // ---------------------------------------------------------------- step 5: keep up with the robot

    /**
     * The best of scores for values in order, each score blended a little with its neighbours
     * first (1/6, 4/6, 1/6; an end counts itself twice), so one lucky try cannot pick a value
     * whose neighbours are bad.
     */
    private static int bestOf(double[] costs) {
        int best = 0;
        double bestSmooth = Double.MAX_VALUE;
        for (int i = 0; i < costs.length; i++) {
            double before = i > 0 ? costs[i - 1] : costs[i];
            double after = i < costs.length - 1 ? costs[i + 1] : costs[i];
            double smooth = (before + 4.0 * costs[i] + after) / 6.0;
            if (smooth < bestSmooth) { bestSmooth = smooth; best = i; }
        }
        return best;
    }

    /** Tries ROBOT_TURN_FF (spin) or DRIVE_FF (drive) values with pretend motion, both ways. Returns the best. */
    private double pickBestFeedforward(boolean spin) {
        String name = spin ? "ROBOT_TURN_FF" : "DRIVE_FF";
        double[] costs = new double[FF_VALUES.length];
        for (int i = 0; i < FF_VALUES.length; i++) {
            if (spin) Turret.ROBOT_TURN_FF = FF_VALUES[i]; else Turret.DRIVE_FF = FF_VALUES[i];
            costs[i] = runMotion(spin, +1.0)[0] + runMotion(spin, -1.0)[0];
            note(name, FF_VALUES[i], costs[i]);
        }
        int best = bestOf(costs);
        if (best == 0 || best == FF_VALUES.length - 1) lines.add(name + ": best was at the end of the values tried.");
        return FF_VALUES[best];
    }

    /**
     * Pretends the robot spins (90 degrees out and back, up to 140 deg/s) or drives sideways (36 in
     * out and back) with a spot 48 in ahead, over 2 s. Returns {score, average error, worst error}.
     */
    private double[] runMotion(boolean spin, double sign) {
        goTo(front(), 3.0, 6.0);
        pause(0.2);
        Pose spot = spotAt(ROBOT, front());
        double period = 2.0;
        double total = period + 0.6;
        double heading = Math.toRadians(90.0) * sign;
        double sideways = 36.0 * sign;
        double sumSq = 0.0, sumAbs = 0.0, peak = 0.0;
        int count = 0;
        double vx = 0.0, vy = 0.0;
        Pose lastPivot = null;
        double lastT = 0.0;
        double t0 = now();
        double penalty = 0.0;
        Random noise = new Random(11);   // the same noise for every try, so the comparison is fair
        while (true) {
            double t = now() - t0;
            if (t >= total) break;
            check();
            double phaseAngle = t < period ? 2.0 * Math.PI * t / period : 0.0;
            double s = t < period ? (1.0 - Math.cos(phaseAngle)) / 2.0 : 0.0;
            double ds = t < period ? Math.PI / period * Math.sin(phaseAngle) : 0.0;
            Pose pose = spin ? new Pose(ROBOT.x() + POS_NOISE_IN * noise.nextGaussian(), ROBOT.y() + POS_NOISE_IN * noise.nextGaussian(), heading * s)
                             : new Pose(ROBOT.x() + POS_NOISE_IN * noise.nextGaussian(), ROBOT.y() + sideways * s + POS_NOISE_IN * noise.nextGaussian(), 0.0);
            double omega = (spin ? heading * ds : 0.0) + OMEGA_NOISE_RAD * noise.nextGaussian();   // jumpy, like the real one
            Pose pivot = Turret.pivotPose(pose);
            double dt = Math.max(t - lastT, 1e-3);
            if (lastPivot != null) {                                   // smoothed, like the TeleOps
                vx += 0.3 * ((pivot.x() - lastPivot.x()) / dt - vx);
                vy += 0.3 * ((pivot.y() - lastPivot.y()) / dt - vy);
            }
            lastPivot = pivot;
            lastT = t;
            double swing = Turret.goalSwingDegPerSec(pivot.x(), pivot.y(), spot.x(), spot.y(), vx, vy);
            turret.update(pose, omega, spot, swing);
            tick();
            if (handleFault()) { penalty += 100.0; break; }
            double error = turret.targetAngle() - turret.angleAtLastUpdate();   // both from the same moment
            sumSq += error * error;
            sumAbs += Math.abs(error);
            peak = Math.max(peak, Math.abs(error));
            count++;
        }
        double rms = count > 0 ? Math.sqrt(sumSq / count) : 50.0;
        return new double[]{penalty + rms + 0.3 * peak, count > 0 ? sumAbs / count : 50.0, peak};
    }

    // ---------------------------------------------------------------- final test

    /** 20 aims at random spots with the numbers now set. Returns {worst end error, worst overshoot, average settle, faults}. */
    private double[] finalTest() {
        Random random = new Random(7);
        goTo(front(), 3.0, 6.0);
        double current = front();
        double worstFinal = 0.0, worstOvershoot = 0.0, settleSum = 0.0;
        int moves = 20;
        int faultsBefore = faults;
        for (int n = 0; n < moves; n++) {
            double to;
            do {
                to = Math.max(Math.max(-100.0, safeLo()), Math.min(Math.min(100.0, safeHi()),
                        current + (random.nextDouble() * 2.0 - 1.0) * 90.0));
            } while (Math.abs(to - current) < 15.0);
            double direction = Math.signum(to - current);
            Pose goal = spotAt(ROBOT, to);
            double t0 = now();
            double lastOutside = 0.0, overshoot = 0.0, finalSum = 0.0;
            int finalCount = 0;
            while (now() - t0 < 1.8) {
                check();
                turret.update(ROBOT, 0.0, goal, 0.0);
                tick();
                handleFault();
                double t = now() - t0;
                double err = to - turret.angleAtLastUpdate();
                overshoot = Math.max(overshoot, -direction * err);
                if (Math.abs(err) > Turret.ON_TARGET_DEG) lastOutside = t;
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

    private static double finalScore(double[] r) {
        return r[0] + r[1] + 2.0 * r[2] + 100.0 * r[3];
    }

    private static String finalLine(String label, double[] r) {
        return String.format(Locale.US, "%s: worst end error %.1f deg, worst overshoot %.1f deg, average settle %.2f s, faults %.0f",
                label, r[0], r[1], r[2], r[3]);
    }

    /**
     * Final test with the new numbers, then with the numbers it started with. Keeps (and saves) the
     * new ones only if they are not worse.
     */
    private String compareWithStart() {
        int jumpsBefore = jumps;
        double[] tuned = finalTest();
        lines.add(finalLine("FINAL TEST new numbers", tuned));
        String newNumbers = Turret.tuningText();
        double newMin = Turret.MIN_ANGLE, newMax = Turret.MAX_ANGLE;
        Turret.applyTuning(startNumbers);
        double[] old;
        try {
            old = finalTest();
        } finally {
            Turret.applyTuning(newNumbers);
            Turret.MIN_ANGLE = newMin;
            Turret.MAX_ANGLE = newMax;
        }
        lines.add(finalLine("FINAL TEST old numbers", old));

        if (finalScore(tuned) > 1.1 * finalScore(old) + 0.5) {
            Turret.applyTuning(startNumbers);
            addSpinLine("old");
            return "NEW NUMBERS WORSE THAN THE OLD ONES: put back, nothing saved.";
        }
        addSpinLine("new");
        String when = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date());
        String error = Turret.saveTuning(when);
        saved = error == null;
        boolean pass = tuned[0] < Turret.ON_TARGET_DEG && tuned[1] < 5.0 && tuned[3] == 0.0 && jumps == jumpsBefore;
        String verdict = pass ? "PASSED." : "CHECK IT: end error, overshoot, a fault or an encoder jump is too big.";
        return (saved ? "NEW NUMBERS SAVED on the Control Hub (used from now on, also after a restart). "
                      : "NEW NUMBERS KEPT until the robot app restarts, but NOT saved (" + error + "). ") + verdict;
    }

    /** Spins the robot (simulated) both ways with the numbers now in use and reports how far the aim is off. */
    private void addSpinLine(String which) {
        double[] spinL = runMotion(true, +1.0), spinR = runMotion(true, -1.0);
        lines.add(String.format(Locale.US, "While the robot spins (up to 140 deg/s), %s numbers: aim off by %.1f deg on average, worst %.1f deg",
                which, 0.5 * (spinL[1] + spinR[1]), Math.max(spinL[2], spinR[2])));
    }

    // ---------------------------------------------------------------- helpers

    private double now() { return Turret.now() - t0Sec; }

    /** Pulse power for goTo, left and right: grows if a pulse doesn't move the turret, shrinks if it moves too far. */
    private double pulseLeft = Double.NaN, pulseRight = Double.NaN;
    /** How much earlier than planned goTo lets go on a far move, learned from how far it slid past. */
    private double farExtraLeft = 0.0, farExtraRight = 0.0;

    /**
     * Moves the turret to this angle (from the robot's front). It does NOT use the aim numbers,
     * because they are not tuned yet and on a steep servo they make it swing back and forth. Far
     * away it drives at a low power and lets go early; close by it gives short pulses (one loop of
     * just-moving power) and waits for the turret to stop after each. Done when within tolerance
     * and stopped, or close (3x tolerance) after 15 pulses.
     */
    private void goTo(double degrees, double tolerance, double timeoutSeconds) {
        if (Double.isNaN(pulseLeft)) { pulseLeft = Turret.START_POWER_LEFT; pulseRight = Turret.START_POWER_RIGHT; }
        double t0 = now();
        int pulses = 0;
        while (now() - t0 < timeoutSeconds) {
            check();
            if (handleFault()) { tick(); continue; }
            double err = degrees - turret.angle();
            if (Math.abs(err) <= tolerance || (pulses >= 15 && Math.abs(err) <= 3.0 * tolerance)) {
                waitStopped();
                if (Math.abs(degrees - turret.angle()) <= 3.0 * tolerance) break;
                continue;
            }
            double dir = Math.signum(err);
            double pulse = dir > 0 ? pulseLeft : pulseRight;
            if (Math.abs(err) > 20.0) {
                // Far: drive a little above the just-moving power, let go while still well short
                double extra = dir > 0 ? farExtraLeft : farExtraRight;
                double last = turret.angle(), lastT = now();
                while (now() - t0 < timeoutSeconds) {
                    check();
                    double a = turret.angle();
                    double speed = Math.abs(a - last) / Math.max(now() - lastT, 1e-3);
                    last = a;
                    lastT = now();
                    double left = dir * (degrees - a);
                    if (left < 8.0 + 0.08 * speed + extra) break;
                    turret.testPower(dir * Math.min(0.30, pulse + 0.03));
                    tick();
                }
                turret.testPower(0.0);
                waitStopped();
                // Slid past the goal (or within 3 deg of it): let go earlier next time
                double past = dir * (turret.angle() - degrees) + 3.0;
                if (past > 0.0) extra += past;
                else if (past < -15.0) extra = Math.max(0.0, extra - 5.0);   // stopped far short: a bit later
                if (dir > 0) farExtraLeft = extra; else farExtraRight = extra;
                continue;
            }
            // Close: a short pulse, held only until the turret starts to move (a slow servo needs
            // more than one loop), then let it stop
            double before = turret.angle();
            double pulseStart = now();
            while (now() - pulseStart < 0.25 && Math.abs(turret.angle() - before) < 0.3) {
                check();
                turret.testPower(dir * pulse);
                tick();
            }
            turret.testPower(0.0);
            waitStopped();
            pulses++;
            double moved = Math.abs(turret.angle() - before);
            if (moved < 0.3) pulse = Math.min(0.30, pulse + 0.005);          // didn't move: a bit more
            else if (moved > 2.0 * tolerance) pulse = Math.max(0.02, pulse - 0.005);   // too far: a bit less
            if (dir > 0) pulseLeft = pulse; else pulseRight = pulse;
        }
        turret.testPower(0.0);
    }

    /** Power off until the turret has stopped (under 0.2 deg per loop for 3 loops) or 0.6 s. */
    private void waitStopped() {
        double t0 = now();
        double last = turret.angle();
        int still = 0;
        while (now() - t0 < 0.6 && still < 3) {
            check();
            turret.testPower(0.0);
            tick();
            double a = turret.angle();
            still = Math.abs(a - last) < 0.2 ? still + 1 : 0;
            last = a;
        }
    }

    private void restoreStartNumbers() {
        Turret.applyTuning(startNumbers);
        Turret.MIN_ANGLE = startMinAngle;
        Turret.MAX_ANGLE = startMaxAngle;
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

    /**
     * Stops the whole tuner if B is held, STOP is pressed, or the turret is too near a limit. Also
     * watches for encoder jumps.
     */
    private void check() {
        if (isStopRequested()) throw new Abort("STOP pressed");
        if (gamepad1.b) throw new Abort("B held");
        double a = turret.angle();
        double t = now();
        double dt = t - lastT;
        if (!Double.isNaN(lastA) && dt > 1e-4 && dt < 0.06) {
            double step = a - lastA;
            if (!Double.isNaN(lastV) && Math.abs(step - lastV * dt) > JUMP_DEG + 0.5 * JUMP_ACCEL * dt * dt) {
                jumps++;
                if (jumps <= 3) {
                    lines.add(String.format(Locale.US, "ENCODER JUMP: the angle jumped %.1f deg in one loop at %.0f deg. The encoder gear is skipping teeth (one tooth = 6.4 deg)?",
                            step - lastV * dt, a));
                }
                if (jumps >= MAX_JUMPS) {
                    lastA = Double.NaN;
                    throw new Abort(jumps + " encoder jumps: the encoder gear is skipping teeth (or the encoder"
                            + " cable is pulling it out of mesh). Fix that first: no tuning can aim with it.");
                }
            }
            lastV = step / dt;
        } else {
            lastV = Double.NaN;
        }
        lastA = a;
        lastT = t;
        if (!searchingLimits && (a > Turret.maxAngle() - EDGE_MARGIN_DEG || a < Turret.minAngle() + EDGE_MARGIN_DEG)) {
            throw new Abort(String.format(Locale.US, "the turret got too close to a limit (angle %.0f)", a));
        }
    }

    private void pause(double seconds) {
        double t0 = now();
        while (now() - t0 < seconds) {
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

    private static double round(double v, double per) {
        return Math.round(v * per) / per;
    }

    private void note(String name, double value, double cost) {
        lines.add(String.format(Locale.US, "%s %s  score %.1f", name,
                value < 0.01 ? String.format(Locale.US, "%.4f", value) : String.format(Locale.US, "%.2f", value), cost));
        show(true);
    }

    /** End of one loop: updates the screen now and then, and waits so each loop takes LOOP_SEC. */
    private void tick() {
        show(false);
        double wait = LOOP_SEC - (Turret.now() - lastTickSec);
        if (wait > 0.001) WAIT.accept(wait);
        lastTickSec = Turret.now();
    }

    private void show(boolean force) {
        double t = now();
        if (!force && t - lastShow < 0.3) return;
        lastShow = t;
        telemetry.addData("Step", phase);
        telemetry.addData("Turret angle", "%.1f deg from the front, faults %d, encoder jumps %d", turret.angle(), faults, jumps);
        telemetry.addLine("Hold B or press STOP to stop.");
        int to = Math.max(0, lines.size() - scroll);
        int from = Math.max(0, to - SHOW_LINES);
        if (lines.size() > SHOW_LINES) {
            telemetry.addLine(String.format(Locale.US, "Lines %d-%d of %d. D-pad up = earlier, down = later (when done).",
                    from + 1, to, lines.size()));
        }
        for (int i = from; i < to; i++) telemetry.addLine(lines.get(i));
        telemetry.update();
    }

    private String resultText(boolean finished) {
        String core = String.format(Locale.US,
                "AIM_GAIN %.1f, STOP_LAG_SEC %.3f, STOP_DECEL %.0f, AIM_MAX_SPEED %.0f, HOLD_DEG %.1f, ROBOT_TURN_FF %.2f, "
                        + "DRIVE_FF %.2f, START_POWER %.3f / %.3f, STALL_DEADBAND %.2f, MIN_ANGLE %.0f, MAX_ANGLE %.0f, encoder jumps %d",
                Turret.AIM_GAIN, Turret.STOP_LAG_SEC, Turret.STOP_DECEL, Turret.AIM_MAX_SPEED, Turret.HOLD_DEG,
                Turret.ROBOT_TURN_FF, Turret.DRIVE_FF, Turret.START_POWER_LEFT, Turret.START_POWER_RIGHT,
                Turret.STALL_DEADBAND, Turret.MIN_ANGLE, Turret.MAX_ANGLE, jumps);
        if (!finished) return "NOT APPLIED (numbers put back, nothing saved): " + core;
        return (saved ? "RESULT (saved, send to Claude): " : "RESULT (not saved, send to Claude): ") + core;
    }
}
