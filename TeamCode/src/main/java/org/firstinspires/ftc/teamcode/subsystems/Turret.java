package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.util.Range;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Turret: 4 SWYFT continuous-rotation servos (28T) drive the 56T turret gear.
 * A REV Through Bore Encoder V2 on a 26T gear meshes with the turret gear. Its cable goes in the
 * Control Hub's encoder port 3, next to the front-right drive motor, so it is read through that motor
 * (ENCODER_NAME = "fr"): a port has only one name. The turret only READS that count. It never
 * resets it or changes the motor's mode, because that motor drives the robot.
 *
 * Angles are in degrees, 0 = robot forward, positive = counterclockwise (left),
 * matching Pedro's heading convention. The turret's STRAIGHT position (where it starts in auto) points
 * STRAIGHT_DEG from the robot's front: out the right side. The encoder is zeroed there, and the
 * limits (MIN_ANGLE to MAX_ANGLE) are measured from there.
 *
 * How it aims: the servos are far from linear (the turret starts moving at about 0.06 power and
 * is already near 250 deg/s at 0.15), so the turret asks for a SPEED, not a power. It works out
 * how far it would still slide if it stopped pushing now, asks for a speed that brings that spot
 * onto the target, adds the speed that keeps up with the robot turning and driving, and looks the
 * servo power for that speed up in a table the Turret Auto Tuner measured.
 *
 * Safety: if the turret pushes hard without moving (dead encoder, hard stop) or ends up
 * well past its limits (encoder sign wrong), it FAULTS and stops. Press Y to clear.
 */
public class Turret {

    // ---- Hardware geometry ----
    public static double ENCODER_TICKS_PER_REV = 8192.0;   // REV Through Bore V2, quadrature
    public static double TURRET_TEETH = 56.0;
    public static double ENCODER_GEAR_TEETH = 26.0;
    public static double SERVO_GEAR_TEETH = 28.0;
    public static double SERVO_FREE_RPM = 161.0;            // SWYFT CR servo, "Speed" version

    /**
     * Encoder ticks per turret degree. The gears say 8192 * 56/26 / 360 = 49.01; one full turn on the
     * robot (Turret Limits, Dec 2026, tape marks) measured 48.17, 1.7% less. Using the measured one.
     */
    public static double TICKS_PER_DEGREE = 48.17;
    /** Turret top speed at full servo power: 161 RPM * 28/56 = about 483 deg/s. Only the stall check uses it. */
    public static double MAX_DEG_PER_SEC =
            SERVO_FREE_RPM * (SERVO_GEAR_TEETH / TURRET_TEETH) * 360.0 / 60.0;

    /**
     * Name of the motor whose encoder port the turret encoder is plugged into: the Control Hub's
     * port 3, which is the front-right drive motor. Only its encoder count is read.
     */
    public static String ENCODER_NAME = "fr";

    // ---- Directions (TODO: check on the robot) ----
    /** +1 or -1 so that turning the turret LEFT makes the angle go UP. */
    public static int ENCODER_SIGN = 1;
    /**
     * One direction for ALL four servos, so they always spin the same way and never fight.
     * Flip it if positive power turns the turret RIGHT instead of LEFT.
     * REVERSE: the team saw FORWARD turn the turret the wrong way on the robot.
     */
    public static DcMotorSimple.Direction SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;

    /**
     * Where the turret points when it's straight (its zero, where it starts in auto), degrees from the robot's front,
     * counterclockwise positive. -90 = out the right side. Both autos start with the robot sideways
     * along the wall and the turret straight, so it faces the HIVE (88 to 90 degrees to the right
     * there). The no-turret versions hold the turret here too (HeadingAim.SHOOTER_FACING_DEG).
     */
    public static double STRAIGHT_DEG = -90.0;

    // ---- Limits, measured from STRAIGHT (out the robot's right side). The Turret Auto Tuner found
    // the hard stops 277 degrees clockwise and 195 counterclockwise of straight (472 in all, Dec 2026,
    // turret zeroed out the real right side, old 49.01 scale). The team set these with the Turret
    // Limits OpMode (Dec 2026), in the measured 48.17 scale: -236 and 180; then the team asked for
    // them 10 degrees shorter on each side: -226 and 170.
    // A limits file saved by that OpMode wins over these. From the robot's front that's -316 to +80:
    // more than a full turn (396), so every direction can be reached; for directions about 44 to 80
    // degrees left of the front the turret can go either way and picks the nearer one; it only wraps
    // when the goal leaves that overlap. ----
    public static double MIN_ANGLE = -226.0;
    public static double MAX_ANGLE = 170.0;
    /**
     * At the wrap point the turret holds at the limit (not on target, so no shot) until the goal is
     * this far past it, then swings round. Stops it swinging a full turn back and forth when the
     * goal sits right behind the robot.
     */
    public static double WRAP_HYSTERESIS_DEG = 10.0;

    /** Turret pivot position relative to robot center, inches (forward, left). Robot v9-solar: 47.9 mm forward, 0 left. */
    public static double PIVOT_FORWARD_IN = 47.9 / 25.4;
    public static double PIVOT_LEFT_IN = 0.0;

    // ---- Aiming. The Turret Auto Tuner measures these and saves them on the Control Hub
    // (TUNING_FILE_NAME); a saved file wins over the numbers here (see loadTuning). ----
    /**
     * Speed table: the turret's speed (deg/s) at each servo power, turning left and turning right.
     * The aim asks for a speed and this table gives the power. These are estimates from the first
     * tuner runs (0.06 to start moving, about 250 deg/s at 0.15 and 295 at 0.25) until the Auto
     * Tuner measures the real table.
     */
    public static double[] SPEED_POWERS = {0.06, 0.07, 0.09, 0.12, 0.15, 0.25, 0.50, 1.00};
    public static double[] SPEED_LEFT   = {3.0, 30.0, 100.0, 190.0, 250.0, 295.0, 420.0, 483.0};
    public static double[] SPEED_RIGHT  = {3.0, 30.0, 100.0, 190.0, 250.0, 295.0, 420.0, 483.0};
    /** Power that gets the turret moving from standing still, each way (measured 0.065 left, 0.055 right). */
    public static double START_POWER_LEFT = 0.065;
    public static double START_POWER_RIGHT = 0.055;
    /**
     * How far the turret slides after it stops pushing, measured by the Auto Tuner:
     * speed * STOP_LAG_SEC + speed^2 / (2 * STOP_DECEL). The aim slows down early by this much,
     * which is what stops it overshooting.
     */
    public static double STOP_LAG_SEC = 0.06;
    public static double STOP_DECEL = 3000.0;    // deg/s^2
    /**
     * Speed asked for per degree still to go after the slide, deg/s per degree. This is the turret's
     * "P": higher = snappier, too high = it pushes hard and buzzes. Was 8; the team's mentor saw the
     * servos stalling and thought it was too much, so now 4.
     */
    public static double AIM_GAIN = 4.0;
    /** The most AIM_GAIN can be, even if the Auto Tuner saved a bigger one in its file. */
    public static double AIM_GAIN_CAP = 4.0;
    /** Top speed asked for when swinging to a new aim, deg/s (on top of keeping up with the robot). */
    public static double AIM_MAX_SPEED = 240.0;
    /** Extra power per deg/s that the turret is slower than asked for (covers small table errors). 0 = off. */
    public static double SPEED_FIX = 0.0;
    /** Closer than this, with the aim and the turret both still: servos off, so it sits still instead of buzzing. */
    public static double HOLD_DEG = 1.0;

    /** Coast (no push) when the turret is already moving at the aim fast enough to slide onto it. */
    public static boolean COAST_IN = true;
    /**
     * Last few degrees: closer than NUDGE_DEG and nearly still, the turret gets short pushes
     * (NUDGE_ON_SEC at START_POWER, then NUDGE_WAIT_SEC off to stop and look) instead of a steady
     * push, which jumps past the aim and wobbles. 0 = off.
     */
    public static double NUDGE_DEG = 8.0;
    public static double NUDGE_ON_SEC = 0.02;
    public static double NUDGE_WAIT_SEC = 0.10;
    /**
     * The nudge learns: one that moved less than 40% of the way (or NUDGE_MOVED_DEG) makes the next 1.5x longer (up to
     * NUDGE_ON_MAX_SEC) and NUDGE_BOOST_STEP stronger (up to UNSTICK_MAX); one that went past the
     * aim makes the next shorter (down to NUDGE_ON_MIN_SEC).
     */
    public static double NUDGE_MOVED_DEG = 0.3;
    public static double NUDGE_ON_MIN_SEC = 0.01;
    public static double NUDGE_ON_MAX_SEC = 0.15;
    public static double NUDGE_BOOST_STEP = 0.01;
    /** Below this speed (deg/s) the turret counts as standing still and gets START_POWER to break free. */
    public static double STANDING_DEG_PER_SEC = 4.0;
    /**
     * Unstick: if the turret stands still off target (outside HOLD_DEG) for UNSTICK_AFTER_SEC, it
     * pushes harder, UNSTICK_RATE more power per second, at most UNSTICK_MAX more, until it moves.
     * This gets it past a stiff spot or a pulling cable, where START_POWER isn't enough. The extra
     * goes back to 0 the moment the turret moves. 0 = off.
     */
    public static double UNSTICK_AFTER_SEC = 0.10;
    public static double UNSTICK_RATE = 0.15;
    public static double UNSTICK_MAX = 0.05;
    /**
     * Rest: if the servos push but the turret hasn't moved REST_MIN_DEG for REST_AFTER_SEC (pushing
     * on a hard stop, or jammed), the servos turn off for REST_SEC, then try again. Each rest in a
     * row at the same spot is twice as long, up to REST_MAX_SEC. A rest ends at once if the aim
     * wants to turn the other way. So the servos never sit stalled. 0 = off.
     */
    public static double REST_AFTER_SEC = 0.75;
    public static double REST_SEC = 0.5;
    public static double REST_MAX_SEC = 3.0;
    public static double REST_MIN_DEG = 1.0;
    /**
     * Keep up while the robot spins. 1.0 = exactly the robot's turn rate (the speed table turns it
     * into the right power). Raise it a little if the turret trails while the robot turns.
     */
    public static double ROBOT_TURN_FF = 1.0;
    /**
     * Keep up while the robot DRIVES (not just turns): driving past the HIVE swings the direction to
     * the goal, about 86 deg/s at 60 in/s sideways, 40 in away. 1.0 = exactly that swing.
     */
    public static double DRIVE_FF = 1.0;
    /** The drive feedforward treats the goal as at least this far away (the swing grows fast up close). */
    public static double DRIVE_FF_MIN_DISTANCE_IN = 24.0;
    public static double MAX_POWER = 1.0;
    public static double ON_TARGET_DEG = 2.0;
    /** Once settled on target with everything still, it moves again only past this, degrees (see update). */
    public static double SETTLED_DEG = 2.0;
    private boolean settled = false;
    public static double TRIM_STEP_DEG = 5.0;       // driver's D-pad: big steps
    public static double FINE_TRIM_STEP_DEG = 1.0;  // operator's bumpers: small steps

    // ---- Fault detection ----
    // Stall: the power sent should have moved the turret STALL_EXPECTED_DEG by now, but the
    // encoder moved less than STALL_MIN_DEG (and at least STALL_TIME_SEC has passed).
    /** Powers up to this never count as a stall. The turret starts moving at about 0.06; this is higher so friction near the target does not set off a false alarm. */
    public static double STALL_DEADBAND = 0.13;
    public static double STALL_EXPECTED_DEG = 20.0;
    public static double STALL_TIME_SEC = 0.5;
    public static double STALL_MIN_DEG = 1.0;
    /**
     * Runaway (a wrong ENCODER_SIGN or servo direction): more than RUNAWAY_MARGIN_DEG past a limit
     * AND still moving further out (faster than RUNAWAY_DEG_PER_SEC) while the code pushes it back,
     * for RUNAWAY_SEC. Just being past a limit is not a fault: the real stops are further out than
     * the limits (about 51 past the right one, 25 past the left), so a bump, a hand turn in INIT or
     * a slightly-off zero can put it there; the turret just drives back inside. More than
     * RUNAWAY_FAR_DEG past a limit (beyond any real stop) is always a fault: the zero is badly off.
     */
    public static double RUNAWAY_MARGIN_DEG = 20.0;
    public static double RUNAWAY_DEG_PER_SEC = 30.0;
    public static double RUNAWAY_SEC = 0.3;
    public static double RUNAWAY_FAR_DEG = 90.0;

    private final CRServo[] servos = new CRServo[4];
    private final DcMotorEx encoder;
    private double lastLoopSec;
    private double stallStartSec;

    private double targetAngle = STRAIGHT_DEG;
    private double trim = 0.0;
    private double angleAim = 0.0;   // from shooting/AngleTable, set every loop
    private double lastAngle = STRAIGHT_DEG;
    private double lastPower = Double.NaN;
    private boolean reachable = true;
    private double stallStartAngle = 0.0;
    private double stallExpectedDeg = 0.0;
    private boolean started = false;
    private String fault = null;
    /**
     * Encoder count when the turret was zeroed (straight). Static, so TeleOp keeps auto's zero; it
     * starts again at 0 when the robot app restarts, and so does OpModeStorage.turretHomed.
     */
    private static int zeroCount = 0;

    /**
     * Seconds from a steady clock. Only a laptop test replaces it, to run faster than real time.
     */
    public static DoubleSupplier CLOCK = () -> System.nanoTime() * 1e-9;

    public static double now() { return CLOCK.getAsDouble(); }

    public Turret(HardwareMap hardwareMap, boolean zeroEncoder) {
        loadTuning();
        loadLimits();
        for (int i = 0; i < servos.length; i++) {
            servos[i] = hardwareMap.get(CRServo.class, "turret" + (i + 1));   // turret1, turret2: Control Hub servo ports 4, 2. turret3, turret4: Expansion Hub 2, 4
            servos[i].setDirection(SERVO_DIRECTION);   // same for all four
        }
        // The encoder is plugged into a drive motor's encoder port: read its count, never touch the motor.
        encoder = hardwareMap.get(DcMotorEx.class, ENCODER_NAME);
        if (zeroEncoder) zero();
        lastLoopSec = now();
    }

    /** Call only with the turret straight (out the right side, STRAIGHT_DEG). Also clears a fault. */
    public void zero() {
        zeroCount = rawCount();   // remembered, not a hardware reset: that would upset the drive motor
        targetAngle = STRAIGHT_DEG;
        trim = 0.0;
        lastAngle = STRAIGHT_DEG;
        resetStall(STRAIGHT_DEG);
        fault = null;
    }

    /** Turret direction, degrees from the robot's front (counterclockwise positive). */
    public double angle() {
        return STRAIGHT_DEG + ENCODER_SIGN * (rawCount() - zeroCount) / TICKS_PER_DEGREE;
    }

    /** The encoder's count, for telemetry (direction-corrected like {@link #angle()}). */
    public int encoderCount() { return rawCount(); }

    /** Counts moved since the turret was zeroed (straight). */
    public int countsFromZero() { return rawCount() - zeroCount; }

    /** One line for INIT telemetry: the encoder count, counts from zero and the angle from straight. */
    public String encoderLine() {
        return String.format(java.util.Locale.US, "count %d  (%+d from zero)  =  %.1f° from straight (limits %.0f to %.0f)",
                encoderCount(), countsFromZero(), angle() - STRAIGHT_DEG, MIN_ANGLE, MAX_ANGLE);
    }

    /**
     * The encoder's own count. The SDK flips a motor's count when the motor is set to REVERSE, and
     * Pedro reverses the left drive motors, so undo that: the turret's direction must not change if
     * someone flips the drive motor.
     */
    private int rawCount() {
        int count = encoder.getCurrentPosition();
        return encoder.getDirection() == DcMotorSimple.Direction.REVERSE ? -count : count;
    }

    /** Lowest and highest angle the turret may reach, degrees from the robot's front. */
    public static double minAngle() { return STRAIGHT_DEG + MIN_ANGLE; }
    public static double maxAngle() { return STRAIGHT_DEG + MAX_ANGLE; }

    /** Clear a fault so the turret starts tracking again (Y button). */
    public void clearFault() {
        double now = angle();
        lastAngle = now;
        resetStall(now);
        fault = null;
    }

    /** Shift the aim left (positive) or right (negative) by this many degrees. */
    public void adjustTrim(double degrees) { trim += degrees; }
    public double trim() { return trim; }
    /** Extra aim from the shot angle table (shooting/AngleTable), degrees; added like the trim. */
    public void setAngleAim(double degrees) { angleAim = Double.isFinite(degrees) ? degrees : 0.0; }
    public double angleAim() { return angleAim; }
    /** Put the driver's trim into the angle table's number and clear it (Distance Table Tuner, X). */
    public void clearTrim() { trim = 0.0; }

    public double targetAngle() { return targetAngle; }

    /** The angle the last update() read, at the same moment as its target (for tests). */
    public double angleAtLastUpdate() { return lastAngle; }

    /** Null when healthy, otherwise why the turret stopped itself. */
    public String fault() { return fault; }

    /** Aimed well enough to shoot. False while the goal is outside the turret's range. */
    public boolean onTarget() {
        return fault == null
                && reachable
                && Math.abs(targetAngle - angle()) <= ON_TARGET_DEG;
    }

    /** Field position of the turret pivot. */
    public static Pose pivotPose(Pose robot) {
        double c = Math.cos(robot.heading()), s = Math.sin(robot.heading());
        return new Pose(
                robot.x() + PIVOT_FORWARD_IN * c - PIVOT_LEFT_IN * s,
                robot.y() + PIVOT_FORWARD_IN * s + PIVOT_LEFT_IN * c,
                robot.heading());
    }

    public static double distanceToGoal(Pose robot, Pose goal) {
        Pose pivot = pivotPose(robot);
        return Math.hypot(goal.x() - pivot.x(), goal.y() - pivot.y());
    }

    /** Same as the full update, for a robot that isn't driving (no drive feedforward). */
    public void update(Pose robot, double robotOmega, Pose goal) {
        update(robot, robotOmega, goal, 0.0);
    }

    /**
     * Call every loop. The turret always tracks the goal.
     * @param robot        current robot pose (Pedro, radians)
     * @param robotOmega   robot turn rate, rad/s (counterclockwise positive)
     * @param goal         point to aim at
     * @param aimRateDegPerSec how fast the aim direction turns on the field because the robot
     *                         drives, deg/s (ShotCalculator.Solution.aimRateDegPerSec)
     */
    public void update(Pose robot, double robotOmega, Pose goal, double aimRateDegPerSec) {
        double current = angle();
        if (!started) {
            // INIT may have lasted a long time: start the timers and history fresh
            started = true;
            lastLoopSec = now();
            lastAngle = current;
            resetStall(current);
            pushSinceSec = now();
            pushStartAngle = current;
        }
        double t = now();
        double dt = Math.max(t - lastLoopSec, 1e-3);
        lastLoopSec = t;
        double velocity = (current - lastAngle) / dt;
        lastAngle = current;

        double past = Math.max(current - maxAngle(), minAngle() - current);   // > 0 = outside the limits
        double outward = current > maxAngle() ? velocity : -velocity;          // > 0 = moving further out
        boolean pushedBack = current > maxAngle() ? lastAimPower < 0 : lastAimPower > 0;
        if (past > RUNAWAY_MARGIN_DEG && outward > RUNAWAY_DEG_PER_SEC && pushedBack) {
            wrongWaySec += Math.min(dt, 0.05);
        } else {
            wrongWaySec = 0.0;
        }
        if (fault == null && wrongWaySec > RUNAWAY_SEC) {
            fault = String.format(java.util.Locale.US,
                    "runs away past its limit (angle %.0f, limits %.0f to %.0f): pushing it back makes it go"
                            + " further out. Check ENCODER_SIGN / servo directions", current, minAngle(), maxAngle());
        } else if (fault == null && past > RUNAWAY_FAR_DEG) {
            fault = String.format(java.util.Locale.US,
                    "far past its limit (angle %.0f, limits %.0f to %.0f): the zero is off. Point it straight"
                            + " (out the right side) and hold RS 1 s to re-zero", current, minAngle(), maxAngle());
        }
        outsideLimits = past > 0.0;
        if (fault != null) {
            setPower(0.0);
            return;
        }

        Pose pivot = pivotPose(robot);
        double fieldAngle = Math.atan2(goal.y() - pivot.y(), goal.x() - pivot.x());
        double desired = Math.toDegrees(Angle.normalizeSigned(fieldAngle - robot.heading())) + trim + angleAim;
        targetAngle = chooseAimAngle(desired, current);
        // Stopwatch for the driver's screen: how long the last aim took, from more than 5 deg off
        double aimErr = Math.abs(targetAngle - current);
        if (Double.isNaN(aimStartSec) && aimErr > 5.0) { aimStartSec = t; aimFromDeg = aimErr; }
        if (!Double.isNaN(aimStartSec) && aimErr <= ON_TARGET_DEG) {
            lastAimSec = t - aimStartSec;
            lastAimFromDeg = aimFromDeg;
            aimStartSec = Double.NaN;
        }

        double power = controlPower(targetAngle - current, velocity, robotOmega, aimRateDegPerSec, reachable,
                Math.min(dt, 0.05));

        // Never push further past a limit
        if ((power > 0 && current >= maxAngle()) || (power < 0 && current <= minAngle())) {
            power = 0.0;
        }
        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        // Settled: the robot and the aim are still and the turret got within HOLD_DEG. Then it
        // doesn't move again until it's more than SETTLED_DEG off. The team saw it re-aim by itself
        // while sitting and shooting: a ball's kick or the flywheel's shaking moves the reading a
        // degree or so, and the old 1 degree dead zone answered every time. It still tracks: any
        // robot movement or a real knock past SETTLED_DEG and it aims again straight away.
        boolean still = Math.abs(Math.toDegrees(robotOmega)) < STANDING_DEG_PER_SEC
                && Math.abs(aimRateDegPerSec) < STANDING_DEG_PER_SEC
                && Math.abs(velocity) < STANDING_DEG_PER_SEC;
        if (!still || !reachable || Math.abs(targetAngle - current) > SETTLED_DEG) settled = false;
        else if (Math.abs(targetAngle - current) <= HOLD_DEG) settled = true;
        double err = targetAngle - current;
        if (settled) {
            power = 0.0;
            stuckSec = 0.0;
            unstick = 0.0;
            nudgeUntilSec = Math.min(nudgeUntilSec, t);
        } else {
            // Unstick: standing still off target, so push a little harder each loop until it moves
                if (Math.abs(err) > HOLD_DEG && Math.abs(velocity) < STANDING_DEG_PER_SEC
                    && (power == 0.0 || Math.signum(power) == Math.signum(err))) {
                double step = Math.min(dt, 0.05);   // a long gap (after a pause) doesn't count as stuck
                stuckSec += step;
                if (stuckSec > UNSTICK_AFTER_SEC) unstick = Math.min(UNSTICK_MAX, unstick + UNSTICK_RATE * step);
            } else {
                stuckSec = 0.0;
                unstick = 0.0;
            }
            if (unstick > 0.0) {
                power = Math.copySign(Math.min(MAX_POWER, Math.abs(power) + unstick), err);
                if ((power > 0 && current >= maxAngle()) || (power < 0 && current <= minAngle())) power = 0.0;
            }

            // Nudge: a few degrees off and nearly still. The servos can't turn slowly (once they break
            // free they jump to over 100 deg/s), so a steady push here overshoots and it wobbles.
            // Instead: one short push, let go, wait for it to stop, look again.
            boolean nudgeZone = NUDGE_DEG > 0.0 && Math.abs(err) < NUDGE_DEG
                    && Math.abs(Math.toDegrees(robotOmega)) < STANDING_DEG_PER_SEC
                    && Math.abs(aimRateDegPerSec) < STANDING_DEG_PER_SEC;
            boolean nudgeable = nudgeZone && Math.abs(err) > HOLD_DEG && Math.abs(velocity) < STANDING_DEG_PER_SEC;
            if (t < nudgeUntilSec && Math.signum(err) != nudgeDir) {
                nudgeUntilSec = t;   // already past the aim: stop pushing
            }
            if (t < nudgeUntilSec) {
                power = nudgePower();
            } else if (t < nudgeWaitUntilSec && Math.abs(err) < NUDGE_DEG) {
                power = 0.0;
            } else if (nudgeable) {
                // Learn from the last nudge: didn't move = push longer and harder; went past = shorter.
                if (nudgeDir != 0.0 && t - nudgeWaitUntilSec < 0.5) {
                    double moved = Math.abs(current - nudgeStartAngle);
                    if (moved < Math.max(NUDGE_MOVED_DEG, 0.4 * nudgeStartErr)) {
                        nudgeOnSec = Math.min(NUDGE_ON_MAX_SEC, nudgeOnSec * 1.5);
                        nudgeBoost = Math.min(UNSTICK_MAX, nudgeBoost + NUDGE_BOOST_STEP);
                    } else if (Math.signum(err) != nudgeDir && Math.abs(err) > HOLD_DEG) {
                        nudgeOnSec = Math.max(NUDGE_ON_MIN_SEC, nudgeOnSec * 0.5);
                        nudgeBoost *= 0.5;
                    }
                }
                nudgeDir = Math.signum(err);
                nudgeStartAngle = current;
                nudgeStartErr = Math.abs(err);
                nudgeUntilSec = t + nudgeOnSec;
                nudgeWaitUntilSec = nudgeUntilSec + NUDGE_WAIT_SEC;
                power = nudgePower();
                nudges++;
            } else if (nudgeZone && (Math.abs(velocity) >= STANDING_DEG_PER_SEC || Math.abs(err) <= HOLD_DEG)) {
                power = 0.0;   // still sliding from the last push (or close enough): let it stop first
            }
            if ((power > 0 && current >= maxAngle()) || (power < 0 && current <= minAngle())) power = 0.0;

        }

        // Rest: pushing but not moving for too long = stalled. Turn off for a moment, then try again.
        if (t < restUntilSec && power != 0.0 && Math.signum(power) != restDir) {
            restUntilSec = t;   // the aim wants the other way: stop resting
            restsInARow = 0;
        }
        if (t < restUntilSec) {
            power = 0.0;
            pushSinceSec = t;
            pushStartAngle = current;
        } else if (power == 0.0 || Math.abs(current - pushStartAngle) >= REST_MIN_DEG) {
            if (Math.abs(current - pushStartAngle) >= REST_MIN_DEG) restsInARow = 0;
            pushSinceSec = t;
            pushStartAngle = current;
        } else if (REST_AFTER_SEC > 0.0 && t - pushSinceSec > REST_AFTER_SEC) {
            restDir = Math.signum(power);
            restUntilSec = t + Math.min(REST_MAX_SEC, REST_SEC * Math.pow(2.0, restsInARow));
            restsInARow++;
            resting++;
            power = 0.0;
            stuckSec = 0.0;
            unstick = 0.0;
        }

        checkStall(current, power, dt);
        lastAimPower = fault == null ? power : 0.0;
        setPower(lastAimPower);
    }

    private double lastAimPower = 0.0, wrongWaySec = 0.0;
    private boolean outsideLimits = false;
    /** True when the turret is past a limit (it drives back inside by itself). */
    public boolean isOutsideLimits() { return outsideLimits; }

    private double stuckSec = 0.0, unstick = 0.0;
    private double nudgeUntilSec = -1.0, nudgeWaitUntilSec = -1.0, nudgeDir = 0.0, nudgeStartAngle = 0.0, nudgeStartErr = 0.0;
    private double nudgeOnSec = NUDGE_ON_SEC, nudgeBoost = 0.0;

    private double nudgePower() {
        return nudgeDir * ((nudgeDir > 0 ? START_POWER_LEFT : START_POWER_RIGHT) + nudgeBoost);
    }
    private int nudges = 0;

    /** How many short final pushes (nudges) the turret has made, for telemetry and tests. */
    public int nudgeCount() { return nudges; }
    private double aimStartSec = Double.NaN, aimFromDeg = 0.0, lastAimSec = Double.NaN, lastAimFromDeg = 0.0;
    /** How long the last aim took (s), from more than 5 deg off to on target; NaN before the first. */
    public double lastAimSec() { return lastAimSec; }
    /** How far off that aim started, degrees. */
    public double lastAimFromDeg() { return lastAimFromDeg; }
    /** Seconds the aim in progress has taken so far, NaN if on target. */
    public double aimingForSec() { return Double.isNaN(aimStartSec) ? Double.NaN : now() - aimStartSec; }
    private double pushSinceSec = 0.0, pushStartAngle = 0.0, restUntilSec = 0.0;
    private int resting = 0, restsInARow = 0;
    private double restDir = 0.0;
    /** How many times the servos rested because they were stalled (shown on the Driver Station). */
    public int restCount() { return resting; }
    public boolean isResting() { return now() < restUntilSec; }

    /**
     * The turret's control law, with no hardware (so it can be tested on a laptop). Servo power,
     * before the limit check and clipping:
     *   1. follow = the turret speed that keeps the aim while the robot turns and drives.
     *   2. closing = how much faster than that the turret is moving now.
     *   3. Where the error would end up if the turret stopped catching up now: it slides
     *      stopDistance(closing) further, plus one loop more because the next power only comes a
     *      loop later. Asking for speed on THAT error is what stops the overshoot.
     *   4. Ask for follow + AIM_GAIN * that error (at most AIM_MAX_SPEED), then turn the speed into
     *      a power with the speed table. Standing still, it gets at least START_POWER to break free.
     * @param error            target angle minus turret angle, degrees
     * @param turretDegPerSec  turret speed, degrees per second
     * @param robotOmega       robot turn rate, rad/s (counterclockwise positive)
     * @param aimRateDegPerSec how fast the aim direction turns on the field because the robot
     *                         drives, deg/s
     * @param loopSec          how long one loop takes, seconds
     */
    public static double controlPower(double error, double turretDegPerSec, double robotOmega,
                                      double aimRateDegPerSec, boolean reachable, double loopSec) {
        double follow = reachable ? DRIVE_FF * aimRateDegPerSec - ROBOT_TURN_FF * Math.toDegrees(robotOmega) : 0.0;
        double closing = turretDegPerSec - follow;
        if (Math.abs(error) < HOLD_DEG && Math.abs(follow) < STANDING_DEG_PER_SEC
                && Math.abs(turretDegPerSec) < 30.0) {
            return 0.0;   // close enough and nothing to keep up with: sit still
        }
        double slide = stopDistance(Math.abs(closing)) + Math.abs(closing) * loopSec;
        double afterSlide = error - Math.copySign(slide, closing);
        double catchUp = Range.clip(AIM_GAIN * afterSlide, -AIM_MAX_SPEED, AIM_MAX_SPEED);
        if (COAST_IN && Math.abs(closing) >= STANDING_DEG_PER_SEC && Math.signum(closing) == Math.signum(error)
                && Math.signum(afterSlide) != Math.signum(error)) {
            // Moving toward the aim and it will slide far enough on its own: let go and coast.
            // Pushing back here only makes it bounce off the far side (the wobble).
            return powerForSpeed(follow, false);
        }
        double want = follow + catchUp;
        boolean standing = Math.abs(turretDegPerSec) < STANDING_DEG_PER_SEC;
        return powerForSpeed(want, standing) + SPEED_FIX * (want - turretDegPerSec);
    }

    /** How far the turret slides after it stops pushing at this speed (deg/s), degrees. */
    public static double stopDistance(double degPerSec) {
        double v = Math.abs(degPerSec);
        return v * STOP_LAG_SEC + v * v / (2.0 * Math.max(STOP_DECEL, 1.0));
    }

    /**
     * The servo power for a turret speed (deg/s, positive = left), from the speed table. Slower than
     * the table's first speed: a share of the first power, or START_POWER if the turret is standing
     * still (it needs that much to break free). No hardware: checked on a laptop.
     */
    public static double powerForSpeed(double degPerSec, boolean standing) {
        if (degPerSec == 0.0) return 0.0;
        double[] speeds = degPerSec > 0 ? SPEED_LEFT : SPEED_RIGHT;
        double start = degPerSec > 0 ? START_POWER_LEFT : START_POWER_RIGHT;
        double s = Math.abs(degPerSec);
        int n = Math.min(SPEED_POWERS.length, speeds.length);
        double p;
        if (n == 0) {
            p = start;
        } else if (s <= speeds[0]) {
            p = speeds[0] > 0.0 ? SPEED_POWERS[0] * s / speeds[0] : SPEED_POWERS[0];
        } else {
            p = SPEED_POWERS[n - 1];
            for (int i = 0; i < n - 1; i++) {
                if (s <= speeds[i + 1]) {
                    double span = speeds[i + 1] - speeds[i];
                    p = span > 1e-9 ? SPEED_POWERS[i] + (SPEED_POWERS[i + 1] - SPEED_POWERS[i]) * (s - speeds[i]) / span
                                    : SPEED_POWERS[i];
                    break;
                }
            }
        }
        if (standing) p = Math.max(p, start);
        return Math.copySign(Math.min(p, 1.0), degPerSec);
    }

    // ---- Saved tuning (written by the Turret Auto Tuner) ----

    public static final String TUNING_FILE_NAME = "turret_tuning.txt";
    /** Laptop tests only: where the file is. Null = the Control Hub's FIRST folder. */
    public static File tuningFileOverride = null;
    private static boolean tuningLoaded = false;
    private static String tuningNote = "numbers in Turret.java (no saved tuning)";

    /** Which numbers the turret is using, for telemetry. */
    public static String tuningNote() { return tuningNote; }

    public static File tuningFile() {
        if (tuningFileOverride != null) return tuningFileOverride;
        try {
            return new File(org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER, TUNING_FILE_NAME);
        } catch (Throwable t) {
            return new File("/sdcard/FIRST", TUNING_FILE_NAME);
        }
    }

    /** The aiming numbers as text, one "NAME value" per line (the saved file's format). */
    public static String tuningText() {
        return "SPEED_POWERS " + list(SPEED_POWERS) + "\n"
                + "SPEED_LEFT " + list(SPEED_LEFT) + "\n"
                + "SPEED_RIGHT " + list(SPEED_RIGHT) + "\n"
                + String.format(Locale.US,
                "START_POWER_LEFT %.3f%nSTART_POWER_RIGHT %.3f%nSTOP_LAG_SEC %.3f%nSTOP_DECEL %.0f%n"
                        + "AIM_GAIN %.1f%nAIM_MAX_SPEED %.0f%nSPEED_FIX %.5f%nHOLD_DEG %.2f%nROBOT_TURN_FF %.2f%nDRIVE_FF %.2f%nSTALL_DEADBAND %.2f%n",
                START_POWER_LEFT, START_POWER_RIGHT, STOP_LAG_SEC, STOP_DECEL, AIM_GAIN, AIM_MAX_SPEED,
                SPEED_FIX, HOLD_DEG, ROBOT_TURN_FF, DRIVE_FF, STALL_DEADBAND);
    }

    private static String list(double[] values) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < values.length; i++) {
            if (i > 0) b.append(',');
            b.append(String.format(Locale.US, values[i] < 1.0 ? "%.3f" : "%.0f", values[i]));
        }
        return b.toString();
    }

    /** Saves the aiming numbers on the Control Hub. Returns null if it worked, else why not. */
    public static String saveTuning(String when) {
        try {
            File f = tuningFile();
            File dir = f.getParentFile();
            if (dir != null && !dir.isDirectory() && !dir.mkdirs()) return "cannot make " + dir;
            // plain java.io: the Control Hub's Android is too old for java.nio.file
            try (OutputStream out = new FileOutputStream(f)) {
                out.write(("# Turret Auto Tuner, " + when + "\n" + tuningText()).getBytes(StandardCharsets.UTF_8));
            }
            tuningNote = "Auto Tuner numbers, " + when;
            return null;
        } catch (Throwable t) {
            return t.toString();
        }
    }

    /** Deletes the saved file (back to the numbers in Turret.java at the next robot app restart). */
    public static boolean deleteTuning() {
        File f = tuningFile();
        return !f.exists() || f.delete();
    }

    /**
     * Reads the saved file once (the first time a Turret is made). A file with anything odd in it is
     * ignored as a whole, so a bad file can never half-change the numbers.
     */
    public static synchronized void loadTuning() {
        if (tuningLoaded) return;
        tuningLoaded = true;
        File f = tuningFile();
        try {
            if (!f.exists()) return;
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            try (InputStream in = new FileInputStream(f)) {
                byte[] buffer = new byte[1024];
                for (int n; (n = in.read(buffer)) > 0; ) bytes.write(buffer, 0, n);
            }
            String text = new String(bytes.toByteArray(), StandardCharsets.UTF_8);
            tuningNote = applyTuning(text);
        } catch (Throwable t) {
            tuningNote = "saved tuning NOT used (" + t.getMessage() + "): numbers in Turret.java";
        }
    }

    /** Checks then applies the saved text. Returns the telemetry note. No hardware: checked on a laptop. */
    public static String applyTuning(String text) {
        java.util.Map<String, String> m = new java.util.HashMap<>();
        String when = "";
        for (String line : text.split("\n")) {
            line = line.trim();
            if (line.startsWith("#")) { when = line.replaceFirst("#\\s*Turret Auto Tuner,?\\s*", ""); continue; }
            String[] kv = line.split("\\s+", 2);
            if (kv.length == 2) m.put(kv[0], kv[1].trim());
        }
        double[] powers = array(m.get("SPEED_POWERS"));
        double[] left = array(m.get("SPEED_LEFT"));
        double[] right = array(m.get("SPEED_RIGHT"));
        if (powers == null || left == null || right == null || powers.length < 2
                || left.length != powers.length || right.length != powers.length) {
            throw new IllegalArgumentException("speed table missing or wrong length");
        }
        for (int i = 0; i < powers.length; i++) {
            if (!(powers[i] > 0.0 && powers[i] <= 1.0) || (i > 0 && powers[i] <= powers[i - 1])
                    || !(left[i] >= 0.0 && left[i] < 3000.0) || !(right[i] >= 0.0 && right[i] < 3000.0)) {
                throw new IllegalArgumentException("speed table has a bad number");
            }
        }
        double startL = number(m, "START_POWER_LEFT", 0.0, 0.5), startR = number(m, "START_POWER_RIGHT", 0.0, 0.5);
        double lag = number(m, "STOP_LAG_SEC", 0.0, 1.0), decel = number(m, "STOP_DECEL", 1.0, 1e7);
        double gain = number(m, "AIM_GAIN", 0.5, 50.0), maxSpeed = number(m, "AIM_MAX_SPEED", 20.0, 2000.0);
        double fix = number(m, "SPEED_FIX", 0.0, 0.01), turnFf = number(m, "ROBOT_TURN_FF", 0.0, 3.0);
        double driveFf = number(m, "DRIVE_FF", 0.0, 3.0), deadband = number(m, "STALL_DEADBAND", 0.0, 0.5);
        double hold = number(m, "HOLD_DEG", 0.0, 5.0);
        SPEED_POWERS = powers; SPEED_LEFT = left; SPEED_RIGHT = right;
        START_POWER_LEFT = startL; START_POWER_RIGHT = startR;
        STOP_LAG_SEC = lag; STOP_DECEL = decel; AIM_GAIN = Math.min(gain, AIM_GAIN_CAP); AIM_MAX_SPEED = maxSpeed;
        SPEED_FIX = fix; HOLD_DEG = hold; ROBOT_TURN_FF = turnFf; DRIVE_FF = driveFf; STALL_DEADBAND = deadband;
        return "Auto Tuner numbers" + (when.isEmpty() ? "" : ", " + when);
    }

    private static double[] array(String text) {
        if (text == null) return null;
        String[] parts = text.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }

    // ---- Saved limits (the Turret Limits OpMode). A saved file wins over MIN_ANGLE / MAX_ANGLE above. ----

    public static final String LIMITS_FILE_NAME = "turret_limits.txt";
    /** Only a laptop test sets this. */
    public static File limitsFileOverride = null;
    private static boolean limitsLoaded = false;
    private static String limitsNote = "limits in Turret.java (none saved)";

    /** Where the limits in use came from, for telemetry. */
    public static String limitsNote() { return limitsNote; }

    public static File limitsFile() {
        if (limitsFileOverride != null) return limitsFileOverride;
        try {
            return new File(org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER, LIMITS_FILE_NAME);
        } catch (Throwable t) {
            return new File("/sdcard/FIRST", LIMITS_FILE_NAME);
        }
    }

    /** True once a measured TICKS_PER_DEGREE (Turret Limits' full turn) is saved or loaded. */
    public static boolean scaleSaved = false;

    /** The limits (and the measured scale, unless NaN) as the saved file's text. */
    public static String limitsText(double min, double max, double ticksPerDegree) {
        String text = String.format(Locale.US, "MIN_ANGLE %.1f%nMAX_ANGLE %.1f%n", min, max);
        if (!Double.isNaN(ticksPerDegree)) text += String.format(Locale.US, "TICKS_PER_DEGREE %.3f%n", ticksPerDegree);
        return text;
    }

    /**
     * Turret Limits' full turn: encoder counts for one full turn of the turret -> ticks per degree.
     * Returns NaN if it can't be a full turn (more than 25% from what the gears say, 49).
     */
    public static double ticksPerDegreeFromTurn(double countsForOneTurn) {
        double tpd = Math.abs(countsForOneTurn) / 360.0;
        double gears = ENCODER_TICKS_PER_REV * (TURRET_TEETH / ENCODER_GEAR_TEETH) / 360.0;
        return (tpd > 0.75 * gears && tpd < 1.25 * gears) ? tpd : Double.NaN;
    }

    /**
     * Checks then applies limits text (degrees from straight). Straight must be inside (auto starts
     * there): MIN_ANGLE -450 to -5, MAX_ANGLE 5 to 450, at most 480 apart. Returns the telemetry note.
     * No hardware: checked on a laptop.
     */
    public static String applyLimits(String text) {
        java.util.Map<String, String> m = new java.util.HashMap<>();
        String when = "";
        for (String line : text.split("\n")) {
            line = line.trim();
            if (line.startsWith("#")) { when = line.replaceFirst("#\\s*Turret Limits,?\\s*", ""); continue; }
            String[] kv = line.split("\\s+", 2);
            if (kv.length == 2) m.put(kv[0], kv[1].trim());
        }
        double min = number(m, "MIN_ANGLE", -450.0, -5.0);
        double max = number(m, "MAX_ANGLE", 5.0, 450.0);
        if (max - min > 480.0) throw new IllegalArgumentException("limits more than 480 deg apart");
        double tpd = m.containsKey("TICKS_PER_DEGREE") ? number(m, "TICKS_PER_DEGREE", 30.0, 80.0) : Double.NaN;
        MIN_ANGLE = min;
        MAX_ANGLE = max;
        if (!Double.isNaN(tpd)) { TICKS_PER_DEGREE = tpd; scaleSaved = true; }
        return String.format(Locale.US, "saved limits %.0f / %.0f%s%s", min, max,
                Double.isNaN(tpd) ? "" : String.format(Locale.US, ", %.2f ticks/deg", tpd),
                when.isEmpty() ? "" : ", " + when);
    }

    /**
     * Checks, saves and applies the limits and, unless ticksPerDegree is NaN, the measured scale (a
     * scale saved before is kept). Returns null if it worked, else why not.
     */
    public static String saveLimits(double min, double max, double ticksPerDegree, String when) {
        if (Double.isNaN(ticksPerDegree) && scaleSaved) ticksPerDegree = TICKS_PER_DEGREE;
        String text = "# Turret Limits, " + when + "\n" + limitsText(min, max, ticksPerDegree);
        try {
            double oldMin = MIN_ANGLE, oldMax = MAX_ANGLE, oldTpd = TICKS_PER_DEGREE;
            boolean oldScaleSaved = scaleSaved;
            String note = applyLimits(text);   // throws if the numbers are bad: nothing saved
            MIN_ANGLE = oldMin;
            MAX_ANGLE = oldMax;
            TICKS_PER_DEGREE = oldTpd;
            scaleSaved = oldScaleSaved;
            File f = limitsFile();
            File dir = f.getParentFile();
            if (dir != null && !dir.isDirectory() && !dir.mkdirs()) return "cannot make " + dir;
            try (OutputStream out = new FileOutputStream(f)) {
                out.write(text.getBytes(StandardCharsets.UTF_8));
            }
            applyLimits(text);
            limitsNote = note;
            return null;
        } catch (Throwable t) {
            return t.getMessage() == null ? t.toString() : t.getMessage();
        }
    }

    /** Deletes the saved limits: Turret.java's numbers are used again after the robot app restarts. */
    public static boolean deleteLimits() {
        File f = limitsFile();
        return !f.exists() || f.delete();
    }

    /** Reads the saved limits once (the first time a Turret is made). A bad file is ignored as a whole. */
    public static synchronized void loadLimits() {
        if (limitsLoaded) return;
        limitsLoaded = true;
        File f = limitsFile();
        try {
            if (!f.exists()) return;
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            try (InputStream in = new FileInputStream(f)) {
                byte[] buffer = new byte[256];
                for (int n; (n = in.read(buffer)) > 0; ) bytes.write(buffer, 0, n);
            }
            limitsNote = applyLimits(new String(bytes.toByteArray(), StandardCharsets.UTF_8));
        } catch (Throwable t) {
            limitsNote = "saved limits NOT used (" + t.getMessage() + "): limits in Turret.java";
        }
    }

    private static double number(java.util.Map<String, String> m, String name, double lo, double hi) {
        String text = m.get(name);
        if (text == null) throw new IllegalArgumentException(name + " missing");
        double v = Double.parseDouble(text);
        if (!(v >= lo && v <= hi)) throw new IllegalArgumentException(name + " out of range");
        return v;
    }

    /**
     * How fast the direction from the turret pivot to the goal turns on the field because the
     * pivot moves, degrees per second (counterclockwise positive). The goal itself stays still.
     * Up close the swing grows fast, so the distance is treated as at least DRIVE_FF_MIN_DISTANCE_IN.
     * 0 for bad input. ShotCalculator uses it when there is no lead to account for.
     */
    public static double goalSwingDegPerSec(double pivotX, double pivotY, double goalX, double goalY,
                                            double vx, double vy) {
        double rx = goalX - pivotX, ry = goalY - pivotY;
        double r2 = Math.max(rx * rx + ry * ry, DRIVE_FF_MIN_DISTANCE_IN * DRIVE_FF_MIN_DISTANCE_IN);
        // The pivot moving by v moves the goal by -v as seen from the pivot: d(angle)/dt = (r x -v) / r^2
        double rate = Math.toDegrees((ry * vx - rx * vy) / r2);
        return Double.isFinite(rate) ? rate : 0.0;
    }

    /**
     * The same direction can be reached as desired, desired + 360 or desired - 360.
     * Pick the one inside the limits that is closest to where the turret is now. When the
     * goal crosses a limit, the only choice left is the other way round: the turret wraps
     * back around. Sets {@link #reachable}.
     */
    private double chooseAimAngle(double desired, double current) {
        double target = aimTarget(desired, current, minAngle(), maxAngle(), WRAP_HYSTERESIS_DEG);
        reachable = Math.abs(Math.toDegrees(Angle.normalizeSigned(Math.toRadians(target - desired)))) < 1e-6;
        return target;
    }

    /**
     * Where to send the turret: the turn of the desired direction inside [lo, hi] nearest the
     * current angle. If getting there means swinging the long way round (the goal crossed the wrap
     * point), it holds at the limit it's near until the goal is hysteresisDeg past it. If no turn
     * fits (range under a full turn), it waits at the near limit. No hardware: checked on a laptop.
     */
    public static double aimTarget(double desired, double current, double lo, double hi, double hysteresisDeg) {
        double nearLimit = current >= (lo + hi) / 2 ? hi : lo;
        double best = aimWithinLimits(desired, current, lo, hi);
        if (Double.isNaN(best)) return nearLimit;
        if (Math.abs(best - current) > 180.0) {
            double pastLimit = Math.abs(Math.toDegrees(Angle.normalizeSigned(Math.toRadians(desired - nearLimit))));
            if (pastLimit < hysteresisDeg) return nearLimit;
        }
        return best;
    }

    /**
     * The turn of the desired direction (desired + k * 360) inside [lo, hi] that is closest to the
     * current angle, or NaN if none fits. No hardware, so it can be checked on a laptop.
     */
    public static double aimWithinLimits(double desired, double current, double lo, double hi) {
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double candidate = desired + 360.0 * k;
            if (candidate < lo || candidate > hi) continue;
            if (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current)) {
                best = candidate;
            }
        }
        return best;
    }

    /** False only if the limits are set to less than a full turn and the goal is in the gap. */
    public boolean goalInRange() { return reachable; }

    /**
     * Adds up how far the power sent should have turned the turret. If that is well past
     * STALL_EXPECTED_DEG while the encoder barely moved, the encoder is dead or the turret
     * is jammed. Catches small powers too, so a dead encoder can't creep and wrap the wires.
     */
    private void checkStall(double current, double power, double dt) {
        double drive = Math.abs(power) - STALL_DEADBAND;
        if (drive <= 0.0 || Math.abs(current - stallStartAngle) >= STALL_MIN_DEG) {
            resetStall(current);   // not really pushing, or it is moving: all good
            return;
        }
        stallExpectedDeg += drive * MAX_DEG_PER_SEC * dt;
        if (stallExpectedDeg > STALL_EXPECTED_DEG && now() - stallStartSec > STALL_TIME_SEC) {
            fault = String.format(java.util.Locale.US,
                    "stalled: encoder unplugged or turret jammed (press Y to retry). Angle %.0f, target %.0f, "
                            + "power %.2f, moved %.1f deg in %.1f s, goal %s",
                    current, targetAngle, power, Math.abs(current - stallStartAngle), now() - stallStartSec,
                    reachable ? "reachable" : "needs a wrap");
        }
    }

    private void resetStall(double current) {
        stallStartAngle = current;
        stallExpectedDeg = 0.0;
        stallStartSec = now();
    }

    public void stop() { setPower(0.0); }

    /** Turret Tuner only: send a plain servo power (positive = left). Stops at the limits. */
    public void testPower(double power) {
        double now = angle();
        if ((power > 0 && now >= maxAngle()) || (power < 0 && now <= minAngle())) power = 0.0;
        lastLoopSec = now();   // so the next update() doesn't see one very long loop
        lastAngle = now;       // ... or a jump in angle (its speed would be wrong for one loop)
        testing = true;   // the tuners measure tiny powers too: no quiet floor
        setPower(Range.clip(power, -1.0, 1.0));
        testing = false;
    }

    /**
     * Turret Tuner only: run ONE servo (0 to 3 = turret1 to turret4) at a plain power, the others
     * off. Positive = left. Stops at the limits like testPower.
     */
    public void testServo(int index, double power) {
        double now = angle();
        if ((power > 0 && now >= maxAngle()) || (power < 0 && now <= minAngle())) power = 0.0;
        lastLoopSec = now();
        lastAngle = now;
        if (pwmOff) { setPwm(true); pwmOff = false; }   // signal back on (see QUIET_PWM_OFF)
        zeroSinceSec = Double.NaN;
        lastPower = Double.NaN;
        for (int i = 0; i < servos.length; i++) {
            servos[i].setPower(i == index ? Range.clip(power, -1.0, 1.0) : 0.0);
        }
        lastPower = Double.NaN;   // the next setPower() must send again
    }

    /** The last power sent to the servos, for telemetry (NaN before the first one). */
    public double lastPowerSent() { return lastPower; }

    /**
     * QUIET: the team heard the turret servos whine (stalling). Two causes, both fixed here:
     * 1. Tiny powers (under QUIET_BELOW_POWER) can't turn the turret (it needs START_POWER, about
     *    0.06) but still make the servos hum against the gears. They're sent as 0 instead.
     * 2. Even at 0, CR servos often hum when their centre isn't exactly 0. After QUIET_AFTER_SEC
     *    at 0, the servo signal is turned off (QUIET_PWM_OFF) so they go completely quiet. The
     *    signal comes back on the first push. Set QUIET_PWM_OFF = false if the turret gets knocked
     *    off target while it's quiet (the servos hold a little stiffer with the signal on).
     * Not run on the robot.
     */
    public static double QUIET_BELOW_POWER = 0.03;
    public static boolean QUIET_PWM_OFF = true;
    public static double QUIET_AFTER_SEC = 0.3;
    private double zeroSinceSec = Double.NaN;
    private boolean pwmOff = false;
    private boolean testing = false;

    private void setPwm(boolean on) {
        for (CRServo servo : servos) {
            if (servo == null) continue;
            ServoController c = servo.getController();
            if (c instanceof ServoControllerEx) {
                if (on) ((ServoControllerEx) c).setServoPwmEnable(servo.getPortNumber());
                else ((ServoControllerEx) c).setServoPwmDisable(servo.getPortNumber());
            }
        }
    }

    /** True while the servos' signal is off to keep them quiet (telemetry). */
    public boolean quiet() { return pwmOff; }

    private void setPower(double power) {
        if (!testing && Math.abs(power) < QUIET_BELOW_POWER) power = 0.0;   // too small to move it: just hums
        if (power == 0.0) {
            double t = now();
            if (Double.isNaN(zeroSinceSec)) zeroSinceSec = t;
            if (QUIET_PWM_OFF && !pwmOff && t - zeroSinceSec >= QUIET_AFTER_SEC) {
                setPwm(false);
                pwmOff = true;
            }
        } else {
            zeroSinceSec = Double.NaN;
            if (pwmOff) {
                setPwm(true);
                pwmOff = false;
                lastPower = Double.NaN;   // send the power again with the signal back on
            }
        }
        if (Math.abs(power - lastPower) < 0.005) return;   // skip tiny changes, saves loop time
        for (CRServo servo : servos) servo.setPower(power);
        lastPower = power;
    }
}
