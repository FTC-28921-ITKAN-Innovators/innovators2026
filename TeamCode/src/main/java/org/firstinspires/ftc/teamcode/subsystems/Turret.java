package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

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
 * 430 degrees of travel (MIN_ANGLE to MAX_ANGLE: 80 clockwise, 350 counterclockwise, 10 inside the
 * real stops of 90 and 360) are measured from there.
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

    /** Encoder ticks per turret degree: 8192 * 56/26 / 360 = about 49. */
    public static double TICKS_PER_DEGREE =
            ENCODER_TICKS_PER_REV * (TURRET_TEETH / ENCODER_GEAR_TEETH) / 360.0;
    /** Turret top speed at full servo power: 161 RPM * 28/56 = about 483 deg/s. */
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

    // ---- Limits, measured from STRAIGHT. The turret really turns 90 degrees clockwise and 360
    // counterclockwise (450 in all, measured by the team). These stop 10 degrees inside each end:
    // 80 clockwise (negative) and 350 counterclockwise (positive). From the robot's front that's
    // -170 to +260. That is more than a full turn, so for directions behind the robot (about
    // 190 to 260) the turret can go either way and picks the nearer one; it only wraps when the
    // goal leaves that overlap. ----
    public static double MIN_ANGLE = -56.0;
    public static double MAX_ANGLE = 350.0;
    /**
     * At the wrap point the turret holds at the limit (not on target, so no shot) until the goal is
     * this far past it, then swings round. Stops it swinging a full turn back and forth when the
     * goal sits right behind the robot.
     */
    public static double WRAP_HYSTERESIS_DEG = 10.0;

    /** Turret pivot position relative to robot center, inches (forward, left). Robot v9-solar: 47.9 mm forward, 0 left. */
    public static double PIVOT_FORWARD_IN = 47.9 / 25.4;
    public static double PIVOT_LEFT_IN = 0.0;

    // ---- Controller (TODO: tune) ----
    public static double KP = 0.0015;          // power per degree of error
    public static double KD = 0.0004;         // power per (degree/second) of turret speed
    public static double KS = 0.054;          // power to overcome friction (ramped in near target)
    /**
     * Counter-rotate while the robot spins. 1.0 = exactly the robot's turn rate, assuming the
     * servos reach their free speed. Raise it a little (e.g. 1.15) if the turret trails while the
     * robot turns (servos are slower under load), lower it if it overshoots.
     */
    public static double ROBOT_TURN_FF = 0.20;
    /**
     * Follow the goal while the robot DRIVES (not just turns). Driving past the HIVE swings the
     * direction to the goal: about 86 deg/s at 60 in/s sideways, 40 in away. Without this the
     * turret trails by up to 10 degrees and doesn't count as on target. 1.0 assumes the servos'
     * free speed: tune it like ROBOT_TURN_FF (usually both end up about the same).
     */
    public static double DRIVE_FF = 0.40;
    /** The drive feedforward treats the goal as at least this far away (the swing grows fast up close). */
    public static double DRIVE_FF_MIN_DISTANCE_IN = 24.0;
    public static double MAX_POWER = 1.0;
    public static double ON_TARGET_DEG = 2.0;
    public static double TRIM_STEP_DEG = 5.0;       // driver's D-pad: big steps
    public static double FINE_TRIM_STEP_DEG = 1.0;  // operator's bumpers: small steps

    // ---- Fault detection ----
    // Stall: the power sent should have moved the turret STALL_EXPECTED_DEG by now, but the
    // encoder moved less than STALL_MIN_DEG (and at least STALL_TIME_SEC has passed).
    /** Powers up to this never count as a stall. The turret starts moving at about 0.06; this is higher so friction near the target does not set off a false alarm. */
    public static double STALL_DEADBAND = 0.12;
    public static double STALL_EXPECTED_DEG = 20.0;
    public static double STALL_TIME_SEC = 0.5;
    public static double STALL_MIN_DEG = 1.0;
    public static double RUNAWAY_MARGIN_DEG = 20.0; // this far past a limit = runaway

    private final CRServo[] servos = new CRServo[4];
    private final DcMotorEx encoder;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();

    private double targetAngle = STRAIGHT_DEG;
    private double trim = 0.0;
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

    public Turret(HardwareMap hardwareMap, boolean zeroEncoder) {
        for (int i = 0; i < servos.length; i++) {
            servos[i] = hardwareMap.get(CRServo.class, "turret" + (i + 1));   // turret1, turret2: Control Hub servo ports 4, 2. turret3, turret4: Expansion Hub 2, 4
            servos[i].setDirection(SERVO_DIRECTION);   // same for all four
        }
        // The encoder is plugged into a drive motor's encoder port: read its count, never touch the motor.
        encoder = hardwareMap.get(DcMotorEx.class, ENCODER_NAME);
        if (zeroEncoder) zero();
        loopTimer.reset();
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

    public double targetAngle() { return targetAngle; }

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
            loopTimer.reset();
            lastAngle = current;
            resetStall(current);
        }
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        double velocity = (current - lastAngle) / dt;
        lastAngle = current;

        if (fault == null && (current > maxAngle() + RUNAWAY_MARGIN_DEG
                || current < minAngle() - RUNAWAY_MARGIN_DEG)) {
            fault = String.format(java.util.Locale.US,
                    "past its limit (angle %.0f, limits %.0f to %.0f): check ENCODER_SIGN / servo directions,"
                            + " then point it straight (out the right side) and hold RS 1 s to re-zero",
                    current, minAngle(), maxAngle());
        }
        if (fault != null) {
            setPower(0.0);
            return;
        }

        Pose pivot = pivotPose(robot);
        double fieldAngle = Math.atan2(goal.y() - pivot.y(), goal.x() - pivot.x());
        double desired = Math.toDegrees(Angle.normalizeSigned(fieldAngle - robot.heading())) + trim;
        targetAngle = chooseAimAngle(desired, current);

        double power = controlPower(targetAngle - current, velocity, robotOmega, aimRateDegPerSec, reachable);

        // Never push further past a limit
        if ((power > 0 && current >= maxAngle()) || (power < 0 && current <= minAngle())) {
            power = 0.0;
        }
        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        checkStall(current, power, dt);
        setPower(fault == null ? power : 0.0);
    }

    /**
     * The turret's control law, with no hardware (so it can be tested on a laptop). Servo power,
     * before the limit check and clipping:
     *   P on the error; KS to get past friction (faded in near the target); while the goal is
     *   reachable, feedforward for the robot turning and for the robot driving; and D on the
     *   gap between the turret's speed and the speed the feedforward expects. D on that gap (not
     *   on the raw speed) means D doesn't fight the feedforward, so the turret doesn't trail.
     *   The expected speed comes from the robot's motion, not the target angle, so there is
     *   still no kick when the target jumps.
     * @param error            target angle minus turret angle, degrees
     * @param turretDegPerSec  turret speed, degrees per second
     * @param robotOmega       robot turn rate, rad/s (counterclockwise positive)
     * @param aimRateDegPerSec how fast the aim direction turns on the field because the robot
     *                         drives, deg/s
     */
    public static double controlPower(double error, double turretDegPerSec, double robotOmega,
                                      double aimRateDegPerSec, boolean reachable) {
        // The turret speed that keeps the aim: the aim's own turn minus the robot's turn
        double expected = reachable ? aimRateDegPerSec - Math.toDegrees(robotOmega) : 0.0;
        double power = KP * error - KD * (turretDegPerSec - expected)
                + Math.copySign(KS * Math.min(1.0, Math.abs(error) / ON_TARGET_DEG), error);
        if (reachable) {
            // Robot spinning left means the turret must spin right to keep its aim
            power += ROBOT_TURN_FF * (-Math.toDegrees(robotOmega) / MAX_DEG_PER_SEC);
            // Driving swings the direction to the goal: turn with it
            power += DRIVE_FF * (aimRateDegPerSec / MAX_DEG_PER_SEC);
        }
        return power;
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
        if (stallExpectedDeg > STALL_EXPECTED_DEG && stallTimer.seconds() > STALL_TIME_SEC) {
            fault = String.format(java.util.Locale.US,
                    "stalled: encoder unplugged or turret jammed (press Y to retry). Angle %.0f, target %.0f, "
                            + "power %.2f, moved %.1f deg in %.1f s, goal %s",
                    current, targetAngle, power, Math.abs(current - stallStartAngle), stallTimer.seconds(),
                    reachable ? "reachable" : "needs a wrap");
        }
    }

    private void resetStall(double current) {
        stallStartAngle = current;
        stallExpectedDeg = 0.0;
        stallTimer.reset();
    }

    public void stop() { setPower(0.0); }

    /** Turret Tuner only: send a plain servo power (positive = left). Stops at the limits. */
    public void testPower(double power) {
        double now = angle();
        if ((power > 0 && now >= maxAngle()) || (power < 0 && now <= minAngle())) power = 0.0;
        loopTimer.reset();   // so the next update() doesn't see one very long loop
        setPower(Range.clip(power, -1.0, 1.0));
    }

    /**
     * Turret Tuner only: run ONE servo (0 to 3 = turret1 to turret4) at a plain power, the others
     * off. Positive = left. Stops at the limits like testPower.
     */
    public void testServo(int index, double power) {
        double now = angle();
        if ((power > 0 && now >= maxAngle()) || (power < 0 && now <= minAngle())) power = 0.0;
        loopTimer.reset();
        for (int i = 0; i < servos.length; i++) {
            servos[i].setPower(i == index ? Range.clip(power, -1.0, 1.0) : 0.0);
        }
        lastPower = Double.NaN;   // the next setPower() must send again
    }

    /** The last power sent to the servos, for telemetry (NaN before the first one). */
    public double lastPowerSent() { return lastPower; }

    private void setPower(double power) {
        if (Math.abs(power - lastPower) < 0.005) return;   // skip tiny changes, saves loop time
        for (CRServo servo : servos) servo.setPower(power);
        lastPower = power;
    }
}
