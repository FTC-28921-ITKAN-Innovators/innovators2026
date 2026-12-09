package org.firstinspires.ftc.teamcode.shooting;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Works out each shot from two lookup tables: flywheel RPM, the RPM band that scores, and where
 * the turret should aim. No physics runs on the robot. Both tables are made offline by the shot
 * calculator web app (tools/shot-calculator/index.html) from the shooter's geometry.
 *
 * TARGET: the mouth of the raised HIVE cell. The goal pose passed to solve() is the middle of
 * that mouth seen from above, and table distances are measured to it.
 *
 * STANDING SHOT ({@link ShotTable}): RPM and the scoring band [RPM_MIN, RPM_MAX] for the distance
 * (straight-line interpolation between rows).
 *
 * SHOOT ON THE MOVE ({@link MovingShotTable}): solved exactly offline, as a 3D flight in which the
 * ball leaves with the launch velocity plus the robot's velocity. The robot's velocity is split
 * into "toward the cell" and "sideways"; the table gives the RPM change, the change to the
 * scoring band and the turret lead for that motion. The release point and the robot's speed at
 * release are predicted LATENCY_SEC ahead (with the measured acceleration), for the delay between
 * "fire" and the ball leaving: the ball keeps the speed the robot has THEN, not now.
 */
public class ShotCalculator {

    public static boolean SHOOT_ON_THE_MOVE = true;
    /** Time from "fire" to the ball leaving the shooter (feed + travel through rollers). */
    public static double LATENCY_SEC = 0.10;
    /** Smoothing for the velocity estimate: 0..1, higher = follows faster but noisier. */
    public static double VELOCITY_SMOOTHING = 0.3;
    /** Use the measured acceleration to predict the speed at release. */
    public static boolean USE_ACCELERATION = true;
    /** Smoothing for the acceleration estimate (noisier than velocity, so smoother). */
    public static double ACCEL_SMOOTHING = 0.2;
    /**
     * The robot can't change speed faster than this (inches per second squared); anything bigger
     * is sensor noise. ~100 for this 25 lb robot (Pedro's measured decelerations are 85-105).
     */
    public static double MAX_ACCEL_IN_PER_SEC2 = 100.0;
    /** Accelerations smaller than this are treated as zero (pose noise at a standstill), in/s^2. */
    public static double ACCEL_DEADBAND_IN_PER_SEC2 = 20.0;
    /** Robot top speed, in/s. Acceleration never predicts a speed above this. */
    public static double TOP_SPEED_IN_PER_SEC = 73.0;
    /**
     * A pose jump faster than this many times the top speed is a relocalization or a sensor glitch,
     * not real motion: the speed estimate starts over.
     */
    public static double JUMP_SPEED_FACTOR = 2.0;
    /** After the speed estimate starts over (first loop, loop stall, pose jump), wait this many loops before shooting. */
    public static int SETTLE_LOOPS = 5;
    /**
     * The robot counts as moving above MOVING_SPEED and as standing again below STILL_SPEED
     * (inches per second), so pose noise at a standstill doesn't toggle it.
     */
    public static double MOVING_SPEED_IN_PER_SEC = 2.0;
    public static double STILL_SPEED_IN_PER_SEC = 1.0;
    /** Once a shot is good, it stays good this far past the FAR limit, so feeding doesn't stutter. */
    public static double DISTANCE_MARGIN_IN = 2.0;
    /**
     * Near the HIVE a shot only becomes good this far beyond the table's closest distance, but
     * stays good right down to it. It never shoots closer than the table: the ball can't get in.
     */
    public static double NEAR_MARGIN_IN = 1.0;
    /**
     * Moving-table grid points that can't score are left out of the interpolation, as long as the
     * points that can carry at least this much of the weight. Otherwise: no shot.
     */
    public static double MIN_GOOD_WEIGHT = 0.7;
    /**
     * The aim rate for the turret's drive feedforward is found by looking the aim up again where
     * the pivot will be this much later, at today's speed. Two extra table lookups, no physics.
     */
    public static double AIM_RATE_STEP_SEC = 0.05;
    /**
     * Driving past the HIVE, the shot can be impossible for a moment ("can't score moving like
     * this", or just out of range). Without a lead the turret would swing away by up to about 40
     * degrees and straight back. Instead it keeps the last good lead for up to this long (seconds),
     * as long as the robot keeps moving the same way sideways (made smaller if it slows down
     * sideways). It still doesn't feed in the gap. A longer gap still drops the lead to 0.
     */
    public static double LEAD_HOLD_SEC = 0.5;

    /** One shot: everything the robot needs to take it. */
    public static class Solution {
        public final boolean valid;
        /** Why the shot is not possible, or null. */
        public final String problem;
        /** Flywheel speed to spin at (the last good one if this shot is not possible). */
        public final double rpm;
        /** Slowest and fastest flywheel speed that still score. NaN when the shot is not possible. */
        public final double minRpm, maxRpm;
        /** Where the turret should point. */
        public final Pose aimPoint;
        /** Turret lead for the robot's motion, degrees (+ = left of the cell). */
        public final double leadDeg;
        /** Horizontal distance from the release point to the cell mouth, inches. */
        public final double distanceIn;
        /** Standing time of flight for that distance (for telemetry). */
        public final double timeOfFlightSec;
        /** Turret pivot speed toward the cell and sideways (+ = left), inches per second. */
        public final double radialInPerSec, sidewaysInPerSec;
        /**
         * How fast the aim direction turns on the field because the robot drives, degrees per
         * second (counterclockwise positive). Includes the lead changing as the robot's motion
         * turns relative to the cell. 0 while the speed estimate is settling. For the turret's
         * drive feedforward.
         */
        public final double aimRateDegPerSec;

        Solution(boolean valid, String problem, double rpm, double minRpm, double maxRpm, Pose aimPoint,
                 double leadDeg, double distanceIn, double timeOfFlightSec, double radial, double sideways,
                 double aimRateDegPerSec) {
            this.valid = valid;
            this.problem = problem;
            this.rpm = rpm;
            this.minRpm = minRpm;
            this.maxRpm = maxRpm;
            this.aimPoint = aimPoint;
            this.leadDeg = leadDeg;
            this.distanceIn = distanceIn;
            this.timeOfFlightSec = timeOfFlightSec;
            this.radialInPerSec = radial;
            this.sidewaysInPerSec = sideways;
            this.aimRateDegPerSec = aimRateDegPerSec;
        }

        public double robotSpeedInPerSec() { return Math.hypot(radialInPerSec, sidewaysInPerSec); }
    }

    private static final double[] DIST = ShotTable.DISTANCE_IN;

    // Velocity estimate of the turret pivot, field frame, inches per second
    private final ElapsedTime velocityTimer = new ElapsedTime();
    private double lastX = Double.NaN, lastY = Double.NaN;
    private double vx = 0.0, vy = 0.0;
    private double ax = 0.0, ay = 0.0;
    private boolean wasValid = false;
    private boolean wasMoving = false;
    // Start from a mid-range speed so the flywheel spins up even before the first good shot
    private double lastGoodRpm = ShotTable.RPM[ShotTable.RPM.length / 2];
    private final double[] moving = new double[4];
    private final double[] predicted = new double[4];
    private final double[] ahead = new double[4];
    // Last good moving lead, for LEAD_HOLD_SEC (see there)
    private final ElapsedTime leadTimer = new ElapsedTime();
    private double heldLeadDeg = 0.0, heldSideways = 0.0;
    private boolean haveHeldLead = false;
    private int settling = SETTLE_LOOPS;

    // A badly pasted table would otherwise throw mid-match, and only while moving. Fail at init instead.
    static {
        int rows = ShotTable.DISTANCE_IN.length;
        for (double[] c : new double[][]{ShotTable.RPM, ShotTable.RPM_MIN, ShotTable.RPM_MAX, ShotTable.TIME_OF_FLIGHT_SEC}) {
            if (c.length != rows) throw new IllegalStateException("ShotTable.java is broken: paste it again from the web app");
        }
        int cells = MovingShotTable.DISTANCE_IN.length * MovingShotTable.RADIAL_IN_PER_SEC.length
                * MovingShotTable.SIDEWAYS_IN_PER_SEC.length;
        for (double[] c : new double[][]{MovingShotTable.RPM_CHANGE, MovingShotTable.RPM_MIN_CHANGE,
                MovingShotTable.RPM_MAX_CHANGE, MovingShotTable.LEAD_DEG}) {
            if (c.length != cells) throw new IllegalStateException("MovingShotTable.java is broken: paste it again from the web app");
        }
    }

    /**
     * Call every loop.
     * @param robot current robot pose (Pedro, inches / radians)
     * @param goal  middle of the raised cell's mouth on the field (inches)
     */
    public Solution solve(Pose robot, Pose goal) {
        Pose pivot = Turret.pivotPose(robot);
        updateVelocity(pivot.x(), pivot.y());
        // Speed when the ball leaves, LATENCY_SEC from now (the ball keeps THAT speed)
        boolean useAccel = USE_ACCELERATION && Math.hypot(ax, ay) > ACCEL_DEADBAND_IN_PER_SEC2;
        double accX = useAccel ? ax : 0.0, accY = useAccel ? ay : 0.0;
        predict(vx, vy, accX, accY, predicted);
        double rvx = predicted[0], rvy = predicted[1];
        double speedNow = Math.hypot(vx, vy), speed = Math.hypot(rvx, rvy);
        double speedCap = Math.max(speedNow, TOP_SPEED_IN_PER_SEC);
        if (speed > speedCap) {   // acceleration can't push past the robot's top speed
            rvx *= speedCap / speed;
            rvy *= speedCap / speed;
        }
        // Moving as soon as either the speed now or the speed at release is above the limit, so a
        // robot that is just starting to drive already gets its lead. Near zero speed the moving
        // table equals the standing table, so switching back and forth there changes nothing.
        boolean isMoving = SHOOT_ON_THE_MOVE
                && Math.max(speedNow, speed) > (wasMoving ? STILL_SPEED_IN_PER_SEC : MOVING_SPEED_IN_PER_SEC);
        wasMoving = isMoving;
        double mvx = isMoving ? rvx : 0.0, mvy = isMoving ? rvy : 0.0;

        // Where the ball will actually leave from, after the shooting delay
        double px = pivot.x() + (isMoving ? predicted[2] : 0.0);
        double py = pivot.y() + (isMoving ? predicted[3] : 0.0);
        double dx = goal.x() - px, dy = goal.y() - py, distance = Math.hypot(dx, dy);
        double bearing = Math.atan2(dy, dx);
        // Split the motion into "toward the cell" and "sideways to the left"
        double radial = mvx * Math.cos(bearing) + mvy * Math.sin(bearing);
        double sideways = -mvx * Math.sin(bearing) + mvy * Math.cos(bearing);

        String problem = null;
        double rpm = Double.NaN, minRpm = Double.NaN, maxRpm = Double.NaN, leadDeg = 0.0;
        double farMargin = wasValid ? DISTANCE_MARGIN_IN : 0.0;
        double nearLimit = DIST[0] + (wasValid ? 0.0 : NEAR_MARGIN_IN);
        if (Double.isNaN(distance)) {
            problem = "no robot position";
        } else if (settling > 0) {
            problem = "measuring robot speed";
        } else if (distance < nearLimit) {
            problem = "too close to the HIVE";
        } else if (distance > DIST[DIST.length - 1] + farMargin) {
            problem = "too far";
        } else {
            rpm = lookup(ShotTable.RPM, distance);
            minRpm = lookup(ShotTable.RPM_MIN, distance);
            maxRpm = lookup(ShotTable.RPM_MAX, distance);
            if (isMoving) {
                if (!movingCorrection(distance, radial, sideways, moving)) {
                    problem = "can't score moving like this";
                } else {
                    rpm += moving[0];
                    minRpm += moving[1];
                    maxRpm += moving[2];
                    leadDeg = moving[3];
                }
            }
        }
        boolean freshLead = problem == null && isMoving;
        if (freshLead) {
            heldLeadDeg = leadDeg;
            heldSideways = sideways;
            haveHeldLead = true;
            leadTimer.reset();
        } else if (!isMoving || settling > 0 || Double.isNaN(distance)) {
            haveHeldLead = false;   // standing still, or the speed estimate started over
        } else if (haveHeldLead && leadTimer.seconds() <= LEAD_HOLD_SEC) {
            if (!(sideways * heldSideways >= 0.0)) {
                haveHeldLead = false;   // now moving the other way sideways: the old lead is wrong
            } else if (Math.abs(heldSideways) > 1e-6) {
                // Short gap in a moving pass: keep aiming with the last lead, made smaller if the
                // robot slows down sideways (braking), never bigger
                leadDeg = heldLeadDeg * Math.min(1.0, Math.abs(sideways) / Math.abs(heldSideways));
            }
        }

        // The turret turns from where it is NOW: aim along the release point's line to the cell,
        // turned by the lead. Pointing directions match even though the start points differ.
        double aim = bearing + Math.toRadians(leadDeg);
        double reach = Double.isNaN(distance) ? 0.0 : distance;
        Pose aimPoint = new Pose(pivot.x() + reach * Math.cos(aim), pivot.y() + reach * Math.sin(aim));

        double aimRate = settling > 0 ? 0.0
                : aimRateDegPerSec(px, py, goal, aim, mvx, mvy, problem == null && isMoving);
        wasValid = problem == null;
        if (problem != null) {
            return new Solution(false, problem, lastGoodRpm, Double.NaN, Double.NaN, aimPoint, leadDeg,
                    distance, Double.NaN, radial, sideways, aimRate);
        }
        lastGoodRpm = rpm;
        return new Solution(true, null, rpm, minRpm, maxRpm, aimPoint, leadDeg, distance,
                lookup(ShotTable.TIME_OF_FLIGHT_SEC, distance), radial, sideways, aimRate);
    }

    /**
     * How fast the aim direction turns as the pivot drives on at its current speed, deg/s.
     * With a lead: look the aim up again AIM_RATE_STEP_SEC later (same release speed, pivot moved
     * by v times the step), so the lead's own change is included. Without one: the direction to
     * the cell, worked out exactly. 0 for bad input.
     * @param aim      the aim direction now, radians (bearing + lead)
     * @param withLead true if {@code aim} includes a lead from the moving table
     */
    private double aimRateDegPerSec(double px, double py, Pose goal, double aim,
                                    double mvx, double mvy, boolean withLead) {
        double rate = Double.NaN;
        if (withLead) {
            double h = AIM_RATE_STEP_SEC;
            double dx = goal.x() - (px + vx * h), dy = goal.y() - (py + vy * h);
            double bearing = Math.atan2(dy, dx);
            double radial = mvx * Math.cos(bearing) + mvy * Math.sin(bearing);
            double sideways = -mvx * Math.sin(bearing) + mvy * Math.cos(bearing);
            if (h > 0 && movingCorrection(Math.hypot(dx, dy), radial, sideways, ahead)) {
                double turn = bearing + Math.toRadians(ahead[3]) - aim;
                rate = Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn))) / h;   // wrapped to +-180
            }
        }
        if (!Double.isFinite(rate)) {   // no lead, or it can't be looked up just ahead
            rate = Turret.goalSwingDegPerSec(px, py, goal.x(), goal.y(), vx, vy);
        }
        return Double.isFinite(rate) ? rate : 0.0;
    }

    /** Straight-line interpolation in a ShotTable column; holds the end values outside the range. */
    static double lookup(double[] column, double distanceIn) {
        int n = DIST.length;
        if (!(distanceIn > DIST[0])) return column[0];   // also catches NaN
        if (distanceIn >= DIST[n - 1]) return column[n - 1];
        int lo = 0, hi = n - 1;                           // binary search for the bracketing rows
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (DIST[mid] <= distanceIn) lo = mid; else hi = mid;
        }
        double f = (distanceIn - DIST[lo]) / (DIST[hi] - DIST[lo]);
        return column[lo] + f * (column[hi] - column[lo]);
    }

    /**
     * Interpolates {@link MovingShotTable} (trilinear) at this distance and motion.
     * out = {rpm change, min rpm change, max rpm change, lead degrees}.
     * @return false if the motion is outside the table, or the nearby grid points that can score
     *         carry less than MIN_GOOD_WEIGHT of the weight.
     */
    static boolean movingCorrection(double distanceIn, double radial, double sideways, double[] out) {
        double[] gd = MovingShotTable.DISTANCE_IN, gr = MovingShotTable.RADIAL_IN_PER_SEC,
                gs = MovingShotTable.SIDEWAYS_IN_PER_SEC;
        double side = Math.abs(sideways);
        if (!(radial >= gr[0] && radial <= gr[gr.length - 1] && side <= gs[gs.length - 1])
                || Double.isNaN(distanceIn)) return false;
        double d = Math.max(gd[0], Math.min(gd[gd.length - 1], distanceIn));
        int i = bracket(gd, d), j = bracket(gr, radial), k = bracket(gs, side);
        double fi = (d - gd[i]) / (gd[i + 1] - gd[i]);
        double fj = (radial - gr[j]) / (gr[j + 1] - gr[j]);
        double fk = (side - gs[k]) / (gs[k + 1] - gs[k]);
        double[][] cols = {MovingShotTable.RPM_CHANGE, MovingShotTable.RPM_MIN_CHANGE,
                MovingShotTable.RPM_MAX_CHANGE, MovingShotTable.LEAD_DEG};
        for (int c = 0; c < 4; c++) {
            double sum = 0.0, good = 0.0;
            for (int a = 0; a < 2; a++) {
                for (int b = 0; b < 2; b++) {
                    for (int e = 0; e < 2; e++) {
                        double w = (a == 0 ? 1 - fi : fi) * (b == 0 ? 1 - fj : fj) * (e == 0 ? 1 - fk : fk);
                        if (w <= 0.0) continue;
                        double v = cols[c][((i + a) * gr.length + (j + b)) * gs.length + (k + e)];
                        if (Double.isNaN(v)) continue;          // a grid point that can't score
                        sum += w * v;
                        good += w;
                    }
                }
            }
            if (good < MIN_GOOD_WEIGHT) return false;          // mostly can't score here: don't guess
            out[c] = sum / good;
        }
        // The table holds the lead for moving LEFT; moving right needs the mirror image
        if (sideways < 0) out[3] = -out[3];
        return true;
    }

    /**
     * Velocity LATENCY_SEC from now (out[0], out[1]) and the distance moved until then (out[2], out[3]).
     * The acceleration is split into a part along the direction of travel (speeding up or braking)
     * and a part across it (turning). Braking stops at zero speed: the robot stops, it never backs up.
     */
    static void predict(double vx, double vy, double ax, double ay, double[] out) {
        double t = LATENCY_SEC, s = Math.hypot(vx, vy);
        if (s < 1e-6) {   // standing: no direction of travel yet
            out[0] = ax * t;
            out[1] = ay * t;
            out[2] = 0.5 * ax * t * t;
            out[3] = 0.5 * ay * t * t;
            return;
        }
        double ux = vx / s, uy = vy / s, along = ax * ux + ay * uy;
        double qx = ax - along * ux, qy = ay - along * uy;   // the turning part
        double tAlong = t, sNext = s + along * t;
        if (sNext < 0.0) {   // stops before the ball leaves
            sNext = 0.0;
            tAlong = s / -along;
        }
        double travel = s * tAlong + 0.5 * along * tAlong * tAlong;
        out[0] = ux * sNext + qx * t;
        out[1] = uy * sNext + qy * t;
        out[2] = ux * travel + 0.5 * qx * t * t;
        out[3] = uy * travel + 0.5 * qy * t * t;
    }

    private static double clip(double v, double limit) { return Math.max(-limit, Math.min(limit, v)); }

    /** Index of the grid cell holding x: grid[i] <= x <= grid[i + 1] (x already inside the grid). */
    private static int bracket(double[] grid, double x) {
        int i = 0;
        while (i < grid.length - 2 && x > grid[i + 1]) i++;
        return i;
    }

    /**
     * Forget the speed estimate and any held lead, e.g. after the pose was reset by hand.
     * Like at the start: no shooting until it settles again (SETTLE_LOOPS loops).
     */
    public void reset() {
        lastX = Double.NaN;
        lastY = Double.NaN;
        vx = 0.0;
        vy = 0.0;
        ax = 0.0;
        ay = 0.0;
        settling = SETTLE_LOOPS;
        haveHeldLead = false;
    }

    private void updateVelocity(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;   // localizer glitch: keep the old estimate
        double dt = velocityTimer.seconds();
        velocityTimer.reset();
        boolean ok = !Double.isNaN(lastX) && dt > 1e-4 && dt < 0.5;
        if (ok) {
            double rawVx = (x - lastX) / dt, rawVy = (y - lastY) / dt;
            ok = Math.hypot(rawVx, rawVy) < JUMP_SPEED_FACTOR * TOP_SPEED_IN_PER_SEC;   // else: pose jumped
            if (ok) {
                double a = VELOCITY_SMOOTHING, oldVx = vx, oldVy = vy;
                vx += a * (rawVx - vx);
                vy += a * (rawVy - vy);
                double max = MAX_ACCEL_IN_PER_SEC2, b = ACCEL_SMOOTHING;
                ax += b * (clip((vx - oldVx) / dt, max) - ax);
                ay += b * (clip((vy - oldVy) / dt, max) - ay);
            }
        }
        if (!ok || !Double.isFinite(vx + vy + ax + ay)) {   // start over, and don't shoot until it settles
            vx = 0.0;
            vy = 0.0;
            ax = 0.0;
            ay = 0.0;
            settling = SETTLE_LOOPS;
        } else if (settling > 0) {
            settling--;
        }
        lastX = x;
        lastY = y;
    }
}
