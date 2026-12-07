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
 * scoring band and the turret lead for that motion. The release point is predicted LATENCY_SEC
 * ahead, for the delay between "fire" and the ball leaving.
 */
public class ShotCalculator {

    public static boolean SHOOT_ON_THE_MOVE = true;
    /** Time from "fire" to the ball leaving the shooter (feed + travel through rollers). */
    public static double LATENCY_SEC = 0.10;
    /** Smoothing for the velocity estimate: 0..1, higher = follows faster but noisier. */
    public static double VELOCITY_SMOOTHING = 0.3;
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

        Solution(boolean valid, String problem, double rpm, double minRpm, double maxRpm, Pose aimPoint,
                 double leadDeg, double distanceIn, double timeOfFlightSec, double radial, double sideways) {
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
        }

        public double robotSpeedInPerSec() { return Math.hypot(radialInPerSec, sidewaysInPerSec); }
    }

    private static final double[] DIST = ShotTable.DISTANCE_IN;

    // Velocity estimate of the turret pivot, field frame, inches per second
    private final ElapsedTime velocityTimer = new ElapsedTime();
    private double lastX = Double.NaN, lastY = Double.NaN;
    private double vx = 0.0, vy = 0.0;
    private boolean wasValid = false;
    private boolean wasMoving = false;
    // Start from a mid-range speed so the flywheel spins up even before the first good shot
    private double lastGoodRpm = ShotTable.RPM[ShotTable.RPM.length / 2];
    private final double[] moving = new double[4];

    /**
     * Call every loop.
     * @param robot current robot pose (Pedro, inches / radians)
     * @param goal  middle of the raised cell's mouth on the field (inches)
     */
    public Solution solve(Pose robot, Pose goal) {
        Pose pivot = Turret.pivotPose(robot);
        updateVelocity(pivot.x(), pivot.y());
        double speed = Math.hypot(vx, vy);
        boolean isMoving = SHOOT_ON_THE_MOVE
                && speed > (wasMoving ? STILL_SPEED_IN_PER_SEC : MOVING_SPEED_IN_PER_SEC);
        wasMoving = isMoving;
        double mvx = isMoving ? vx : 0.0, mvy = isMoving ? vy : 0.0;

        // Where the ball will actually leave from, after the shooting delay
        double px = pivot.x() + mvx * LATENCY_SEC, py = pivot.y() + mvy * LATENCY_SEC;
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

        // The turret turns from where it is NOW: aim along the release point's line to the cell,
        // turned by the lead. Pointing directions match even though the start points differ.
        double aim = bearing + Math.toRadians(leadDeg);
        double reach = Double.isNaN(distance) ? 0.0 : distance;
        Pose aimPoint = new Pose(pivot.x() + reach * Math.cos(aim), pivot.y() + reach * Math.sin(aim));

        wasValid = problem == null;
        if (problem != null) {
            return new Solution(false, problem, lastGoodRpm, Double.NaN, Double.NaN, aimPoint, leadDeg,
                    distance, Double.NaN, radial, sideways);
        }
        lastGoodRpm = rpm;
        return new Solution(true, null, rpm, minRpm, maxRpm, aimPoint, leadDeg, distance,
                lookup(ShotTable.TIME_OF_FLIGHT_SEC, distance), radial, sideways);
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

    /** Index of the grid cell holding x: grid[i] <= x <= grid[i + 1] (x already inside the grid). */
    private static int bracket(double[] grid, double x) {
        int i = 0;
        while (i < grid.length - 2 && x > grid[i + 1]) i++;
        return i;
    }

    private void updateVelocity(double x, double y) {
        if (Double.isNaN(x) || Double.isNaN(y)) return;   // localizer glitch: keep the old estimate
        double dt = velocityTimer.seconds();
        velocityTimer.reset();
        if (!Double.isNaN(lastX) && dt > 1e-4 && dt < 0.5) {
            double a = VELOCITY_SMOOTHING;
            vx += a * ((x - lastX) / dt - vx);
            vy += a * ((y - lastY) / dt - vy);
        } else {
            vx = 0.0;
            vy = 0.0;
        }
        lastX = x;
        lastY = y;
    }
}
