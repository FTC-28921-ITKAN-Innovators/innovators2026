package org.firstinspires.ftc.teamcode.shooting;

import com.pedropathing.math.Pose;

import java.util.Map;
import java.util.TreeMap;

/**
 * Extra turret aim for each shot angle, because the robot missed more from the sides than from
 * straight in front of the CELL. The team asked for this.
 *
 * SHOT ANGLE: stand at the robot and look at the CELL. Straight = the robot is right across from the
 * CELL (same y as its mouth). Positive = the robot is to the RIGHT of straight, negative = to the
 * LEFT, in degrees. It's the same on both alliances.
 *
 * AIM_DEG: how many degrees to turn the turret on top of the normal aim, like the D-pad trim:
 * positive = more to the left (counterclockwise), negative = more to the right.
 *
 * All 0 until measured. To measure: Distance Table Tuner, park at an angle, D-pad left / right until
 * shots go in, press X. Copy the two lines it shows into this file.
 */
public final class AngleTable {

    private AngleTable() {}

    /** Shot angles, degrees, smallest first. */
    // -32: measured with the Distance Table Tuner, Dec 24 2026 (red). The others are not measured yet.
    public static double[] ANGLE_DEG = {-60, -32, 0, 30, 60};

    /** Extra turret aim at that angle, degrees. Same length as ANGLE_DEG. */
    public static double[] AIM_DEG = {0, -8.7, 0, 0, 0};

    /** A saved point replaces any row closer than this, degrees. */
    private static final double SAME_ROW_DEG = 7.5;

    /** The shot angle (see the top of this file) from this spot to this CELL mouth, degrees. */
    public static double shotAngleDeg(Pose from, Pose mouth) {
        double dx = from.x() - mouth.x(), dy = from.y() - mouth.y();
        double deg = Math.toDegrees(Math.atan2(dy, dx)) - (dx >= 0 ? 0.0 : 180.0);
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    /** Extra aim for any angle: in between two rows it's a straight line; past the ends, the end row. */
    public static double aimFor(double angleDeg) {
        if (!Double.isFinite(angleDeg)) return 0.0;
        int last = ANGLE_DEG.length - 1;
        if (angleDeg <= ANGLE_DEG[0]) return AIM_DEG[0];
        if (angleDeg >= ANGLE_DEG[last]) return AIM_DEG[last];
        int i = 1;
        while (ANGLE_DEG[i] < angleDeg) i++;
        double part = (angleDeg - ANGLE_DEG[i - 1]) / (ANGLE_DEG[i] - ANGLE_DEG[i - 1]);
        return AIM_DEG[i - 1] + part * (AIM_DEG[i] - AIM_DEG[i - 1]);
    }

    /** Distance Table Tuner: put a measured point in the table (kept until the robot app restarts). */
    public static void save(double angleDeg, double aimDeg) {
        TreeMap<Double, Double> rows = new TreeMap<>();
        for (int i = 0; i < ANGLE_DEG.length; i++) {
            if (Math.abs(ANGLE_DEG[i] - angleDeg) >= SAME_ROW_DEG) rows.put(ANGLE_DEG[i], AIM_DEG[i]);
        }
        rows.put((double) Math.round(angleDeg), Math.round(aimDeg * 10) / 10.0);
        double[] angles = new double[rows.size()], aims = new double[rows.size()];
        int i = 0;
        for (Map.Entry<Double, Double> row : rows.entrySet()) {
            angles[i] = row.getKey();
            aims[i++] = row.getValue();
        }
        ANGLE_DEG = angles;
        AIM_DEG = aims;
    }

    /** One array as the numbers to paste into this file (one decimal). */
    public static String list(double[] values) {
        StringBuilder text = new StringBuilder("{");
        for (int i = 0; i < values.length; i++) {
            double v = Math.round(values[i] * 10) / 10.0;
            text.append(i == 0 ? "" : ", ").append(v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v));
        }
        return text.append("}").toString();
    }
}
