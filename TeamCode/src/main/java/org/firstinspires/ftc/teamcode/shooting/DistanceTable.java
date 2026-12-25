package org.firstinspires.ftc.teamcode.shooting;

import java.util.Map;
import java.util.TreeMap;

/**
 * Flywheel speed for each distance, in encoder ticks per second. The turret TeleOps use this.
 *
 * Measured on the robot (Dec 24 2026). Re-measure if the shooter changes. To measure: park at a distance (Driver Station, "Flywheel speed" line), press
 * D-pad up / down until shots go in, and write down the distance and the ticks/s.
 */
public final class DistanceTable {

    private DistanceTable() {}

    /** Inches from the turret to the middle of the CELL mouth, smallest first. */
    // Measured on the robot with the Distance Table Tuner, Dec 24 2026 (red). 105 in was dropped:
    // the robot can't get that far on the field. Past 93 in it uses the 93 in speed.
    public static double[] DISTANCE_IN = {37, 47, 57, 67, 81, 93};

    /** Flywheel speed at that distance, ticks per second. Same length as DISTANCE_IN. */
    public static double[] TICKS_PER_SEC = {969, 1017, 1018, 1049, 1089, 1150};

    /** A saved point replaces any row closer than this, inches. */
    private static final double SAME_ROW_IN = 5.0;

    /** Distance Table Tuner: put a measured point in the table (kept until the robot app restarts). */
    public static void save(double distanceIn, double ticks) {
        TreeMap<Double, Double> rows = new TreeMap<>();
        for (int i = 0; i < DISTANCE_IN.length; i++) {
            if (Math.abs(DISTANCE_IN[i] - distanceIn) >= SAME_ROW_IN) rows.put(DISTANCE_IN[i], TICKS_PER_SEC[i]);
        }
        rows.put((double) Math.round(distanceIn), (double) Math.round(ticks));
        double[] distances = new double[rows.size()], speeds = new double[rows.size()];
        int i = 0;
        for (Map.Entry<Double, Double> row : rows.entrySet()) {
            distances[i] = row.getKey();
            speeds[i++] = row.getValue();
        }
        DISTANCE_IN = distances;
        TICKS_PER_SEC = speeds;
    }

    /** One array as the numbers to paste into this file. */
    public static String list(double[] values) {
        StringBuilder text = new StringBuilder("{");
        for (int i = 0; i < values.length; i++) {
            text.append(i == 0 ? "" : ", ").append(Math.round(values[i]));
        }
        return text.append("}").toString();
    }

    /** Speed for any distance: in between two rows it's a straight line; past the ends, the end row. */
    public static double ticksFor(double distanceIn) {
        int last = DISTANCE_IN.length - 1;
        if (distanceIn <= DISTANCE_IN[0]) return TICKS_PER_SEC[0];
        if (distanceIn >= DISTANCE_IN[last]) return TICKS_PER_SEC[last];
        int i = 1;
        while (DISTANCE_IN[i] < distanceIn) i++;
        double part = (distanceIn - DISTANCE_IN[i - 1]) / (DISTANCE_IN[i] - DISTANCE_IN[i - 1]);
        return TICKS_PER_SEC[i - 1] + part * (TICKS_PER_SEC[i] - TICKS_PER_SEC[i - 1]);
    }
}
