package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Field positions in Pedro coordinates (inches, 0 to 144), the same frame as the Pedro
 * visualizer and the auto path files in paths/.
 *
 * How the BIOBUZZ field sits in this frame (Competition Manual, and the team's auto paths):
 *   - the audience is at the bottom (low y), looking up the field;
 *   - RED's drivers stand on the LEFT wall (x = 0), BLUE's on the RIGHT wall (x = 144);
 *   - the field is the same after half a turn about its middle (the GARDENs are in opposite
 *     corners: blue's at the top right, red's at the bottom left).
 *
 * The HIVE frame sits in the middle of the field, holding a red HIVE (left) and a blue HIVE
 * (right). Each HIVE's beam runs along y, with a CELL at each end; one end is raised. Shots go
 * into the raised CELL's mouth, which sits MOUTH_OFFSET_IN from the HIVE's pivot toward that end.
 * Each time a HIVE tips, its raised end swaps (gamepad 2 Y in TeleOp).
 *
 * TODO: check the HIVE centres on the real field: drive the turret pivot right under each HIVE's
 *       pivot and copy the X/Y from telemetry.
 */
public final class FieldConstants {

    private FieldConstants() {}

    public enum Alliance { BLUE, RED }

    /** Which end of a HIVE is raised: the top end (high y, the rear wall) or the bottom end (low y, the audience). */
    public enum End { HIGH_Y, LOW_Y }

    /**
     * HIVE pivots, seen from above. From the field drawing used for the scoring map:
     * blue x 74.5 to 95.5, red x 49.5 to 69.5, both y 52 to 94 (the manual: frame 49.5 in wide,
     * in the middle of the field). The auto paths keep about 3 in from the blue HIVE's side.
     */
    public static Pose BLUE_HIVE = new Pose(84.5, 72);
    public static Pose RED_HIVE = new Pose(59.5, 72);

    /** HIVE pivot to the middle of the raised CELL's mouth, seen from above (official field CAD, as in the web app). */
    public static double MOUTH_OFFSET_IN = 15.7;

    /**
     * Raised end at the START of a match. The manual says the CELL that points at a FLOWER starts
     * tilted DOWN. For blue that should be the bottom CELL (it points at the blue end wall FLOWER),
     * so the top is raised; for red the other way round. TODO: check on the real field.
     * The TeleOp button changes the current values below, not these.
     */
    public static End BLUE_RAISED_AT_START = End.HIGH_Y;
    public static End RED_RAISED_AT_START = End.LOW_Y;

    /** Raised end right now. Kept from auto into TeleOp (same app run). */
    private static End blueRaised = BLUE_RAISED_AT_START;
    private static End redRaised = RED_RAISED_AT_START;

    /**
     * Where the robot is placed when TeleOp starts without an autonomous before it: the auto
     * paths' start points, so the robot can be set up the same way for both.
     */
    public static Pose BLUE_START = new Pose(80, 132.5, Math.toRadians(0));
    public static Pose RED_START = new Pose(61.5, 9, Math.toRadians(180));

    /**
     * Field-centric "forward" (and the Options heading reset): straight away from that alliance's
     * drivers. Blue's drivers are at the right wall, so forward points left (180°); red's the other way.
     */
    public static double BLUE_FORWARD_DEG = 180.0;
    public static double RED_FORWARD_DEG = 0.0;

    public static Pose hiveFor(Alliance alliance) {
        return alliance == Alliance.BLUE ? BLUE_HIVE : RED_HIVE;
    }

    public static End raisedEnd(Alliance alliance) {
        return alliance == Alliance.BLUE ? blueRaised : redRaised;
    }

    /** The HIVE tipped: its other end is raised now. */
    public static void flipRaisedEnd(Alliance alliance) {
        if (alliance == Alliance.BLUE) blueRaised = other(blueRaised);
        else redRaised = other(redRaised);
    }

    /** Back to the start-of-match raised ends (call at the start of an autonomous). */
    public static void resetRaisedEnds() {
        blueRaised = BLUE_RAISED_AT_START;
        redRaised = RED_RAISED_AT_START;
    }

    /** Set the raised end directly (the autos leave it at the end they last shot at). */
    public static void setRaisedEnd(Alliance alliance, End end) {
        if (alliance == Alliance.BLUE) blueRaised = end;
        else redRaised = end;
    }

    /** The shot calculator's target: the middle of this alliance's raised CELL's mouth, seen from above. */
    public static Pose goalFor(Alliance alliance) {
        return mouthFor(alliance, raisedEnd(alliance));
    }

    /** Middle of the mouth of this alliance's CELL at that end, as if it were raised, seen from above. */
    public static Pose mouthFor(Alliance alliance, End end) {
        Pose hive = hiveFor(alliance);
        double dy = end == End.HIGH_Y ? MOUTH_OFFSET_IN : -MOUTH_OFFSET_IN;
        return new Pose(hive.x(), hive.y() + dy);
    }

    /** The end of this alliance's HIVE on the same side as a spot: from below the pivot only the bottom CELL can be scored. */
    public static End endFacing(Alliance alliance, Pose spot) {
        return spot.y() >= hiveFor(alliance).y() ? End.HIGH_Y : End.LOW_Y;
    }

    public static Pose startFor(Alliance alliance) {
        return alliance == Alliance.BLUE ? BLUE_START : RED_START;
    }

    /** Field-centric "forward" for this alliance, radians. */
    public static double forwardFor(Alliance alliance) {
        return Math.toRadians(alliance == Alliance.BLUE ? BLUE_FORWARD_DEG : RED_FORWARD_DEG);
    }

    private static End other(End end) {
        return end == End.HIGH_Y ? End.LOW_Y : End.HIGH_Y;
    }
}
