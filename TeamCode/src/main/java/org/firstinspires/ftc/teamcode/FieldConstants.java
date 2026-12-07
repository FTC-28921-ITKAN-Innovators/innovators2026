package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Field positions in Pedro coordinates (inches).
 *
 * TODO: measure these. Easiest way: drive the robot (turret pivot) right up to each
 *       goal's aim point and copy the X/Y shown on the TeleOp telemetry.
 *
 * Goals are the shot calculator's target: the middle of the RAISED HIVE cell's mouth, seen
 * from above (about 15.7 in from the HIVE pivot toward the robot, along the beam). The
 * placeholder values below are still last season's corners. In BIOBUZZ the raised cell
 * switches ends each time the HIVE tips.
 */
public final class FieldConstants {

    private FieldConstants() {}

    public enum Alliance { BLUE, RED }

    public static Pose BLUE_GOAL = new Pose(12, 132);
    public static Pose RED_GOAL = new Pose(132, 132);

    /**
     * Where the robot is placed when TeleOp starts without an autonomous before it.
     * The heading should point AWAY from that alliance's drivers: field-centric uses
     * it as "forward".
     * TODO: measure your real starting spots.
     */
    public static Pose BLUE_START = new Pose(24, 24, Math.toRadians(90));
    public static Pose RED_START = new Pose(120, 24, Math.toRadians(90));

    public static Pose goalFor(Alliance alliance) {
        return alliance == Alliance.BLUE ? BLUE_GOAL : RED_GOAL;
    }

    public static Pose startFor(Alliance alliance) {
        return alliance == Alliance.BLUE ? BLUE_START : RED_START;
    }
}
