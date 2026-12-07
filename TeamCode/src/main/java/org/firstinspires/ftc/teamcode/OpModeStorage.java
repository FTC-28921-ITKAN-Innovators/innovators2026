package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Values shared between OpModes. Static fields keep their value until the
 * robot app restarts, so an autonomous can hand its state to TeleOp.
 *
 * At the end of an autonomous:
 *   @Override public void stop() { OpModeStorage.lastPose = follower.pose(); }
 */
public final class OpModeStorage {

    private OpModeStorage() {}

    /**
     * Pose handed from autonomous to TeleOp. Only autos set it; TeleOp uses it once and
     * clears it when it starts, so a later TeleOp never starts from a stale position.
     */
    public static Pose lastPose = null;

    /** Alliance picked in auto (or in TeleOp init). */
    public static FieldConstants.Alliance alliance = FieldConstants.Alliance.BLUE;

    /**
     * True once the turret encoder has been zeroed with the turret facing forward.
     * Hub encoder counts survive between OpModes, so TeleOp must not re-zero after auto.
     */
    public static boolean turretHomed = false;
}
