package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

/**
 * For the no-turret TeleOps: the shooter is fixed to the robot, so the whole robot turns to
 * aim. Works out the turn power that points the shooter along the shot calculator's aim.
 *
 * Same idea as the turret's control (see Turret.controlPower): P on the heading error, KS to
 * get the drive turning, a feedforward for how fast the aim direction swings while the robot
 * drives, and D on the gap between the robot's turn rate and that expected rate.
 * No hardware here, so it can be tested on a laptop. Gains are untuned placeholders.
 */
public final class HeadingAim {

    private HeadingAim() {}

    /**
     * Which way the shooter points, degrees counterclockwise from the robot's front (the
     * intake side). The turret is held straight, so this matches Turret.STRAIGHT_DEG:
     * -90 = out the right side, the way it faces the HIVE at the start of auto.
     */
    public static double SHOOTER_FACING_DEG = -90.0;

    // ---- Controller (TODO: tune on the robot) ----
    // Starting values from a laptop simulation (drive turn rate 220-400 deg/s, 0.12-0.2 s lag):
    // a 180 degree turn settles in about 1 s with under 4 degrees of overshoot.
    public static double KP = 0.02;           // turn power per degree of heading error
    public static double KD = 0.0025;         // turn power per deg/s of turn rate past the expected rate
    public static double KS = 0.05;           // power to get the drive turning (faded in near target)
    public static double FF = 1.0;            // 1.0 = turn at exactly the aim's swing rate
    public static double MAX_POWER = 0.8;     // the driver can still drive while it turns
    /**
     * Robot turn rate at full turn power, deg/s. TODO: measure it: spin in place at full right
     * stick and read "turn rate" on the telemetry. About 300 is a guess for this drive.
     */
    public static double MAX_TURN_DEG_PER_SEC = 300.0;
    /** Aimed well enough to shoot, degrees. Same as the turret's ON_TARGET_DEG. */
    public static double ON_TARGET_DEG = 2.0;
    public static double TRIM_STEP_DEG = 2.0;       // driver's D-pad: big steps
    public static double FINE_TRIM_STEP_DEG = 0.5;  // operator's bumpers: small steps

    /**
     * Heading error in degrees (positive = turn counterclockwise): how far the robot must turn
     * so the shooter points from the shooter pivot toward the aim point, plus the driver's trim.
     * NaN if there is no aim point.
     */
    public static double errorDeg(Pose robot, Pose aimPoint, double trimDeg) {
        Pose pivot = Turret.pivotPose(robot);
        double dx = aimPoint.x() - pivot.x(), dy = aimPoint.y() - pivot.y();
        if (!(Math.hypot(dx, dy) > 1.0)) return Double.NaN;   // also catches NaN
        double aim = Math.atan2(dy, dx);
        double shooter = robot.heading() + Math.toRadians(SHOOTER_FACING_DEG);
        double e = aim + Math.toRadians(trimDeg) - shooter;
        return Math.toDegrees(Math.atan2(Math.sin(e), Math.cos(e)));   // wrapped to +-180
    }

    /**
     * Turn power (positive = counterclockwise), clipped to +-MAX_POWER.
     * @param errorDeg          from errorDeg()
     * @param robotTurnDegPerSec robot turn rate now, deg/s (counterclockwise positive)
     * @param aimRateDegPerSec  how fast the aim direction swings on the field, deg/s
     *                          (ShotCalculator.Solution.aimRateDegPerSec)
     */
    public static double turnPower(double errorDeg, double robotTurnDegPerSec, double aimRateDegPerSec) {
        if (Double.isNaN(errorDeg)) return 0.0;
        double expected = Double.isFinite(aimRateDegPerSec) ? aimRateDegPerSec : 0.0;
        double turnRate = Double.isFinite(robotTurnDegPerSec) ? robotTurnDegPerSec : 0.0;
        double power = KP * errorDeg
                - KD * (turnRate - expected)
                + Math.copySign(KS * Math.min(1.0, Math.abs(errorDeg) / ON_TARGET_DEG), errorDeg)
                + FF * expected / MAX_TURN_DEG_PER_SEC;
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
    }

    public static boolean onTarget(double errorDeg) {
        return Math.abs(errorDeg) <= ON_TARGET_DEG;   // false for NaN
    }
}
