package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Flywheel on a SWYFT 1:1 motor (6000 RPM free, 28 encoder ticks per rev).
 * Speed is held by the hub's built-in velocity PIDF.
 */
public class Flywheel {

    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD; // TODO: check spin direction
    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 1.0;           // flywheel turns per motor turn: direct 1:1
    public static double MAX_MOTOR_RPM = 6000.0;

    public static double READY_TOLERANCE_RPM = 100.0;
    /**
     * While shooting, this far BELOW target counts as too slow: feeding stops and the
     * blocker closes. Bigger than READY_TOLERANCE_RPM so it doesn't flicker on and off.
     */
    public static double TOO_SLOW_RPM = 150.0;

    /** RPM added or removed by each D-pad up / down press, on top of the distance speed. */
    public static double RPM_STEP = 100.0;
    /** The driver's adjustment can't go further than this either way. */
    public static double MAX_RPM_OFFSET = 1500.0;

    /**
     * Distance to goal (inches) -> flywheel RPM. Linear interpolation between rows.
     * TODO: fill in by test-shooting from a few distances.
     */
    public static double[][] DISTANCE_TO_RPM = {
            {36, 2800},
            {60, 3200},
            {84, 3600},
            {108, 4000},
            {132, 4400},
    };

    // Hub velocity PIDF. F = 32767 / max ticks per second is REV's starting point.
    public static double P = 1.2, I = 0.12, D = 0.0;

    private final DcMotorEx motor;
    private boolean enabled = false;
    private double rpmOffset = 0.0;
    private double targetRpm = 0.0;
    private double lastCommandedTps = Double.NaN;
    private boolean velocityControl = false;
    private boolean encoderFault = false;
    private final ElapsedTime sinceSpinUp = new ElapsedTime();

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        motor.setDirection(DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't slam
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // PIDF is stored per mode on the hub, so set it for RUN_USING_ENCODER up front
        double maxTicksPerSecond = MAX_MOTOR_RPM * TICKS_PER_REV / 60.0;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, 32767.0 / maxTicksPerSecond));

        // Start idle and coasting; update() switches to velocity control when needed
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** A button. Also clears an encoder fault so the driver can try again. */
    public void toggle() {
        enabled = !enabled;
        encoderFault = false;
    }
    public void setEnabled(boolean on) { enabled = on; }
    public boolean enabled() { return enabled; }

    /** D-pad up: shoot a bit faster. */
    public void increaseRpm() {
        rpmOffset = Math.min(rpmOffset + RPM_STEP, MAX_RPM_OFFSET);
    }

    /** D-pad down: shoot a bit slower. */
    public void decreaseRpm() {
        rpmOffset = Math.max(rpmOffset - RPM_STEP, -MAX_RPM_OFFSET);
    }

    /** B: back to the plain distance-based speed. */
    public void resetRpmOffset() { rpmOffset = 0.0; }

    public double rpmOffset() { return rpmOffset; }

    /** Call every loop with the current distance from the turret to the goal. */
    public void update(double distanceToGoalInches) {
        if (!enabled || encoderFault) {
            targetRpm = 0.0;
        } else {
            // Speed from the distance table plus the driver's adjustment, kept reachable
            targetRpm = Math.max(0.0, Math.min(MAX_MOTOR_RPM * GEAR_RATIO,
                    rpmForDistance(distanceToGoalInches) + rpmOffset));
        }

        double tps = flywheelRpmToTicksPerSecond(targetRpm);
        if (tps == 0.0) {
            if (velocityControl) {
                // In RUN_USING_ENCODER, power 0 means "hold 0 RPM" and the hub would
                // brake the wheel hard. Leave velocity mode so FLOAT really coasts.
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                velocityControl = false;
            }
            if (lastCommandedTps != 0.0) {
                motor.setPower(0.0);
                lastCommandedTps = 0.0;
            }
        } else {
            if (!velocityControl) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                velocityControl = true;
                lastCommandedTps = Double.NaN;   // force the velocity to be sent again
                sinceSpinUp.reset();
            }
            if (tps != lastCommandedTps) {
                motor.setVelocity(tps);
                lastCommandedTps = tps;
            }
            if (encoderSuspect()) {
                // With no speed feedback the hub ramps to full power: shut it down
                encoderFault = true;
                enabled = false;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                velocityControl = false;
                motor.setPower(0.0);
                lastCommandedTps = 0.0;
                targetRpm = 0.0;
            }
        }
    }

    /** True after the flywheel shut itself off because its encoder read ~0. A clears it. */
    public boolean encoderFault() { return encoderFault; }

    /** Turn off and coast down right away (no update() call needed). */
    public void stop() {
        enabled = false;
        update(0.0);
    }

    /**
     * True when the wheel has been told to spin for a while but the encoder still reads
     * almost nothing: the encoder cable is probably unplugged, so atSpeed() never fires.
     */
    public boolean encoderSuspect() {
        return velocityControl && sinceSpinUp.seconds() > 2.0 && Math.abs(currentRpm()) < 100.0;
    }

    public double targetRpm() { return targetRpm; }

    public double currentRpm() {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV * GEAR_RATIO;
    }

    public boolean atSpeed() {
        return enabled && !encoderFault && targetRpm > 0
                && Math.abs(currentRpm() - targetRpm) <= READY_TOLERANCE_RPM;
    }

    /** Spinning, but dropped well below its target (e.g. right after a shot). */
    public boolean tooSlow() {
        return enabled && targetRpm > 0 && currentRpm() < targetRpm - TOO_SLOW_RPM;
    }

    private static double flywheelRpmToTicksPerSecond(double flywheelRpm) {
        return flywheelRpm / GEAR_RATIO * TICKS_PER_REV / 60.0;
    }

    static double rpmForDistance(double distance) {
        double[][] t = DISTANCE_TO_RPM;
        if (distance <= t[0][0]) return t[0][1];
        for (int i = 1; i < t.length; i++) {
            if (distance <= t[i][0]) {
                double f = (distance - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return t[i - 1][1] + f * (t[i][1] - t[i - 1][1]);
            }
        }
        return t[t.length - 1][1];
    }
}
