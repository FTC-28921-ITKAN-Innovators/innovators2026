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

    /** For telemetry and the rumble only: feeding uses the shot's scoring band (inWindow). */
    public static double READY_TOLERANCE_RPM = 100.0;
    /**
     * Feeding starts only this far INSIDE the scoring band, and stops as soon as the wheel leaves
     * the band itself, so it doesn't flicker on and off at the edge.
     */
    public static double WINDOW_MARGIN_RPM = 20.0;

    /** RPM added or removed by each D-pad up / down press, on top of the calculated speed. */
    public static double RPM_STEP = 100.0;
    /** The driver's adjustment can't go further than this either way. */
    public static double MAX_RPM_OFFSET = 1500.0;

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

    /** B: back to the plain calculated speed. */
    public void resetRpmOffset() { rpmOffset = 0.0; }

    public double rpmOffset() { return rpmOffset; }

    /**
     * Call every loop.
     * @param shotRpm flywheel speed the shot calculator worked out for this shot
     */
    public void update(double shotRpm) {
        if (!enabled || encoderFault) {
            targetRpm = 0.0;
        } else {
            // Calculated speed plus the driver's adjustment, kept reachable
            targetRpm = Math.max(0.0, Math.min(MAX_MOTOR_RPM * GEAR_RATIO, shotRpm + rpmOffset));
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

    /**
     * True when the wheel's ACTUAL speed is inside the band that scores from here, with
     * WINDOW_MARGIN_RPM to spare. The driver's D-pad adjustment moves the band with the target:
     * it is there to correct the model, so the band follows it.
     */
    public boolean inWindow(double minRpm, double maxRpm) {
        if (!enabled || encoderFault || Double.isNaN(minRpm) || Double.isNaN(maxRpm)) return false;
        double rpm = currentRpm();
        return rpm >= minRpm + rpmOffset + WINDOW_MARGIN_RPM && rpm <= maxRpm + rpmOffset - WINDOW_MARGIN_RPM;
    }

    /**
     * True when the wheel is too slow or too fast to score from here (e.g. it dropped after a
     * shot, or is still slowing down after the robot moved closer), or there is no band.
     */
    public boolean outsideWindow(double minRpm, double maxRpm) {
        if (!enabled || encoderFault || Double.isNaN(minRpm) || Double.isNaN(maxRpm)) return true;
        double rpm = currentRpm();
        return rpm < minRpm + rpmOffset || rpm > maxRpm + rpmOffset;
    }

    private static double flywheelRpmToTicksPerSecond(double flywheelRpm) {
        return flywheelRpm / GEAR_RATIO * TICKS_PER_REV / 60.0;
    }
}
