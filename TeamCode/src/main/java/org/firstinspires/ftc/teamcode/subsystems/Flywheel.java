package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Flywheel on a SWYFT 1:1 motor (6000 RPM free, 28 encoder ticks per rev).
 *
 * Speed control (CONTROL):
 *  - BANG_BANG (in use): one fixed speed, FIXED_TICKS_PER_SEC (1000 ticks/s, about 2140 rpm), from
 *    Start to the end of the match, in every TeleOp and auto. Full power while the wheel is slower
 *    than that, motor off (coasting) while it is faster. The shot table's speed, the idle speed and
 *    the D-pad adjustment are all ignored; feeding waits until the wheel is within
 *    READY_TOLERANCE_RPM of the fixed speed.
 *  - HUB_PIDF: the hub's built-in velocity PIDF, run by the hub itself.
 *  - HYBRID (not tuned yet), worked out in this code every loop: the best of bang-bang and PIDF.
 *      - More than BANG_BELOW_RPM under the target: full power, the fastest way back up after a shot.
 *      - Near the target: feedforward + PI. Power = (KS + KV x target + KP x error + I) / battery volts.
 *        Dividing by the battery voltage keeps the speed the same as the battery runs down.
 *      - More than COAST_ABOVE_RPM over the target: motor off, the wheel coasts down. Power never
 *        goes below 0, so the motor never drives the wheel backwards.
 */
public class Flywheel {

    public enum Control { BANG_BANG, HYBRID, HUB_PIDF }
    /**
     * BANG_BANG at one fixed speed: the team asked for it. (The untuned HYBRID made the motor surge
     * on and off with two different motors.) HYBRID or HUB_PIDF go back to the shot table's speeds.
     */
    public static Control CONTROL = Control.BANG_BANG;

    /**
     * BANG_BANG only: the one speed the wheel holds all match, in encoder ticks per second (what
     * motor.getVelocity() returns). 1000 ticks/s x 60 / 28 ticks per rev = about 2140 rpm.
     */
    public static double FIXED_TICKS_PER_SEC = 1000.0;

    // ---- HYBRID control. Placeholders: tune with the Flywheel Idle Test (hold A) ----
    /** Full power while the wheel is more than this many rpm under the target. */
    /**
     * Full power stops this far under the target, then feedforward + PI brings the wheel in.
     * Lower = quicker, but the speed reading lags a loop, so too low overshoots out of the band.
     * Too high is bad as well: the I part builds up on the slow way in and overshoots.
     * With 4 SWYFT 72 mm steel flywheels (about 5200 g cm^2) the wheel gains about 25 rpm per
     * loop at full power, and 150 lands on the target in the desktop simulation.
     */
    public static double BANG_BELOW_RPM = 150.0;
    /** Motor off (the wheel coasts) while it is more than this many rpm over the target. */
    public static double COAST_ABOVE_RPM = 100.0;
    /** Volts to get the wheel turning at all (friction). */
    public static double KS_VOLTS = 0.4;
    /** Volts per rpm to hold a speed: 12 V / 6000 rpm free speed = 0.002, plus belt and roller drag. */
    public static double KV_VOLTS_PER_RPM = 0.0021;
    /** Extra volts per rpm of error, near the target. */
    public static double KP_VOLTS_PER_RPM = 0.02;
    /** Volts added per second for each rpm of error (fixes a KV that is a bit off). */
    public static double KI_VOLTS_PER_RPM_SEC = 0.02;
    /** The I part never goes past this many volts either way. */
    public static double I_MAX_VOLTS = 1.5;
    /** Battery voltage is read this often, seconds. Each read is an extra message to the hub. */
    public static double VOLTAGE_PERIOD_SEC = 0.25;
    /** Each new reading moves the battery voltage used this fraction of the way (smooths dips). */
    public static double VOLTAGE_SMOOTHING = 0.3;
    /** Power changes smaller than this are not sent (each send is a message to the hub). */
    public static double POWER_DEADBAND = 0.005;
    /** The power is sent again this often even if it hasn't changed, seconds (in case a hub reset). */
    public static double RESEND_SEC = 0.5;

    /**
     * FORWARD: the team saw REVERSE spin the wheel the wrong way on the robot (and FORWARD before
     * that, so it has been flipped twice: check it on the robot). The SDK flips the encoder
     * reading with the direction, so the speed still reads positive when shooting.
     */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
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

    /**
     * ONE BALL AT A TIME (bang-bang). The team saw the 1st ball go in and the next three fall short:
     * the balls went in back to back while the wheel was still slow from the one before. Now feeding
     * stops as soon as the wheel is FEED_STOP_DROP_RPM under its speed (a ball just went through),
     * and starts again only once it is back within FEED_START_RPM. A ball slows this heavy wheel by
     * very roughly 100+ rpm (estimate, not measured). Both use a quick speed read (the middle of the
     * last 3 reads), because the spike filter sees a drop about 6 loops late.
     */
    public static double FEED_STOP_DROP_RPM = 50.0;   // was 80: a couple still went short
    public static double FEED_START_RPM = 15.0;       // was 40: wait until it is fully back up
    /**
     * Bang-bang: no ball goes while the wheel is more than this over its speed (was 200). Team: in
     * one burst from one spot, some balls went over and some under, so every ball should leave at
     * the same speed.
     */
    public static double FEED_MAX_OVER_RPM = 20.0;   // was 40: robot showed 2229 vs 2143 rpm in one burst
    /**
     * Bang-bang switches on the quick speed (middle of the last 3 reads) instead of the slow spike
     * filter (2nd highest of 7, which sees a ball's drop about 6 loops late and reads high). The
     * wheel recovers sooner and swings less around its speed. false = the old way. It may shoot a
     * little harder at the same setting: D-pad down if everything goes long.
     */
    public static boolean BANG_ON_QUICK = true;

    /**
     * Fixed flywheel speed for the "(simple shoot)" TeleOps (no distance table, no aiming).
     * About the middle of the shot table's range (2568 to 3544 rpm over 33 to 110 in).
     * The D-pad up / down adjustment is still added on top.
     */
    public static double SIMPLE_SHOOT_RPM = 3000.0;

    /**
     * Speed the wheel idles at whenever it isn't shooting, in TeleOp and in auto, so a shot only
     * has a little way to spin up (the shot table runs from 2568 to 3544 rpm). The D-pad
     * adjustment is not added to it.
     */
    public static double IDLE_RPM = 2500.0;

    /** RPM added or removed by each D-pad up / down press, on top of the calculated speed. */
    public static double RPM_STEP = 100.0;
    /** The driver's adjustment can't go further than this either way. */
    public static double MAX_RPM_OFFSET = 1500.0;

    // HUB_PIDF only: hub velocity PIDF. F = 32767 / max ticks per second is REV's starting point.
    public static double P = 1.2, I = 0.12, D = 0.0;

    private final DcMotorEx motor;
    private final VoltageSensor battery;
    private boolean enabled = false;
    private double rpmOffset = 0.0;
    private double targetRpm = 0.0;
    private double lastCommandedTps = Double.NaN;
    private double lastPower = Double.NaN;      // last power sent in HYBRID / coast
    private boolean velocityControl = false;    // motor is in RUN_USING_ENCODER (HUB_PIDF)
    private boolean spinning = false;           // the motor is being driven (either control)
    private boolean encoderFault = false;
    /**
     * When the encoder fails: false = shut the wheel off (the safe default for every OpMode).
     * true = keep running open loop at a power worked out from the wanted speed (no feedback),
     * and call atSpeed() true 2 s after each spin-up starts, so the robot can still shoot.
     */
    public static boolean openLoopOnFault = false;
    private final ElapsedTime sinceFault = new ElapsedTime();
    private boolean openLoopWanted = false;
    private String faultReason = "";           // why the last encoder fault happened (for the Driver Station)
    private final Hybrid hybrid = new Hybrid();
    /**
     * Throws away noisy encoder reads. The Auto Tuner saw this wheel's speed read -1900 to 0 rpm
     * for a moment at high power while the motor current showed it was really spinning fast. The 2nd
     * highest of the last 7 reads ignores those drops. Costs about 3 loops of delay. Turn it off only to see the raw readings.
     */
    public static boolean FILTER_ENCODER = true;
    private final VelocityFilter velocityFilter = new VelocityFilter();
    private double filteredTps = 0.0;
    private double volts = Double.NaN;
    private final ElapsedTime sinceSpinUp = new ElapsedTime();
    private final ElapsedTime sinceVoltage = new ElapsedTime();
    private final ElapsedTime sinceSend = new ElapsedTime();
    private Control lastControl = CONTROL;
    private final ElapsedTime loopTimer = new ElapsedTime();

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooter1");   // Expansion Hub motor port 2
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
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
    /** Try again after an encoder fault (it trips again within 2 s if the encoder still reads nothing). */
    public void clearFault() { encoderFault = false; }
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
     * Call every loop while shooting.
     * @param shotRpm flywheel speed the shot calculator worked out for this shot. NaN (no shot
     *                possible from here) idles at IDLE_RPM instead. 0 coasts.
     */
    public void update(double shotRpm) {
        if (Double.isNaN(shotRpm) || Double.isInfinite(shotRpm)) run(IDLE_RPM);
        else if (shotRpm <= 0.0) run(0.0);
        else run(shotRpm + rpmOffset);   // calculated speed plus the driver's adjustment
    }

    /** Call every loop instead of update() when not shooting: spin at IDLE_RPM. */
    public void idle() {
        run(IDLE_RPM);
    }

    private double bangTarget = Double.NaN;

    /** BANG_BANG only: hold this speed (ticks/s) instead of FIXED_TICKS_PER_SEC. Turret TeleOps use it. */
    public void setBangTarget(double ticksPerSec) { bangTarget = ticksPerSec; }

    private double bangTicks() {
        return Double.isNaN(bangTarget) ? FIXED_TICKS_PER_SEC : bangTarget;
    }

    private final double[] quick = new double[3];
    private int quickCount = 0, quickNext = 0;
    private double quickTps = 0.0;

    // Shot log: the wheel's top speed just before each ball's drop, so the team can see whether
    // the balls leave at the same speed (newest first, rpm).
    private final double[] shotRpms = new double[4];
    private int shotCount = 0;
    private boolean shotArmed = false;
    private final double[] recent = new double[5];   // last 5 quick speeds: the release is just before the drop shows
    private int recentNext = 0;

    private void logShots() {
        double q = quickRpm();
        recent[recentNext] = q;
        recentNext = (recentNext + 1) % recent.length;
        if (!(targetRpm > 0)) { shotArmed = false; return; }
        if (q >= targetRpm - FEED_START_RPM) {
            shotArmed = true;
        } else if (shotArmed && q < targetRpm - FEED_STOP_DROP_RPM) {
            double release = 0.0;
            for (double r : recent) release = Math.max(release, r);
            System.arraycopy(shotRpms, 0, shotRpms, 1, shotRpms.length - 1);
            shotRpms[0] = release;
            shotCount++;
            shotArmed = false;
        }
    }

    /** "2160 2140 2190 2150": the wheel speed (rpm) as each of the last 4 balls left, newest first. */
    public String shotLog() {
        if (shotCount == 0) return "no shots yet";
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < Math.min(shotCount, shotRpms.length); i++) b.append(String.format(java.util.Locale.US, "%.0f  ", shotRpms[i]));
        double lo = Double.MAX_VALUE, hi = 0;
        for (int i = 0; i < Math.min(shotCount, shotRpms.length); i++) { lo = Math.min(lo, shotRpms[i]); hi = Math.max(hi, shotRpms[i]); }
        return b.append(String.format(java.util.Locale.US, "(spread %.0f)", hi - lo)).toString();
    }

    /** Quick speed for feeding: the middle of the last 3 reads (one spike can't fool it). */
    private void updateQuick(double rawTps) {
        double max = MAX_MOTOR_RPM * TICKS_PER_REV / 60.0 / GEAR_RATIO;
        if (Double.isNaN(rawTps) || Math.abs(rawTps) > max * 1.15) return;   // impossible: skip it
        quick[quickNext] = rawTps;
        quickNext = (quickNext + 1) % 3;
        if (quickCount < 3) quickCount++;
        if (quickCount < 3) { quickTps = rawTps; return; }
        double a = quick[0], b = quick[1], c = quick[2];
        quickTps = Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
    }

    /** Quick flywheel speed (rpm) used to time the feeding: see FEED_STOP_DROP_RPM. */
    public double quickRpm() { return quickTps * 60.0 / TICKS_PER_REV * GEAR_RATIO; }

    /** Bang-bang: the wheel is back up to speed, so the next ball can go. */
    public boolean feedStart() {
        return enabled && !encoderFault && targetRpm > 0
                && quickRpm() >= targetRpm - FEED_START_RPM
                && quickRpm() <= targetRpm + FEED_MAX_OVER_RPM;
    }

    /** Bang-bang: a ball just slowed the wheel (or it's way off): stop pushing balls in. */
    public boolean feedStop() {
        return !enabled || encoderFault || !(targetRpm > 0)
                || quickRpm() < targetRpm - FEED_STOP_DROP_RPM
                || quickRpm() > targetRpm + 2 * READY_TOLERANCE_RPM;
    }

    private void run(double wantedRpm) {
        double rawTps = motor.getVelocity();   // once per loop: the filter counts loops
        updateQuick(rawTps);
        logShots();
        filteredTps = FILTER_ENCODER
                ? velocityFilter.update(rawTps, MAX_MOTOR_RPM * TICKS_PER_REV / 60.0 / GEAR_RATIO)
                : rawTps;
        if (encoderFault && openLoopOnFault && enabled) {
            // No speed feedback: send a fixed power for the wanted speed. The battery changes it, so
            // the power is scaled up as the voltage drops. 0 still coasts.
            boolean wanted = wantedRpm > 0.0;
            if (wanted && !openLoopWanted) sinceFault.reset();   // a new spin-up: count from now
            openLoopWanted = wanted;
            if (!wanted) {
                coast();
                return;
            }
            double maxTps = MAX_MOTOR_RPM * TICKS_PER_REV / 60.0;
            spinning = true;   // (encoderSuspect() is not called again until A clears the fault)
            setPower(Math.max(0.0, Math.min(1.0, bangTicks() / maxTps * 12.0 / batteryVolts())));
            return;
        }
        // BANG_BANG: every speed asked for (shot, idle) becomes the fixed one. 0 still coasts.
        if (CONTROL == Control.BANG_BANG && wantedRpm > 0.0) wantedRpm = bangTicks() * 60.0 / TICKS_PER_REV * GEAR_RATIO;
        if (!enabled || encoderFault) {
            targetRpm = 0.0;   // turned off, or the encoder failed: coast
        } else {
            targetRpm = Math.max(0.0, Math.min(MAX_MOTOR_RPM * GEAR_RATIO, wantedRpm));   // kept reachable
        }

        double dt = Math.min(0.1, loopTimer.seconds());   // a long stall must not wind up the I part
        loopTimer.reset();

        if (targetRpm == 0.0) {
            coast();
            return;
        }
        if (!spinning || CONTROL != lastControl) {
            if (!spinning) sinceSpinUp.reset();
            spinning = true;
            hybrid.reset();   // fresh start, or the control was switched (e.g. from the Dashboard)
            lastControl = CONTROL;
        }
        if (CONTROL == Control.BANG_BANG) {
            leaveVelocityMode();
            // Full power while slower than the fixed speed, off (coast) while faster
            setPower(bangBangPower(BANG_ON_QUICK ? quickTps : filteredTps, bangTicks()));
        } else if (CONTROL == Control.HUB_PIDF) {
            if (!velocityControl) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                velocityControl = true;
                lastCommandedTps = Double.NaN;   // force the velocity to be sent again
                lastPower = Double.NaN;
            }
            double tps = flywheelRpmToTicksPerSecond(targetRpm);
            if (tps != lastCommandedTps) {
                motor.setVelocity(tps);
                lastCommandedTps = tps;
            }
        } else {
            leaveVelocityMode();
            setPower(hybrid.power(targetRpm, currentRpm(), batteryVolts(), dt));
        }
        if (encoderSuspect()) {
            // With no speed feedback both controls go to full power: shut it down
            faultReason = String.format(java.util.Locale.US,
                    "read %.0f rpm, %.1f s after spin-up, power was %.2f, %.1f A%s",
                    currentRpm(), sinceSpinUp.seconds(), lastPower, currentAmps(),
                    motor.isOverCurrent() ? ", OVER CURRENT" : "");
            encoderFault = true;
            sinceFault.reset();
            if (!openLoopOnFault) {
                enabled = false;
                targetRpm = 0.0;
                coast();
            }
        }
    }

    /**
     * A filter for the encoder speed, with no hardware (checked on a laptop). Keeps the last
     * SAMPLES reads and returns the 2nd highest of 7 (an "upper median"). This encoder drops reads LOW
     * (down to 0 or negative) at high speed while the motor really spins fast, so a plain median
     * under-reads; the 2nd highest ignores up to 5 low reads and 1 high one in 7. A read faster than
     * the motor can go (maxTps x 1.15) is bad too: it is replaced by the last answer.
     */
    public static class VelocityFilter {
        public static final int SAMPLES = 7;
        private final double[] samples = new double[SAMPLES];
        private int count = 0;
        private int next = 0;
        private double last = 0.0;

        public void reset() { count = 0; next = 0; last = 0.0; }

        public double update(double rawTps, double maxTps) {
            if (Double.isNaN(rawTps) || Math.abs(rawTps) > maxTps * 1.15) rawTps = count > 0 ? last : 0.0;
            samples[next] = rawTps;
            next = (next + 1) % SAMPLES;
            if (count < SAMPLES) count++;
            double[] sorted = java.util.Arrays.copyOf(samples, count);
            java.util.Arrays.sort(sorted);
            last = sorted[(int) Math.round((count - 1) * 5.0 / 6.0)];   // 7 reads: index 5 = 2nd highest
            return last;
        }
    }

    /** The BANG_BANG control law, with no hardware: full power below the target speed, else off. */
    public static double bangBangPower(double ticksPerSec, double targetTicksPerSec) {
        if (Double.isNaN(ticksPerSec) || !(targetTicksPerSec > 0.0)) return 0.0;
        return ticksPerSec < targetTicksPerSec ? 1.0 : 0.0;
    }

    /** FIXED_TICKS_PER_SEC as flywheel rpm (about 3000). */
    public static double fixedRpm() {
        return FIXED_TICKS_PER_SEC * 60.0 / TICKS_PER_REV * GEAR_RATIO;
    }

    /** Flywheel speed in encoder ticks per second, for telemetry. */
    public double currentTicksPerSec() { return filteredTps; }

    /**
     * The HYBRID control law, with no hardware (so it can be tested on a laptop).
     * Full power when far under the target, else feedforward + PI, never below 0.
     */
    public static class Hybrid {
        private double integralVolts = 0.0;

        public void reset() { integralVolts = 0.0; }
        public double integralVolts() { return integralVolts; }

        /** Power to send, 0 to 1. */
        public double power(double target, double rpm, double batteryVolts, double dt) {
            if (!(target > 0.0) || Double.isNaN(rpm)) return 0.0;   // also catches a NaN target
            double error = target - rpm;
            if (error > BANG_BELOW_RPM) return 1.0;     // far under: full power. The I part waits.
            if (-error > COAST_ABOVE_RPM) return 0.0;   // far over: motor off, the wheel coasts
            double ff = KS_VOLTS + KV_VOLTS_PER_RPM * target;
            double p = KP_VOLTS_PER_RPM * error;
            double unclamped = (ff + p + integralVolts) / batteryVolts;
            // Only build up I while the output isn't stuck at full or zero, so it can't wind up
            boolean stuckUp = unclamped >= 1.0 && error > 0, stuckDown = unclamped <= 0.0 && error < 0;
            if (!stuckUp && !stuckDown) {
                integralVolts = Math.max(-I_MAX_VOLTS, Math.min(I_MAX_VOLTS,
                        integralVolts + KI_VOLTS_PER_RPM_SEC * error * dt));
            }
            return Math.max(0.0, Math.min(1.0, (ff + p + integralVolts) / batteryVolts));
        }
    }

    /** Motor off, wheel coasts (FLOAT). */
    private void coast() {
        spinning = false;
        hybrid.reset();
        leaveVelocityMode();
        setPower(0.0);
    }

    /**
     * In RUN_USING_ENCODER, power 0 means "hold 0 RPM" and the hub would brake the wheel hard.
     * Power control and coasting both run in RUN_WITHOUT_ENCODER (the encoder still counts).
     */
    private void leaveVelocityMode() {
        if (velocityControl) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            velocityControl = false;
            lastPower = Double.NaN;   // force the next power to be sent
        }
        lastCommandedTps = 0.0;
    }

    private void setPower(double power) {
        if (Double.isNaN(power)) power = 0.0;
        boolean edge = (power == 0.0 || power == 1.0) && power != lastPower;
        // Also send it again now and then, in case the hub reset and forgot it
        boolean refresh = sinceSend.seconds() >= RESEND_SEC;
        if (Double.isNaN(lastPower) || edge || refresh || Math.abs(power - lastPower) >= POWER_DEADBAND) {
            motor.setPower(power);
            lastPower = power;
            sinceSend.reset();
        }
    }

    /**
     * Battery voltage, read every VOLTAGE_PERIOD_SEC and smoothed, so one reading taken during a
     * short dip (say, the drive accelerating hard) doesn't push the flywheel too fast.
     * 12 V if there is no sensor or a bad reading.
     */
    private double batteryVolts() {
        if (Double.isNaN(volts) || sinceVoltage.seconds() >= VOLTAGE_PERIOD_SEC) {
            double v = battery == null ? Double.NaN : battery.getVoltage();
            if (Double.isNaN(v) || v < 6.0) v = 12.0;
            volts = Double.isNaN(volts) ? v : volts + VOLTAGE_SMOOTHING * (v - volts);
            sinceVoltage.reset();
        }
        return volts;
    }

    /** Last power sent to the motor in HYBRID, 0 to 1 (NaN in HUB_PIDF). For telemetry. */
    public double power() { return velocityControl ? Double.NaN : lastPower; }

    /** True after the flywheel shut itself off because its encoder read ~0 or backwards. A clears it. */
    public boolean encoderFault() { return encoderFault; }

    /**
     * A full restart of the motor, the same as INIT does it: the hub port is enabled again (it can
     * switch a motor off after too much current), the encoder is zeroed and the mode set again, and
     * the fault is cleared. Call it from the A button when the shooter has stopped. The wheel is
     * enabled again too, so it idles at once.
     */
    public void reset() {
        motor.setMotorEnable();
        motor.setPower(0.0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        velocityControl = false;
        spinning = false;
        lastPower = Double.NaN;
        lastCommandedTps = Double.NaN;
        hybrid.reset();
        velocityFilter.reset();
        quickCount = 0; quickNext = 0; quickTps = 0.0;
        encoderFault = false;
        enabled = true;
    }
    /** What the speed and power were when the last encoder fault tripped (empty if none yet). */
    public String faultReason() { return faultReason; }

    /** Turn off and coast down right away (no update() call needed). */
    public void stop() {
        enabled = false;
        run(0.0);
    }

    /**
     * True when the wheel has been told to spin for a while but the encoder still reads
     * almost nothing (the encoder cable is probably unplugged), or reads backwards (motor and
     * encoder wired so they disagree). Either way the speed control would push full power forever.
     */
    public boolean encoderSuspect() {
        if (!spinning) return false;
        double rpm = currentRpm();
        // Reads backwards: motor and encoder disagree (wiring), so the control would push full power forever
        if (sinceSpinUp.seconds() > 0.5 && rpm < -100.0) return true;
        return sinceSpinUp.seconds() > 2.0 && Math.abs(rpm) < 100.0;
    }

    public double targetRpm() { return targetRpm; }

    /**
     * Current the flywheel motor is drawing, amps. Not part of the hub's bulk read: each call is
     * an extra message to the hub (a few ms), so only test OpModes should call it every loop.
     */
    public double currentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    public double currentRpm() {
        return filteredTps * 60.0 / TICKS_PER_REV * GEAR_RATIO;
    }

    public boolean atSpeed() {
        if (encoderFault && openLoopOnFault) return enabled && openLoopWanted && sinceFault.seconds() > 2.0;
        return enabled && !encoderFault && targetRpm > 0
                && Math.abs(currentRpm() - targetRpm) <= READY_TOLERANCE_RPM;
    }

    /**
     * True when the wheel's ACTUAL speed is inside the band that scores from here, with
     * WINDOW_MARGIN_RPM to spare. The driver's D-pad adjustment moves the band with the target:
     * it is there to correct the model, so the band follows it.
     */
    public boolean inWindow(double minRpm, double maxRpm) {
        if (CONTROL == Control.BANG_BANG) {   // one fixed speed, not the shot's band
            if (encoderFault && openLoopOnFault) return atSpeed();   // no encoder: by time
            return feedStart();
        }
        if (!enabled || encoderFault || Double.isNaN(minRpm) || Double.isNaN(maxRpm)) return false;
        double rpm = currentRpm();
        return rpm >= minRpm + rpmOffset + WINDOW_MARGIN_RPM && rpm <= maxRpm + rpmOffset - WINDOW_MARGIN_RPM;
    }

    /**
     * True when the wheel is too slow or too fast to score from here (e.g. it dropped after a
     * shot, or is still slowing down after the robot moved closer), or there is no band.
     */
    public boolean outsideWindow(double minRpm, double maxRpm) {
        if (CONTROL == Control.BANG_BANG) {
            if (encoderFault && openLoopOnFault) return !atSpeed();   // no encoder: by time
            return feedStop();   // one ball at a time: see FEED_STOP_DROP_RPM
        }
        if (!enabled || encoderFault || Double.isNaN(minRpm) || Double.isNaN(maxRpm)) return true;
        double rpm = currentRpm();
        return rpm < minRpm + rpmOffset || rpm > maxRpm + rpmOffset;
    }

    private static double flywheelRpmToTicksPerSecond(double flywheelRpm) {
        return flywheelRpm / GEAR_RATIO * TICKS_PER_REV / 60.0;
    }
}
