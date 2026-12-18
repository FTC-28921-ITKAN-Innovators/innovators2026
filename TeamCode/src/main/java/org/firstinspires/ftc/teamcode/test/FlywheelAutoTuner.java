package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Tests the flywheel by itself. Press Start and wait about 3 minutes. Nothing else to press.
 * The wheel spins up to full speed: keep hands, wires and balls clear of the shooter.
 *
 *   1. ENCODER   0.3 power for 3 s: the encoder must read a steady positive speed. Counts spikes
 *                and dropouts (the "ENCODER LOST" problem).
 *   2. CURVE     power 0.3 to 1.0 in steps: the real rpm at each, the current, and the battery.
 *   3. COAST     from top speed, how long the wheel takes to fall to half speed.
 *   4. BANG-BANG for each target speed (1000 to 1800 ticks/s): spin-up time, how steady it holds
 *                (the ripple), and the speed it really settles at, using the real Flywheel class.
 *
 * It tells you if READY_TOLERANCE_RPM (100) is too small for the ripple it saw.
 * Hold B or press STOP to stop at any time: the motor is switched off at once.
 */
@TeleOp(name = "Flywheel Auto Tuner", group = "Test")
public class FlywheelAutoTuner extends LinearOpMode {

    private static class Abort extends RuntimeException {
        Abort(String m) { super(m); }
    }

    private static final double[] POWERS = {0.3, 0.45, 0.6, 0.75, 0.9, 1.0};
    private static final double[] TARGETS_TPS = {1000, 1200, 1400, 1600, 1800};

    private DcMotorEx motor;
    private Flywheel flywheel;
    private VoltageSensor battery;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> lines = new ArrayList<>();
    private String phase = "";
    private double lastShow = -1.0;
    private double maxRpmSeen = 0.0;
    private double topRpm = 0.0;
    private double worstRippleRpm = 0.0;
    private double worstDropPct = 0.0;
    private boolean slowedAtHighPower = false;

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotorEx.class, "shooter1");
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        flywheel = new Flywheel(hardwareMap);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Flywheel.CONTROL = Flywheel.Control.BANG_BANG;

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("FLYWHEEL AUTO TUNER: takes about 3 minutes.");
            telemetry.addLine("1. Keep hands, wires and balls clear of the shooter.");
            telemetry.addLine("2. Charged battery (above 12.5 V).");
            telemetry.addLine("3. Press Start. Hold B or press STOP to stop.");
            telemetry.addData("Battery", "%.2f V", volts());
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        String end = "DONE";
        try {
            encoderTest();
            curve();
            coast();
            bangBang();
        } catch (Abort e) {
            end = "STOPPED EARLY";
            lines.add("STOPPED EARLY: " + e.getMessage());
        }
        motor.setPower(0.0);
        flywheel.stop();
        phase = end;
        String summary = summary();
        lines.add(summary);
        RobotLog.ii("FlywheelAutoTuner", String.join("\n", lines));
        while (opModeIsActive()) {
            motor.setPower(0.0);
            show(true);
            sleep(200);
        }
    }

    // ---------------------------------------------------------------- 1. encoder

    private void encoderTest() {
        phase = "1/4 ENCODER";
        double t0 = clock.seconds();
        double last = 0.0;
        int spikes = 0, zeros = 0, negatives = 0, loops = 0;
        double avg = 0.0;
        int avgN = 0;
        while (clock.seconds() - t0 < 3.0) {
            check();
            motor.setPower(0.3);
            double rpm = rpm();
            double t = clock.seconds() - t0;
            if (t > 1.5) {
                loops++;
                if (Math.abs(rpm) < 50.0) zeros++;
                if (rpm < -100.0) negatives++;
                if (Math.abs(rpm - last) > 1500.0) spikes++;
                avg += rpm; avgN++;
            }
            last = rpm;
            show(false);
        }
        avg = avgN > 0 ? avg / avgN : 0.0;
        lines.add(String.format(Locale.US, "Encoder at 0.3 power: %.0f rpm, %d zero reads, %d spikes, %d backwards reads (of %d loops)",
                avg, zeros, spikes, negatives, loops));
        if (avg < 200.0) throw new Abort("the encoder reads almost nothing at 0.3 power: check the shooter encoder cable and the motor");
        if (negatives > 0) throw new Abort("the encoder reads BACKWARDS: motor and encoder disagree");
        if (zeros > 0 || spikes > 0) lines.add("WARNING: the encoder drops out or spikes. This is the ENCODER LOST problem: replace the cable or the encoder.");
        else lines.add("Encoder OK: steady, positive, no dropouts.");
    }

    // ---------------------------------------------------------------- 2. curve

    private void curve() {
        phase = "2/4 CURVE";
        double previousMedian = 0.0;
        for (double power : POWERS) {
            double t0 = clock.seconds();
            List<Double> steady = new ArrayList<>();
            StringBuilder trace = new StringBuilder();
            double winMin = Double.MAX_VALUE, winMax = -Double.MAX_VALUE;
            double winStart = 0.0;
            double amps = 0.0, ampsNow = 0.0;
            int loop = 0;
            double v = volts();
            while (clock.seconds() - t0 < 4.0) {
                check();
                motor.setPower(power);
                double rpm = rpm();
                double t = clock.seconds() - t0;
                maxRpmSeen = Math.max(maxRpmSeen, rpm);
                if (t > 2.5) steady.add(rpm);
                winMin = Math.min(winMin, rpm);
                winMax = Math.max(winMax, rpm);
                if (t - winStart >= 1.0) {
                    trace.append(String.format(Locale.US, "%.0f-%.0f ", winMin, winMax));
                    winMin = Double.MAX_VALUE; winMax = -Double.MAX_VALUE; winStart = t;
                }
                if (++loop % 10 == 1) ampsNow = flywheel.currentAmps();
                if (t > 2.5) amps = Math.max(amps, ampsNow);
                show(false);
            }
            List<Double> sorted = new ArrayList<>(steady);
            java.util.Collections.sort(sorted);
            double median = sorted.isEmpty() ? 0.0 : sorted.get(sorted.size() / 2);
            double sum = 0.0;
            int drops = 0;
            for (double r : steady) {
                sum += r;
                if (r < 0.5 * median) drops++;
            }
            double mean = steady.isEmpty() ? 0.0 : sum / steady.size();
            double dropPct = steady.isEmpty() ? 0.0 : 100.0 * drops / steady.size();
            worstDropPct = Math.max(worstDropPct, dropPct);
            if (previousMedian > 0.0 && median < 0.93 * previousMedian) slowedAtHighPower = true;
            previousMedian = median;
            topRpm = Math.max(topRpm, median);
            // The motor current is a second opinion on the speed: a DC motor draws less as it spins faster
            double byCurrent = 6000.0 * (power - amps / 9.2);
            lines.add(String.format(Locale.US, "Power %.2f: median %.0f rpm (%.0f ticks/s), average %.0f, dropouts %.0f%%, %.1f A (the current says about %.0f rpm), %.2f V",
                    power, median, median * Flywheel.TICKS_PER_REV / 60.0 / Flywheel.GEAR_RATIO, mean, dropPct, amps, byCurrent, v));
            lines.add("   rpm per second (low-high): " + trace.toString().trim());
        }
    }

    // ---------------------------------------------------------------- 3. coast

    private void coast() {
        phase = "3/4 COAST";
        double start = rpm();
        double half = start * 0.5;
        double t0 = clock.seconds();
        motor.setPower(0.0);
        while (clock.seconds() - t0 < 60.0) {
            check();
            motor.setPower(0.0);
            show(false);
            if (rpm() <= half) {
                lines.add(String.format(Locale.US, "Coast: %.0f rpm falls to half (%.0f) in %.1f s with the motor off", start, half, clock.seconds() - t0));
                return;
            }
        }
        lines.add(String.format(Locale.US, "Coast: still above half speed after 60 s (from %.0f rpm)", start));
    }

    // ---------------------------------------------------------------- 4. bang-bang

    private void bangBang() {
        phase = "4/4 BANG-BANG";
        flywheel.setEnabled(true);
        for (double tps : TARGETS_TPS) {
            double targetRpm = tps * 60.0 / Flywheel.TICKS_PER_REV * Flywheel.GEAR_RATIO;
            flywheel.setBangTarget(tps);
            double startRpm = rpm();
            double t0 = clock.seconds();
            double reached = Double.NaN;
            double min = Double.MAX_VALUE, max = -Double.MAX_VALUE, sum = 0.0;
            int n = 0;
            while (clock.seconds() - t0 < 9.0) {
                check();
                flywheel.update(1.0);   // any positive speed: BANG_BANG holds setBangTarget()
                if (flywheel.encoderFault()) {
                    flywheel.stop();
                    throw new Abort("the flywheel's own encoder check tripped at " + Math.round(tps) + " ticks/s: " + flywheel.faultReason()
                            + ". The encoder reading jumps (see the dropouts above).");
                }
                double rpm = flywheel.currentRpm();   // what the control sees (filtered)
                double t = clock.seconds() - t0;
                if (Double.isNaN(reached) && Math.abs(rpm - targetRpm) <= Flywheel.READY_TOLERANCE_RPM) reached = t;
                if (t > 5.5) { min = Math.min(min, rpm); max = Math.max(max, rpm); sum += rpm; n++; }
                show(false);
            }
            double mean = n > 0 ? sum / n : 0.0;
            double ripple = n > 0 ? max - min : 0.0;
            worstRippleRpm = Math.max(worstRippleRpm, ripple);
            lines.add(String.format(Locale.US,
                    "Target %.0f ticks/s (%.0f rpm): reached from %.0f rpm in %s, then held %.0f rpm average, ripple %.0f rpm",
                    tps, targetRpm, startRpm, Double.isNaN(reached) ? "NEVER (9 s)" : String.format(Locale.US, "%.1f s", reached),
                    mean, ripple));
        }
        flywheel.stop();
    }

    // ---------------------------------------------------------------- helpers

    private double rpm() {
        return motor.getVelocity() * 60.0 / Flywheel.TICKS_PER_REV * Flywheel.GEAR_RATIO;
    }

    private double volts() {
        return battery != null ? battery.getVoltage() : Double.NaN;
    }

    private void check() {
        if (isStopRequested()) throw new Abort("STOP pressed");
        if (gamepad1.b) throw new Abort("B held");
    }

    private String summary() {
        String tol;
        if (worstRippleRpm <= 0.0) tol = "READY_TOLERANCE_RPM: not measured.";
        else if (worstRippleRpm / 2.0 + 30.0 > Flywheel.READY_TOLERANCE_RPM) {
            tol = String.format(Locale.US, "READY_TOLERANCE_RPM %.0f is TOO SMALL for a ripple of %.0f rpm: use about %.0f.",
                    Flywheel.READY_TOLERANCE_RPM, worstRippleRpm, Math.ceil((worstRippleRpm / 2.0 + 30.0) / 10.0) * 10.0);
        } else {
            tol = String.format(Locale.US, "READY_TOLERANCE_RPM %.0f is fine (worst ripple %.0f rpm).", Flywheel.READY_TOLERANCE_RPM, worstRippleRpm);
        }
        String diagnosis;
        if (worstDropPct >= 2.0) {
            diagnosis = String.format(Locale.US, "ENCODER DROPS OUT (up to %.0f%% of reads): the encoder cable or connector is the problem, not the motor.", worstDropPct);
        } else if (slowedAtHighPower) {
            diagnosis = "The wheel got SLOWER at higher power with a clean encoder: something drags or slips (belt, rubbing part, bearing).";
        } else {
            diagnosis = "Speed rises with power and the encoder is clean.";
        }
        return String.format(Locale.US, "RESULT: top speed %.0f rpm (%.0f ticks/s). %s %s Send these lines to Claude.",
                topRpm, topRpm * Flywheel.TICKS_PER_REV / 60.0 / Flywheel.GEAR_RATIO, diagnosis, tol);
    }

    private void show(boolean force) {
        double now = clock.seconds();
        if (!force && now - lastShow < 0.3) return;
        lastShow = now;
        telemetry.addData("Step", phase);
        telemetry.addData("Flywheel", "%.0f rpm, %.2f V", rpm(), volts());
        telemetry.addLine("Hold B or press STOP to stop.");
        int from = Math.max(0, lines.size() - 14);
        for (int i = from; i < lines.size(); i++) telemetry.addLine(lines.get(i));
        telemetry.update();
    }
}
