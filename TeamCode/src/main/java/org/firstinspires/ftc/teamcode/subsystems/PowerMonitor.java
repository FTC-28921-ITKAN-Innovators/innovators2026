package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

/**
 * Shows where the battery's power goes: the current (amps) of every motor in the configuration
 * and of each hub, and how much charge (mAh) each one has used since Start.
 *
 * Each hub measures the total current it takes from the battery: its motors, its servos, its
 * sensors and the hub itself. A motor's own current sensor measures the current in the motor's
 * windings, which is MORE than it takes from the battery when it runs at part power (at power
 * 0.5 the battery gives about half of it). So each motor's battery share is its current times
 * its power. "Servos, sensors, hubs" is the hubs' total minus those shares.
 *
 * Reading a current takes about 2 to 3 ms (one message to the hub), so only ONE motor or hub is
 * read per loop, in turn. Each one is read again every few loops, which is plenty for mAh.
 *
 * Use: new PowerMonitor(hardwareMap) in init(), update() and addTelemetry(telemetry) every loop.
 */
public class PowerMonitor {

    /** A typical FTC 12 V battery holds about 3000 mAh. Only used for the "% of a battery" figure. */
    public static double BATTERY_MAH = 3000.0;
    /** A TeleOp period is 2:00, a whole match 2:30. */
    public static double MATCH_SEC = 150.0;

    private static class Source {
        final String name;
        final DcMotorEx motor;   // null for a hub
        final LynxModule hub;    // null for a motor
        double amps = 0.0;
        double ampSec = 0.0;
        double lastSec = Double.NaN;
        boolean failed = false;

        Source(String name, DcMotorEx motor, LynxModule hub) {
            this.name = name;
            this.motor = motor;
            this.hub = hub;
        }

        void read(double nowSec) {
            double a;
            try {
                // A motor: winding current x |power| = what it takes from the battery
                a = motor != null ? motor.getCurrent(CurrentUnit.AMPS) * Math.min(1.0, Math.abs(motor.getPower()))
                        : hub.getCurrent(CurrentUnit.AMPS);
            } catch (RuntimeException e) {
                failed = true;
                return;
            }
            if (!Double.isFinite(a) || a < 0.0) a = 0.0;
            if (!Double.isNaN(lastSec)) ampSec += 0.5 * (amps + a) * (nowSec - lastSec);
            amps = a;
            lastSec = nowSec;
        }

        double mAh() { return ampSec / 3.6; }   // 1 mAh = 3.6 amp-seconds
    }

    private final List<Source> motors = new ArrayList<>();
    private final List<Source> hubs = new ArrayList<>();
    private final List<Source> all = new ArrayList<>();
    private int next = 0;
    private double startSec = Double.NaN;

    public PowerMonitor(HardwareMap hardwareMap) {
        for (DcMotorEx m : hardwareMap.getAll(DcMotorEx.class)) {
            Iterator<String> names = hardwareMap.getNamesOf(m).iterator();
            motors.add(new Source(names.hasNext() ? names.next() : "motor", m, null));
        }
        int expansion = 0;
        for (LynxModule h : hardwareMap.getAll(LynxModule.class)) {
            String name = h.isParent() ? "Control Hub" : (++expansion == 1 ? "Expansion Hub" : "Expansion Hub " + expansion);
            hubs.add(new Source(name, null, h));
        }
        all.addAll(hubs);     // hubs first, so the total is known after the first loops
        all.addAll(motors);
    }

    /** Clears the mAh counts (call it in start()). */
    public void reset() {
        for (Source s : all) { s.ampSec = 0.0; s.lastSec = Double.NaN; }
        startSec = Double.NaN;
    }

    /** Reads one motor or hub. Call it every loop. */
    public void update() {
        double now = System.nanoTime() * 1e-9;
        if (Double.isNaN(startSec)) startSec = now;
        if (all.isEmpty()) return;
        next %= all.size();
        all.get(next).read(now);
        next++;
    }

    public double totalAmps() {
        double sum = 0.0;
        for (Source h : hubs) sum += h.amps;
        return sum;
    }

    public double totalMah() {
        double sum = 0.0;
        for (Source h : hubs) sum += h.mAh();
        return sum;
    }

    public void addTelemetry(Telemetry telemetry) {
        double seconds = Double.isNaN(startSec) ? 0.0 : System.nanoTime() * 1e-9 - startSec;
        double totalA = totalAmps(), totalMah = totalMah();
        double motorA = 0.0, motorMah = 0.0;
        for (Source m : motors) { motorA += m.amps; motorMah += m.mAh(); }
        double perMatch = seconds > 5.0 ? totalMah / seconds * MATCH_SEC : Double.NaN;

        telemetry.addLine("--- Where the power goes (since Start) ---");
        telemetry.addData("Battery draw", "%.1f A now, %.0f mAh used in %.0f s", totalA, totalMah, seconds);
        if (!Double.isNaN(perMatch)) {
            telemetry.addData("At this rate", "%.0f mAh per 2:30 match (%.0f%% of a %.0f mAh battery)",
                    perMatch, 100.0 * perMatch / BATTERY_MAH, BATTERY_MAH);
        }
        List<Source> sorted = new ArrayList<>(motors);
        sorted.sort((a, b) -> Double.compare(b.mAh(), a.mAh()));
        for (Source m : sorted) {
            telemetry.addData("  " + m.name, m.failed ? "can't read" : line(m.amps, m.mAh(), totalMah));
        }
        telemetry.addData("  servos, sensors, hubs",
                line(Math.max(0.0, totalA - motorA), Math.max(0.0, totalMah - motorMah), totalMah));
        for (Source h : hubs) {
            telemetry.addData("  (" + h.name + " total)", h.failed ? "can't read" : line(h.amps, h.mAh(), totalMah));
        }
    }

    private static String line(double amps, double mAh, double totalMah) {
        double share = totalMah > 0.5 ? 100.0 * mAh / totalMah : 0.0;
        return String.format(Locale.US, "%.2f A now, %.0f mAh (%.0f%%)", amps, mAh, share);
    }
}
