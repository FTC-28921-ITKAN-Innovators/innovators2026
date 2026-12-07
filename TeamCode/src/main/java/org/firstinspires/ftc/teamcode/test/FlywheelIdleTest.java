package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

import java.io.File;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Test: what flywheel idle speed is best, or should it idle at all?
 *
 * Idling (spinning slowly between shots) makes the spin-up to the shot speed faster, but costs
 * battery the whole match. Coasting (motor off after a volley) is free, and the wheel is still
 * turning when the next volley starts. This OpMode measures all three and shows the current live.
 * Only the flywheel runs. Put the robot on a stand AND keep balls out of the shooter.
 *
 * Controls (gamepad 1):
 *   bumpers      shot distance (from ShotTable): sets the shot speed and scoring band.
 *                Pick it BEFORE pressing Y: the bumpers do nothing during the automatic test.
 *   Y            automatic test: every speed in IDLE_LEVELS, then one coast run (1 to 2 minutes)
 *   B            stop the automatic test, motor off
 *   D-pad up/dn  manual idle speed, in IDLE_STEP_RPM steps (0 = motor off)
 *   hold A       manual spin-up to the shot speed; release to go back to idle
 *   X            clear a flywheel encoder fault
 *
 * Results are shown on the Driver Station and saved to the Control Hub, one pair of files per run:
 *   /sdcard/FIRST/data/flywheel_idle_<distance>in_<date>_<time>_results.csv  (one line per level)
 *   /sdcard/FIRST/data/flywheel_idle_<distance>in_<date>_<time>_trace.csv    (every loop, for graphs)
 */
@TeleOp(name = "Flywheel Idle Test", group = "Test")
public class FlywheelIdleTest extends OpMode {

    /** Idle speeds the automatic test tries, rpm. 0 = motor off from a full stop. */
    public static double[] IDLE_LEVELS = {0, 1000, 1500, 2000, 2500};
    /** Motor-off gap for the coast run, seconds: a typical time between volleys. 0 = skip it. */
    public static double COAST_SEC = 6.0;
    /** D-pad step for the manual idle speed, rpm. */
    public static double IDLE_STEP_RPM = 250.0;
    /** The spin-up the drivers can live with, seconds. The suggestion is the lowest idle that meets it. */
    public static double TARGET_SPINUP_SEC = 0.5;
    /** Match length for the battery figure: 30 s auto + 2 min TeleOp. */
    public static double MATCH_SEC = 150.0;
    /** Shot distance the test starts on, inches. */
    public static double START_DISTANCE_IN = 68.0;
    /** ShotTable rows moved by each bumper press. */
    public static int ROW_STEP = 3;
    /** The "average" current on telemetry is smoothed over about this long, seconds. */
    public static double AVERAGE_SEC = 1.0;
    /** Stop logging the trace after this many lines (memory). */
    public static int MAX_TRACE_LINES = 20000;

    private static final double[] DIST = ShotTable.DISTANCE_IN;

    private Flywheel flywheel;
    private List<LynxModule> hubs;
    private int row;                    // ShotTable row of the shot distance
    private double manualIdle = 0.0;
    private FlywheelIdleSweep sweep;    // null when not running an automatic test
    private FlywheelIdleSweep lastSweep;
    private StringBuilder trace;
    private int traceLines;
    private String runName = "";
    private String saved = "";
    // manual spin-up: time, peak current and charge until the wheel first got into the band
    private double spinUpStart = Double.NaN, manualFirstInBand = Double.NaN;
    private double peakAmps = 0.0, manualAmpSec = 0.0, manualHubAmpSec = 0.0;
    private boolean manualArmed = false;   // A was pressed in manual mode and is still held
    // current averaged over about AVERAGE_SEC, so the idle draw is readable on the Driver Station
    private double avgAmps = Double.NaN, avgHubAmps = Double.NaN;
    // loop time
    private double lastLoopT = Double.NaN, loopMsAvg = Double.NaN, loopMsMax = 0.0;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        flywheel = new Flywheel(hardwareMap);
        flywheel.setEnabled(true);
        row = nearestRow(START_DISTANCE_IN);
        telemetry.addLine("Flywheel idle test. Put the robot on a stand AND keep balls out of the shooter.");
        telemetry.addLine("Bumpers = distance (before Y), Y = automatic test, hold A = manual spin-up, D-pad = manual idle.");
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double t = getRuntime();
        double dt = Double.isNaN(lastLoopT) ? 0.0 : Math.max(0.0, t - lastLoopT);
        if (!Double.isNaN(lastLoopT)) {
            double ms = dt * 1000.0;
            loopMsAvg = Double.isNaN(loopMsAvg) ? ms : 0.95 * loopMsAvg + 0.05 * ms;
            loopMsMax = Math.max(loopMsMax, ms);
        }
        lastLoopT = t;

        // Read every button press once, every loop. A press the SDK keeps for later would
        // otherwise fire after the automatic test ends (and, say, spin the wheel up on its own).
        boolean pressX = gamepad1.xWasPressed();
        boolean pressB = gamepad1.bWasPressed();
        boolean pressY = gamepad1.yWasPressed();
        boolean pressA = gamepad1.aWasPressed();
        boolean pressRB = gamepad1.rightBumperWasPressed();
        boolean pressLB = gamepad1.leftBumperWasPressed();
        boolean pressUp = gamepad1.dpadUpWasPressed();
        boolean pressDown = gamepad1.dpadDownWasPressed();

        // Readings. Current and voltage are not in the bulk read: each is an extra message to the hub.
        double rpm = flywheel.currentRpm();
        double amps = flywheel.currentAmps();
        double hubAmps = 0.0;
        for (LynxModule hub : hubs) hubAmps += hub.getCurrent(CurrentUnit.AMPS);
        double volts = hubs.isEmpty() ? Double.NaN : hubs.get(0).getInputVoltage(VoltageUnit.VOLTS);
        double k = AVERAGE_SEC > 0.0 ? Math.min(1.0, dt / AVERAGE_SEC) : 1.0;
        avgAmps = Double.isNaN(avgAmps) ? amps : avgAmps + k * (amps - avgAmps);
        avgHubAmps = Double.isNaN(avgHubAmps) ? hubAmps : avgHubAmps + k * (hubAmps - avgHubAmps);

        double shotRpm = ShotTable.RPM[row];
        double bandLow = ShotTable.RPM_MIN[row] + Flywheel.WINDOW_MARGIN_RPM;
        double bandHigh = ShotTable.RPM_MAX[row] - Flywheel.WINDOW_MARGIN_RPM;
        boolean inBand = rpm >= bandLow && rpm <= bandHigh;

        // Fault check first, so an X press in the same loop can't hide a fault from the sweep.
        if (sweep != null && flywheel.encoderFault()) {
            // The flywheel shut itself off: everything measured from here on would be wrong.
            endSweep("stopped: flywheel encoder fault, results NOT valid");
        }
        if (pressX && sweep == null && flywheel.encoderFault()) flywheel.toggle();   // clears the fault, back on
        if (pressB) {
            if (sweep != null) endSweep("stopped early with B");
            manualIdle = 0.0;
        }
        if (pressY && sweep == null && !flywheel.encoderFault()) {
            sweep = new FlywheelIdleSweep(IDLE_LEVELS, COAST_SEC, DIST[row], shotRpm,
                    ShotTable.RPM_MIN[row], ShotTable.RPM_MAX[row], Flywheel.WINDOW_MARGIN_RPM);
            trace = new StringBuilder("t_s,phase,level,target_rpm,rpm,amps,hub_amps,volts\n");
            traceLines = 0;
            runName = String.format(Locale.US, "flywheel_idle_%.0fin_%s", DIST[row],
                    new SimpleDateFormat("yyyy-MM-dd_HHmmss", Locale.US).format(new Date()));
            saved = "";
            loopMsMax = 0.0;
        }

        double command;
        if (sweep != null) {
            // Label the row with the phase and level these readings belong to (before this step)
            FlywheelIdleSweep.Result level = sweep.current();
            FlywheelIdleSweep.Phase phase = sweep.phase();
            command = sweep.step(t, rpm, amps, hubAmps, volts);
            if (traceLines < MAX_TRACE_LINES) {
                trace.append(String.format(Locale.US, "%.3f,%s,%s,%.0f,%.0f,%.3f,%.3f,%.2f%n",
                        t, phase, levelName(level), command, rpm, amps, hubAmps, volts));
                traceLines++;
                if (traceLines == MAX_TRACE_LINES) trace.append("# trace cut off here (MAX_TRACE_LINES)\n");
            }
            if (sweep.done()) {
                endSweep("finished");
                command = 0.0;
            }
        } else {
            if (pressRB) row = Math.min(DIST.length - 1, row + ROW_STEP);
            if (pressLB) row = Math.max(0, row - ROW_STEP);
            if (pressUp) manualIdle = Math.min(shotRpm, manualIdle + IDLE_STEP_RPM);
            if (pressDown) manualIdle = Math.max(0.0, manualIdle - IDLE_STEP_RPM);
            if (pressA) {
                manualArmed = true;
                spinUpStart = t;
                manualFirstInBand = Double.NaN;
                peakAmps = 0.0;
                manualAmpSec = 0.0;
                manualHubAmpSec = 0.0;
            }
            if (!gamepad1.a) manualArmed = false;
            // Only a fresh press in manual mode spins up: A still held from before (say, when the
            // automatic test ends) does nothing until it is let go and pressed again.
            if (manualArmed && gamepad1.a) {
                command = shotRpm;
                if (Double.isNaN(manualFirstInBand)) {
                    // still getting up to speed: count its peak and charge
                    peakAmps = Math.max(peakAmps, amps);
                    if (!pressA) {
                        manualAmpSec += amps * dt;
                        manualHubAmpSec += hubAmps * dt;
                    }
                    if (inBand) manualFirstInBand = t - spinUpStart;
                }
            } else {
                command = manualIdle;
            }
        }
        flywheel.update(command);

        // ---- Telemetry ----
        telemetry.addData("Mode", sweep != null
                ? String.format(Locale.US, "AUTO %d/%d: %s, %s", sweep.levelNumber(), sweep.levelCount(),
                        levelName(sweep.current()), phaseText(sweep.phase()))
                : "MANUAL (bumpers = distance, then Y = automatic test)");
        telemetry.addData("Shot", "%.0f in: %.0f rpm, feeds between %.0f and %.0f", DIST[row], shotRpm, bandLow, bandHigh);
        telemetry.addData("Flywheel", "%.0f rpm (asked %.0f), power %.0f%%, %s control%s", rpm, command,
                flywheel.power() * 100.0, Flywheel.CONTROL, inBand ? "  IN BAND" : "");
        telemetry.addData("Flywheel current", "%.2f A now, %.2f A average (%.0f W)", amps, avgAmps, avgAmps * volts);
        telemetry.addData("All hubs current", "%.2f A now, %.2f A average (battery side)", hubAmps, avgHubAmps);
        telemetry.addData("Battery", "%.2f V", volts);
        telemetry.addData("Loop", "%.0f ms average, %.0f ms worst (spin-up times are +/- one loop)", loopMsAvg, loopMsMax);
        if (sweep == null) {
            telemetry.addData("Manual idle", "%.0f rpm (D-pad). Idle draw = the average current above",
                    manualIdle);
            if (!Double.isNaN(spinUpStart)) {
                String spin;
                if (!Double.isNaN(manualFirstInBand)) {
                    spin = String.format(Locale.US, "in band after %.2f s: used %.1f mAh (%.1f A average, %.1f A peak), all hubs %.1f mAh",
                            manualFirstInBand, manualAmpSec / 3.6,
                            manualFirstInBand > 0.0 ? manualAmpSec / manualFirstInBand : Double.NaN,
                            peakAmps, manualHubAmpSec / 3.6);
                } else {
                    spin = String.format(Locale.US, "%s, %.1f mAh so far",
                            manualArmed ? "not in band yet" : "let go before the band", manualAmpSec / 3.6);
                }
                telemetry.addData("Last spin-up", spin);
            }
        }
        if (flywheel.encoderFault()) telemetry.addLine("FLYWHEEL ENCODER FAULT: check the cable, then press X.");
        showResults(sweep != null ? sweep : lastSweep);
        if (!saved.isEmpty()) telemetry.addLine(saved);
    }

    @Override
    public void stop() {
        flywheel.stop();   // motor off first, then write the files
        if (sweep != null) {
            lastSweep = sweep;
            save(sweep, "stopped early (OpMode stopped)");
            sweep = null;
        }
    }

    /** Motor off, then save the run. */
    private void endSweep(String how) {
        flywheel.update(0.0);
        lastSweep = sweep;
        save(sweep, how);
        sweep = null;
        manualIdle = 0.0;
        manualArmed = false;
    }

    private void showResults(FlywheelIdleSweep s) {
        if (s == null) return;
        telemetry.addLine(String.format(Locale.US,
                "--- Results for %.0f in (shot %.0f rpm). Spin-up = until steady in the band ---",
                s.distanceIn(), s.shotRpm()));
        FlywheelIdleSweep.Result running = s.current();   // the level running now, or where it was stopped
        for (FlywheelIdleSweep.Result r : s.results()) {
            if (!r.completed) {
                if (r == running) {
                    telemetry.addLine(String.format(Locale.US, "%s: %s", levelName(r), s == sweep ? "running..." : "not finished"));
                }
                continue;
            }
            String spin = String.format(Locale.US, "spin-up %s, %.1f mAh (%.1f A avg, %.1f A peak)",
                    Double.isNaN(r.steadySec) ? "never steady" : String.format(Locale.US, "%.2f s", r.steadySec),
                    r.spinUpMah(), r.spinUpAvgAmps(), r.peakAmps);
            if (r.isCoast()) {
                telemetry.addLine(String.format(Locale.US, "coast %.0f s: wheel at %.0f rpm, idle 0 A, %s%s",
                        r.coastSec, r.startRpm, spin, r.reachedIdle ? "" : " (never reached shot speed first)"));
            } else {
                String idle = Double.isNaN(r.idleAmps) ? "idle not measured"
                        : String.format(Locale.US, "idle %.2f A (%.0f mAh if idling all match)", r.idleAmps, r.idleMah(MATCH_SEC));
                String why = r.reachedIdle ? ""
                        : Double.isNaN(r.idleAmps)
                                ? String.format(Locale.US, " (never coasted down to idle, started at %.0f rpm)", r.startRpm)
                                : String.format(Locale.US, " (never steady at idle, started at %.0f rpm)", r.startRpm);
                telemetry.addLine(String.format(Locale.US, "idle %4.0f: %s, %s%s", r.idleRpm, idle, spin, why));
            }
        }
        for (FlywheelIdleSweep.Skip skip : s.skipped()) {
            telemetry.addLine(String.format(Locale.US, "idle %4.0f: skipped, %s", skip.rpm,
                    "inside_band".equals(skip.reason) ? "already inside the scoring band"
                            : String.format(Locale.US, "under %.0f rpm (could trip the encoder check)", FlywheelIdleSweep.MIN_IDLE_RPM)));
        }
        if (!s.done()) return;
        if (s.looksNoisy()) {
            telemetry.addLine("WARNING: a higher idle spun up slower than a lower one. The numbers are noisy: run the test again.");
        }
        double best = s.recommendedIdle(TARGET_SPINUP_SEC);
        FlywheelIdleSweep.Result coast = s.coastResult();
        boolean coastOk = coast != null && coast.reachedIdle
                && !Double.isNaN(coast.steadySec) && coast.steadySec <= TARGET_SPINUP_SEC;
        if (best == 0.0) {
            telemetry.addLine(String.format(Locale.US,
                    "Suggestion: don't idle. Even from a full stop it is steady in the band within %.2f s.", TARGET_SPINUP_SEC));
        } else if (coastOk) {
            telemetry.addLine(String.format(Locale.US,
                    "Suggestion: turn the motor off between volleys if they are %.0f s apart or less (spin-up %.2f s, free). %s",
                    coast.coastSec, coast.steadySec,
                    Double.isNaN(best) ? "For longer gaps no idle speed was fast enough."
                            : String.format(Locale.US, "For longer gaps, idle at %.0f rpm.", best)));
        } else if (!Double.isNaN(best)) {
            telemetry.addLine(String.format(Locale.US,
                    "Suggestion: idle at %.0f rpm, the lowest speed that is steady in the band within %.2f s.", best, TARGET_SPINUP_SEC));
        } else {
            telemetry.addLine(String.format(Locale.US,
                    "No idle speed spins up in %.2f s. Try higher IDLE_LEVELS, or accept a slower spin-up.", TARGET_SPINUP_SEC));
        }
    }

    private void save(FlywheelIdleSweep s, String how) {
        File dir = AppUtil.ROBOT_DATA_DIR;
        String results = runName + "_results.csv", traceFile = runName + "_trace.csv";
        try {
            ReadWriteFile.writeFileOrThrow(new File(dir, results), s.resultsCsv(MATCH_SEC, how));
            if (trace != null) ReadWriteFile.writeFileOrThrow(new File(dir, traceFile), trace.toString());
            saved = "Test " + how + ". Saved " + results + " and " + traceFile + " in " + dir.getPath();
        } catch (IOException | RuntimeException e) {
            saved = "Test " + how + ", but saving the files FAILED: " + e.getMessage();
        }
    }

    private static String levelName(FlywheelIdleSweep.Result r) {
        if (r == null) return "done";
        return r.isCoast() ? String.format(Locale.US, "coast %.0f s", r.coastSec)
                : String.format(Locale.US, "idle %.0f rpm", r.idleRpm);
    }

    private static String phaseText(FlywheelIdleSweep.Phase p) {
        switch (p) {
            case SETTLE: return "getting to the start speed";
            case MEASURE: return "measuring idle current";
            case SPIN_UP: return "spinning up";
            case HOLD: return "holding shot speed";
            default: return "done";
        }
    }

    private static int nearestRow(double distanceIn) {
        int best = 0;
        for (int i = 1; i < DIST.length; i++) {
            if (Math.abs(DIST[i] - distanceIn) < Math.abs(DIST[best] - distanceIn)) best = i;
        }
        return best;
    }
}
