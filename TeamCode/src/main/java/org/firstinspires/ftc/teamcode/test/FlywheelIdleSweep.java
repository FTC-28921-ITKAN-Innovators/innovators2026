package org.firstinspires.ftc.teamcode.test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The automatic part of the flywheel idle test, one step per loop. It has no hardware: the OpMode
 * gives it the time and the readings, and sends the speed it asks for to the flywheel.
 *
 * For each idle speed (smallest first) it:
 *   1. SETTLE:  goes to the idle speed and waits until the wheel stays there. 0 = motor off, the
 *               wheel coasts to a stop. Coming down from the shot speed it coasts too (motor off)
 *               until it reaches the idle speed, so the motor never brakes the wheel;
 *   2. MEASURE: holds the idle speed and averages the current it costs;
 *   3. SPIN_UP: asks for the shot speed and times how long the wheel takes to get into the
 *               scoring band (the same band the robot waits for before it feeds);
 *   4. HOLD:    stays at the shot speed and averages the current that costs.
 *
 * Then one "coast" run, if coastSec > 0: the real alternative to idling. SETTLE spins up to the
 * shot speed, MEASURE turns the motor off for coastSec (a gap between volleys), then SPIN_UP and
 * HOLD as above. Then DONE (motor off).
 *
 * Idle speeds that are already inside the scoring band are skipped: they are not an idle, they
 * are "run at shot speed all match". So are idle speeds between 0 and MIN_IDLE_RPM, which could
 * trip the flywheel's encoder check.
 */
public class FlywheelIdleSweep {

    /** Idle speed counts as reached within this many rpm. */
    public static double SETTLE_TOLERANCE_RPM = 100.0;
    /** With idle 0 (motor off), the wheel counts as stopped below this. */
    public static double STOPPED_RPM = 100.0;
    /** Wait at least this long in SETTLE, seconds. */
    public static double SETTLE_MIN_SEC = 1.0;
    /** The wheel must stay at the idle speed this long before measuring, seconds. */
    public static double SETTLE_STEADY_SEC = 0.5;
    /**
     * Give up waiting for the idle speed after this long. The 4 steel flywheels coast down slowly:
     * from shot speed to 1000 rpm can take most of a minute.
     */
    public static double SETTLE_TIMEOUT_SEC = 120.0;
    /** How long the idle current is averaged over, seconds. */
    public static double MEASURE_SEC = 3.0;
    /** The wheel must stay in the band this long to count as steady, seconds. */
    public static double STEADY_SEC = 0.3;
    /** Give up on a spin-up after this long. */
    public static double SPINUP_TIMEOUT_SEC = 4.0;
    /** How long the shot-speed current is averaged over, seconds. */
    public static double HOLD_SEC = 1.5;
    /** A higher idle that spins up slower than a lower one by more than this is flagged as noise. */
    public static double NOISE_SEC = 0.05;
    /**
     * Idle speeds between 0 and this are skipped. The flywheel shuts itself off if its encoder
     * reads under 100 rpm for 2 s while it is driven (it thinks the cable is unplugged), and at
     * 28 ticks per rev slow speeds read coarsely.
     */
    public static double MIN_IDLE_RPM = 250.0;

    public enum Phase { SETTLE, MEASURE, SPIN_UP, HOLD, DONE }

    /** What one idle speed (or the coast run) costs and gains. NaN = not measured. */
    public static class Result {
        public final double idleRpm;
        /** 0 for an idle speed. For the coast run: how long the motor was off before the spin-up. */
        public final double coastSec;
        /** False if the wheel never got steady at the idle speed before SETTLE_TIMEOUT_SEC. */
        public boolean reachedIdle = true;
        /** True once this level ran all the way through HOLD. False = stopped part-way, or still running. */
        public boolean completed = false;
        /** Highest current while getting to the idle speed. */
        public double settlePeakAmps = 0.0;
        /** Average current while idling (about 0 for idle 0 and the coast run). */
        public double idleAmps = Double.NaN, idleHubAmps = Double.NaN, idleVolts = Double.NaN;
        /** Wheel speed when the spin-up started. */
        public double startRpm = Double.NaN;
        /** Seconds until the wheel first got into the band (feeding could start). */
        public double firstInBandSec = Double.NaN;
        /** Seconds until the wheel got into the band and stayed in it for STEADY_SEC. */
        public double steadySec = Double.NaN;
        public double peakAmps = 0.0;
        /** Lowest battery voltage during the spin-up. */
        public double minSpinUpVolts = Double.NaN;
        /**
         * Charge used to get up to speed (until the wheel got steady in the band), amp-seconds.
         * Flywheel motor current, and all the hubs together (battery side). If it never got
         * steady, the whole SPIN_UP_TIMEOUT_SEC.
         */
        public double spinUpAmpSec = 0.0, spinUpHubAmpSec = 0.0;
        /** Current to hold the shot speed. */
        public double holdAmps = Double.NaN;
        /** Loop time while this level ran, milliseconds. Spin-up times are only good to about one loop. */
        public double loopMsAvg = Double.NaN, loopMsMax = 0.0;
        private double loopSum;
        private int loopCount;

        Result(double idleRpm, double coastSec) {
            this.idleRpm = idleRpm;
            this.coastSec = coastSec;
        }

        public boolean isCoast() { return coastSec > 0.0; }

        /** Upper bound: battery the flywheel would use idling for this many seconds, mAh. */
        public double idleMah(double seconds) { return isCoast() ? 0.0 : idleAmps * seconds / 3.6; }

        /** Charge one spin-up to speed costs, mAh (flywheel motor current). */
        public double spinUpMah() { return spinUpAmpSec / 3.6; }

        /** Seconds the spin-up charge was counted over: to steady, or the timeout. */
        public double spinUpCountedSec() { return Double.isNaN(steadySec) ? SPINUP_TIMEOUT_SEC : steadySec; }

        /** Average flywheel current while getting up to speed, amps. */
        public double spinUpAvgAmps() {
            double s = spinUpCountedSec();
            return s > 0.0 ? spinUpAmpSec / s : Double.NaN;
        }
    }

    private final double distanceIn, shotRpm, enterLow, enterHigh, bandLow, bandHigh;
    private final List<Result> results = new ArrayList<>();
    private final List<Skip> skipped = new ArrayList<>();

    /** An idle speed the sweep left out, and why. */
    public static class Skip {
        public final double rpm;
        /** "inside_band" or "below_MIN_IDLE_RPM". */
        public final String reason;
        Skip(double rpm, String reason) { this.rpm = rpm; this.reason = reason; }
    }
    private int index = 0;
    private Phase phase = Phase.SETTLE;
    private double phaseStart = Double.NaN, lastT = Double.NaN, inBandSince = Double.NaN, thereSince = Double.NaN;
    private boolean coastedDown = false;
    private double sumAmps, sumHubAmps, sumVolts, sumTime;
    private double runAmpSec, runHubAmpSec, snapAmpSec, snapHubAmpSec;

    /**
     * @param idleRpms   idle speeds to try (0 = motor off); sorted smallest first here
     * @param coastSec   motor-off gap for the coast run, seconds; 0 = no coast run
     * @param distanceIn shot distance, only stored for the results file
     * @param shotRpm    the shot speed to spin up to
     * @param bandMin    slowest speed that scores from the chosen distance
     * @param bandMax    fastest speed that scores from the chosen distance
     * @param marginRpm  feeding starts this far inside the band (Flywheel.WINDOW_MARGIN_RPM)
     */
    public FlywheelIdleSweep(double[] idleRpms, double coastSec, double distanceIn, double shotRpm,
                             double bandMin, double bandMax, double marginRpm) {
        this.distanceIn = distanceIn;
        this.shotRpm = shotRpm;
        // Same as the robot: feeding STARTS inside the band with the margin (Flywheel.inWindow),
        // and only STOPS when the wheel leaves the band itself (Flywheel.outsideWindow).
        this.enterLow = bandMin + marginRpm;
        this.enterHigh = bandMax - marginRpm;
        this.bandLow = bandMin;
        this.bandHigh = bandMax;
        double[] sorted = idleRpms.clone();
        Arrays.sort(sorted);
        double last = Double.NaN;
        for (double raw : sorted) {
            double idle = Math.max(0.0, raw);
            if (idle == last) continue;
            last = idle;
            if (idle >= enterLow) skipped.add(new Skip(idle, "inside_band"));
            else if (idle > 0.0 && idle < MIN_IDLE_RPM) skipped.add(new Skip(idle, "below_MIN_IDLE_RPM"));
            else results.add(new Result(idle, 0.0));
        }
        if (coastSec > 0.0) results.add(new Result(0.0, coastSec));
        if (results.isEmpty()) phase = Phase.DONE;
    }

    /**
     * Call every loop.
     * @param t       time, seconds (any clock that only goes up)
     * @param rpm     flywheel speed now
     * @param amps    flywheel motor current
     * @param hubAmps current of all the hubs together
     * @param volts   battery voltage
     * @return the flywheel speed to ask for (0 = motor off)
     */
    public double step(double t, double rpm, double amps, double hubAmps, double volts) {
        double dt = Double.isNaN(lastT) ? 0.0 : Math.max(0.0, t - lastT);
        lastT = t;
        if (phase == Phase.DONE) return 0.0;
        if (Double.isNaN(phaseStart)) phaseStart = t;
        Result r = results.get(index);
        if (dt > 0.0) {
            r.loopSum += dt;
            r.loopCount++;
            r.loopMsMax = Math.max(r.loopMsMax, dt * 1000.0);
            r.loopMsAvg = r.loopSum / r.loopCount * 1000.0;
        }
        double elapsed = t - phaseStart;

        switch (phase) {
            case SETTLE: {
                r.settlePeakAmps = Math.max(r.settlePeakAmps, amps);
                double command;
                boolean there;
                if (r.isCoast()) {
                    command = shotRpm;
                    there = rpm >= bandLow && rpm <= bandHigh;
                } else if (r.idleRpm == 0.0) {
                    command = 0.0;
                    there = Math.abs(rpm) < STOPPED_RPM;
                } else {
                    // Coming down from shot speed: motor off until the wheel coasts to the idle speed.
                    if (!coastedDown && rpm <= r.idleRpm + SETTLE_TOLERANCE_RPM) coastedDown = true;
                    command = coastedDown ? r.idleRpm : 0.0;
                    there = coastedDown && Math.abs(rpm - r.idleRpm) <= SETTLE_TOLERANCE_RPM;
                }
                if (!there) thereSince = Double.NaN;
                else if (Double.isNaN(thereSince)) thereSince = elapsed;
                boolean steady = !Double.isNaN(thereSince) && elapsed - thereSince >= SETTLE_STEADY_SEC;
                if (elapsed >= SETTLE_MIN_SEC && steady) {
                    next(Phase.MEASURE, t);
                    return r.isCoast() ? 0.0 : r.idleRpm;
                } else if (elapsed >= SETTLE_TIMEOUT_SEC) {
                    r.reachedIdle = false;
                    if (!r.isCoast() && r.idleRpm > 0.0 && !coastedDown) {
                        // Still far above the idle speed: asking for it now would just pull the
                        // wheel down, and that is not idle current. Skip the idle measurement.
                        r.startRpm = rpm;
                        next(Phase.SPIN_UP, t);
                        return shotRpm;
                    }
                    next(Phase.MEASURE, t);
                    return r.isCoast() ? 0.0 : r.idleRpm;
                }
                return command;
            }
            case MEASURE: {
                add(dt, amps, hubAmps, volts);
                double length = r.isCoast() ? r.coastSec : MEASURE_SEC;
                if (elapsed >= length) {
                    r.idleAmps = average(sumAmps);
                    r.idleHubAmps = average(sumHubAmps);
                    r.idleVolts = average(sumVolts);
                    r.startRpm = rpm;
                    next(Phase.SPIN_UP, t);
                    return shotRpm;
                }
                return r.isCoast() ? 0.0 : r.idleRpm;
            }
            case SPIN_UP: {
                r.peakAmps = Math.max(r.peakAmps, amps);
                runAmpSec += amps * dt;
                runHubAmpSec += hubAmps * dt;
                if (!Double.isNaN(volts)) {
                    r.minSpinUpVolts = Double.isNaN(r.minSpinUpVolts) ? volts : Math.min(r.minSpinUpVolts, volts);
                }
                boolean enter = rpm >= enterLow && rpm <= enterHigh;
                boolean inBand = rpm >= bandLow && rpm <= bandHigh;
                if (Double.isNaN(inBandSince)) {
                    if (enter) {
                        inBandSince = elapsed;
                        snapAmpSec = runAmpSec;          // charge used to get here
                        snapHubAmpSec = runHubAmpSec;
                        if (Double.isNaN(r.firstInBandSec)) r.firstInBandSec = elapsed;
                    }
                } else if (!inBand) {
                    inBandSince = Double.NaN;   // the robot would stop feeding here
                }
                if (!Double.isNaN(inBandSince) && elapsed - inBandSince >= STEADY_SEC) {
                    r.steadySec = inBandSince;
                    r.spinUpAmpSec = snapAmpSec;
                    r.spinUpHubAmpSec = snapHubAmpSec;
                    next(Phase.HOLD, t);
                } else if (elapsed >= SPINUP_TIMEOUT_SEC) {
                    r.spinUpAmpSec = runAmpSec;
                    r.spinUpHubAmpSec = runHubAmpSec;
                    next(Phase.HOLD, t);
                }
                return shotRpm;
            }
            case HOLD: {
                add(dt, amps, hubAmps, volts);
                if (elapsed >= HOLD_SEC) {
                    r.holdAmps = average(sumAmps);
                    r.completed = true;
                    index++;
                    if (index >= results.size()) {
                        phase = Phase.DONE;
                        return 0.0;
                    }
                    next(Phase.SETTLE, t);
                    return 0.0;   // next level starts coasting; SETTLE picks the speed next loop
                }
                return shotRpm;
            }
            default:
                return 0.0;
        }
    }

    private void next(Phase p, double t) {
        phase = p;
        phaseStart = t;
        sumAmps = sumHubAmps = sumVolts = sumTime = 0.0;
        runAmpSec = runHubAmpSec = snapAmpSec = snapHubAmpSec = 0.0;
        inBandSince = Double.NaN;
        thereSince = Double.NaN;
        coastedDown = false;
    }

    private void add(double dt, double amps, double hubAmps, double volts) {
        if (dt <= 0.0) return;
        sumAmps += amps * dt;
        sumHubAmps += hubAmps * dt;
        sumVolts += volts * dt;
        sumTime += dt;
    }

    private double average(double sum) { return sumTime > 0.0 ? sum / sumTime : Double.NaN; }

    public Phase phase() { return phase; }
    public boolean done() { return phase == Phase.DONE; }
    /** The level being tested now, or null when done. */
    public Result current() { return done() ? null : results.get(index); }
    public int levelNumber() { return Math.min(index + 1, results.size()); }
    public int levelCount() { return results.size(); }
    public List<Result> results() { return Collections.unmodifiableList(results); }
    /** Idle speeds left out because they are already inside the scoring band. */
    /** Idle speeds left out: already inside the scoring band, or below MIN_IDLE_RPM. */
    public List<Skip> skipped() { return Collections.unmodifiableList(skipped); }
    public double distanceIn() { return distanceIn; }
    public double shotRpm() { return shotRpm; }
    public double bandLow() { return bandLow; }
    public double bandHigh() { return bandHigh; }

    /**
     * The lowest idle speed that got steady at idle and then steady in the band within targetSec,
     * or NaN if none did. 0 means: don't idle, the wheel spins up fast enough from a full stop.
     * The coast run is not counted here: see coastResult().
     */
    public double recommendedIdle(double targetSec) {
        for (Result r : results) {
            if (r.isCoast() || !r.reachedIdle) continue;
            if (!Double.isNaN(r.steadySec) && r.steadySec <= targetSec) return r.idleRpm;
        }
        return Double.NaN;
    }

    /** The coast run, or null if there was none. */
    public Result coastResult() {
        for (Result r : results) if (r.isCoast()) return r;
        return null;
    }

    /**
     * True when a higher idle spun up slower than a lower one (by more than NOISE_SEC). That should
     * not happen, so the numbers are noisy: run the test again before trusting them.
     */
    public boolean looksNoisy() {
        double best = Double.NaN;
        for (Result r : results) {
            if (r.isCoast() || Double.isNaN(r.steadySec)) continue;
            if (!Double.isNaN(best) && r.steadySec > best + NOISE_SEC) return true;
            best = Double.isNaN(best) ? r.steadySec : Math.min(best, r.steadySec);
        }
        return false;
    }

    /** One line per level, for a spreadsheet. Every line repeats the run's settings. */
    public String resultsCsv(double matchSec, String runStatus) {
        StringBuilder b = new StringBuilder("run_status,distance_in,shot_rpm,feed_from_rpm,feed_to_rpm,band_min_rpm,band_max_rpm,"
                + "kind,idle_rpm,coast_s,reached_idle,completed,settle_peak_amps,start_rpm,first_in_band_s,steady_s,"
                + "idle_amps,idle_hub_amps,idle_volts,idle_watts,idle_mah_if_idling_all_match,"
                + "spinup_peak_amps,spinup_avg_amps,spinup_amp_s,spinup_mah,spinup_hub_amp_s,min_spinup_volts,"
                + "hold_amps,loop_ms_avg,loop_ms_max\n");
        for (Result r : results) {
            b.append(String.format(Locale.US,
                    "%s,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,%s,%.0f,%.1f,%b,%b,%.2f,%.0f,%.3f,%.3f,%.3f,%.3f,%.2f,%.1f,%.0f,%.2f,%.2f,%.3f,%.2f,%.3f,%.2f,%.3f,%.1f,%.1f%n",
                    runStatus.replace(',', ';'), distanceIn, shotRpm, enterLow, enterHigh, bandLow, bandHigh,
                    r.isCoast() ? "coast" : "idle", r.idleRpm, r.coastSec, r.reachedIdle, r.completed, r.settlePeakAmps,
                    r.startRpm, r.firstInBandSec, r.steadySec,
                    r.idleAmps, r.idleHubAmps, r.idleVolts, r.idleAmps * r.idleVolts, r.idleMah(matchSec),
                    r.peakAmps, r.spinUpAvgAmps(), r.spinUpAmpSec, r.spinUpMah(), r.spinUpHubAmpSec,
                    r.minSpinUpVolts, r.holdAmps, r.loopMsAvg, r.loopMsMax));
        }
        for (Skip s : skipped) {
            b.append(String.format(Locale.US, "%s,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,skipped_%s,%.0f%n",
                    runStatus.replace(',', ';'), distanceIn, shotRpm, enterLow, enterHigh, bandLow, bandHigh,
                    s.reason, s.rpm));
        }
        return b.toString();
    }
}
