package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooting.ShotCalculator;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.HeadingAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretLock;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

/**
 * Shared LM2 autonomous. BlueLm2Auto and RedLm2Auto only give the start pose and
 * the steps (the paths drawn in the Pedro visualizer, files in the repo's paths/ folder).
 *
 * Each step drives one path. While it drives, the step's actions run (intake on, flower mech
 * down or up). A step marked SHOOT shoots once the robot has stopped at the end of its path.
 *
 * Aiming works like TeleOp: the shot calculator gives the flywheel speed and where to aim, and
 * it only feeds when the flywheel's actual speed is in the scoring band and the shooter is on
 * target.
 *   - TURRET versions: the turret tracks the HIVE the whole time, also while driving, so it is
 *     already aimed when the robot gets to a shooting spot. Start the robot sideways along
 *     the wall with the turret straight (out the right side), facing the HIVE: INIT zeroes it there.
 *   - NO-TURRET versions (fixedShooter() = true): the turret servos hold it still, straight (out
 *     the right side, the way it starts), and at each shooting spot the robot turns on the spot until the shooter faces
 *     the HIVE. No turret encoder needed.
 *
 * Which CELL it aims at: the end of our HIVE on the same side as the next shooting spot (from
 * below the HIVE's pivot, only the bottom CELL can be scored). The auto plan only shoots from a
 * side when that side's CELL is raised. TeleOp picks its own CELL: the one in the robot's half.
 */
public abstract class Lm2Auto extends OpMode {

    /**
     * How long to feed balls into the flywheel at each shooting spot, seconds. Only time with the
     * wheel at speed and the shooter on target counts, so waiting for the wheel to recover between
     * balls doesn't use it up.
     */
    public static double FEED_SEC = 2.5;
    /** Same, at the 2nd (end wall) FLOWER: it shoots there with the flower mech down, which takes longer. */
    public static double FLOWER_FEED_SEC = 4.0;
    /**
     * Intake power while feeding balls into the flywheel in auto. Lower = balls go in slower, one
     * at a time. 0.7, the same as Intake.FEED_POWER in TeleOp (the team asked).
     */
    public static double AUTO_FEED_POWER = 0.7;
    /** Give up on a shot after this long (e.g. never on target or at speed), seconds. */
    public static double SHOOT_TIMEOUT_SEC = 5.0;
    /** Same, at the 2nd (end wall) FLOWER. */
    public static double FLOWER_SHOOT_TIMEOUT_SEC = 7.0;
    /** At a FLOWER (a step with the mech down): sit still this long with the intake on, seconds. */
    public static double FLOWER_WAIT_SEC = 1.5;
    /** After feeding: wait this long before closing the blocker, so the last ball gets through. */
    public static double BLOCKER_CLOSE_DELAY_SEC = 0.2;
    /** At the start: sit still this long while the flywheel spins up, then begin step 1, seconds. */
    public static double START_WAIT_SEC = 3.0;
    /** Give up on a path after this long and go on with the next step (e.g. robot stuck), seconds. */
    public static double PATH_TIMEOUT_SEC = 6.0;
    /** No-turret versions: turn again when the aim moves more than this, degrees. */
    public static double REAIM_DEG = 1.0;

    /** What a step does besides driving its path. */
    protected enum Action {
        /** Intake on while driving. */
        INTAKE,
        /** Flower mech to position B (down) when the step starts. */
        FLOWER_DOWN,
        /** Flower mech back to position A (up, where it starts) when the step starts. */
        FLOWER_UP,
        /** Shoot once the robot has stopped at the end of the path. */
        SHOOT,
        /** Parking: intake off (the flywheel keeps idling). */
        PARK
    }

    protected static final class Step {
        final String name;
        final Path path;      // null = don't drive: stay at spot
        final Pose spot;      // where a step without a path stays
        final Set<Action> actions;

        Step(String name, Path path, Pose spot, Action... actions) {
            this.name = name;
            this.path = path;
            this.spot = spot;
            this.actions = actions.length == 0 ? EnumSet.noneOf(Action.class)
                    : EnumSet.copyOf(Arrays.asList(actions));
        }

        Pose endPose() {
            return path != null ? path.endPose() : spot;
        }
    }

    protected static Step step(String name, Path path, Action... actions) {
        return new Step(name, path, null, actions);
    }

    /** A step that doesn't drive: the robot holds this spot (e.g. shoot right where it starts). */
    protected static Step stay(String name, Pose spot, Action... actions) {
        return new Step(name, null, spot, actions);
    }

    protected abstract FieldConstants.Alliance alliance();

    /** Where the robot is placed before the match (the path file's start point). */
    protected abstract Pose startPose();

    /** The steps, in order. Built once in init(). */
    protected abstract List<Step> buildSteps();

    /**
     * true = no turret: the servos hold the turret still (straight, out the right side) and the robot
     * turns to aim at each shooting spot. The turret versions leave this false.
     */
    protected boolean fixedShooter() {
        return false;
    }

    private enum Phase { WAITING, DRIVING, COLLECTING, SHOOTING, CLEARING, DONE }

    private List<LynxModule> hubs;
    private Follower follower;
    private Intake intake;
    private Flywheel flywheel;
    private Blocker blocker;
    private Flower flower;
    private ShotCalculator shotCalculator;
    private Turret turret;           // null in the no-turret versions
    private TurretLock turretLock;   // null in the turret versions

    private List<Step> steps = new ArrayList<>();
    /** For each step: which CELL to aim at (the side of the next shooting spot). */
    private final List<FieldConstants.End> aimEnds = new ArrayList<>();
    private int index = -1;
    private Phase phase = Phase.DONE;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double fedSec = 0.0;
    private boolean feeding = false;
    private double aimErrorDeg = Double.NaN;
    private double heldHeading = Double.NaN;
    private Pose shootSpot;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        blocker = new Blocker(hardwareMap);
        flower = new Flower(hardwareMap);
        shotCalculator = new ShotCalculator();

        if (fixedShooter()) {
            turretLock = new TurretLock(hardwareMap);   // holds the turret still, no encoder needed
        } else {
            turret = new Turret(hardwareMap, true);     // a new match: zero here (turret straight, facing the HIVE)
            OpModeStorage.turretHomed = true;           // TeleOp keeps this zero
        }

        steps = buildSteps();   // paths are built here, before the match
        planAimEnds();
        follower.setPose(startPose());
        OpModeStorage.alliance = alliance();
        FieldConstants.resetRaisedEnds();   // a new match: HIVEs start the way the manual says
        OpModeStorage.lastPose = null;      // an old pose must not leak into TeleOp

        showInit();
    }

    /** INIT screen, redrawn every INIT loop so the turret encoder reading stays live. */
    private void showInit() {
        telemetry.addData("Auto", "%s LM2, %d steps, %s", alliance(), steps.size(),
                fixedShooter() ? "NO TURRET (robot turns to aim)" : "turret tracks the HIVE");
        telemetry.addData("Start here", "x %.1f  y %.1f  heading %.0f°",
                startPose().x(), startPose().y(), Math.toDegrees(startPose().heading()));
        telemetry.addLine("Robot sideways along the wall, turret STRAIGHT (out the right side): it faces the HIVE."
                + (fixedShooter() ? "" : " It was zeroed there."));
        Pose pivot = Turret.pivotPose(startPose()), hive = FieldConstants.hiveFor(alliance());
        double toHive = Math.toDegrees(com.pedropathing.utils.Angle.normalizeSigned(
                Math.atan2(hive.y() - pivot.y(), hive.x() - pivot.x()) - startPose().heading()));
        double shooterDeg = fixedShooter() ? HeadingAim.SHOOTER_FACING_DEG : Turret.STRAIGHT_DEG;
        telemetry.addData("Check", "the shooter is %.0f° from the HIVE's centre (should be small)",
                Math.abs(Math.toDegrees(com.pedropathing.utils.Angle.normalizeSigned(Math.toRadians(toHive - shooterDeg)))));
        // The servos are off until Start, so the turret can be turned by hand to check the encoder:
        // left (counterclockwise) must make the angle go UP. Zeroed at INIT, so it must be STRAIGHT now.
        if (turret != null) telemetry.addData("Turret encoder", turret.encoderLine());
        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();   // fresh turret encoder reading during INIT
        if (turretLock != null) turretLock.update();
        showInit();
    }

    @Override
    public void start() {
        blocker.start();
        flower.start();
        follower.setPose(startPose());   // again, in case the localizer reset during INIT
        follower.update();
        flywheel.setEnabled(true);       // idles at Flywheel.IDLE_RPM all auto
        loopTimer.reset();
        // Wait START_WAIT_SEC first, holding the start spot, so the flywheel is up to speed
        follower.hold(startPose());
        phase = Phase.WAITING;
        phaseTimer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double dt = Math.min(0.1, loopTimer.seconds());
        loopTimer.reset();

        follower.update();
        Pose pose = follower.pose();
        Pose goal = FieldConstants.mouthFor(alliance(), aimEnds.get(Math.max(0, index)));
        ShotCalculator.Solution shot = shotCalculator.solve(pose, goal);

        // The shot's speed at a shooting spot (until the blocker has closed); idle everywhere else
        if (phase == Phase.SHOOTING || phase == Phase.CLEARING) flywheel.update(shot.rpm);
        else flywheel.idle();
        if (turret != null) {
            turret.setAngleAim(org.firstinspires.ftc.teamcode.shooting.AngleTable.aimFor(
                    org.firstinspires.ftc.teamcode.shooting.AngleTable.shotAngleDeg(pose, goal)));   // same as TeleOp
            turret.update(pose, follower.velocity().omega, shot.aimPoint, shot.aimRateDegPerSec);
        } else {
            turretLock.update();
            aimErrorDeg = HeadingAim.errorDeg(pose, shot.aimPoint, 0.0);
        }

        switch (phase) {
            case WAITING:
                if (phaseTimer.seconds() >= START_WAIT_SEC) startStep(0);
                break;
            case DRIVING:
                if ((!follower.isBusy() || phaseTimer.seconds() > PATH_TIMEOUT_SEC)
                        && current().actions.contains(Action.FLOWER_DOWN) && FLOWER_WAIT_SEC > 0.0) {
                    // At the FLOWER: stay a moment with the intake on to take all its POLLEN
                    follower.hold(current().endPose());
                    phase = Phase.COLLECTING;
                    phaseTimer.reset();
                    break;
                }
                // fall through: same as COLLECTING once the wait is over
            case COLLECTING:
                if (phase == Phase.COLLECTING ? phaseTimer.seconds() >= FLOWER_WAIT_SEC
                        : (!follower.isBusy() || phaseTimer.seconds() > PATH_TIMEOUT_SEC)) {
                    if (current().actions.contains(Action.SHOOT)) {
                        beginShooting(pose);
                    } else {
                        startStep(index + 1);
                    }
                }
                break;
            case SHOOTING:
                shoot(shot, pose, dt);
                break;
            case CLEARING:
                if (phaseTimer.seconds() >= BLOCKER_CLOSE_DELAY_SEC) {
                    blocker.close();
                    startStep(index + 1);
                }
                break;
            case DONE:
            default:
                break;
        }

        // Saved every loop, so TeleOp starts from here even if auto is stopped early
        OpModeStorage.lastPose = pose;

        telemetry.addData("Step", phase == Phase.WAITING
                ? String.format("waiting %.1f s for the flywheel to spin up", Math.max(0.0, START_WAIT_SEC - phaseTimer.seconds()))
                : phase == Phase.DONE ? "done"
                : String.format("%d / %d: %s", index + 1, steps.size(), current().name));
        telemetry.addData("Doing", phase);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aiming at", "%s HIVE, %s CELL  (%s)", alliance(),
                aimEnds.get(Math.max(0, index)) == FieldConstants.End.HIGH_Y ? "TOP" : "BOTTOM",
                shot.valid ? String.format("%.0f in", shot.distanceIn) : shot.problem);
        telemetry.addData("Flywheel", "target %.0f / actual %.0f RPM  (%.0f ticks/s)%s%s",
                flywheel.targetRpm(), flywheel.currentRpm(), flywheel.currentTicksPerSec(),
                shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm) ? "  IN SCORING BAND" : "",
                flywheel.encoderFault() ? "  !! OFF: encoder fault" : "");
        if (turret != null) {
            telemetry.addData("Turret", "%.1f° -> %.1f°%s%s", turret.angle(), turret.targetAngle(),
                    turret.onTarget() ? "  ON TARGET" : "",
                    turret.fault() != null ? "  !! " + turret.fault() : "");
        } else {
            telemetry.addData("Aim", "robot off by %.1f°%s", aimErrorDeg,
                    HeadingAim.onTarget(aimErrorDeg) ? "  ON TARGET" : "");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) OpModeStorage.lastPose = follower.pose();
        if (turret != null) turret.stop();
        if (turretLock != null) turretLock.hold();
        if (intake != null) intake.stop();
        if (flywheel != null) flywheel.stop();
    }

    private Step current() {
        return steps.get(index);
    }

    /**
     * Each step aims at the CELL on the side of the next shooting spot, so the turret is already
     * aimed when it gets there. Steps after the last shot keep aiming where the last shot went.
     */
    private void planAimEnds() {
        FieldConstants.End[] ends = new FieldConstants.End[steps.size()];
        FieldConstants.End next = null;
        for (int i = steps.size() - 1; i >= 0; i--) {
            Step s = steps.get(i);
            if (s.actions.contains(Action.SHOOT)) next = FieldConstants.endFacing(alliance(), s.endPose());
            ends[i] = next;
        }
        FieldConstants.End last = FieldConstants.raisedEnd(alliance());
        aimEnds.clear();
        for (FieldConstants.End end : ends) {
            if (end != null) last = end;
            aimEnds.add(last);
        }
        if (aimEnds.isEmpty()) aimEnds.add(last);
    }

    private void startStep(int i) {
        index = i;
        if (index >= steps.size()) {
            phase = Phase.DONE;
            index = steps.size() - 1;
            intake.stop();
            return;
        }
        Step s = current();
        if (s.actions.contains(Action.FLOWER_DOWN) && !flower.atPositionB()) flower.toggle();
        if (s.actions.contains(Action.FLOWER_UP) && flower.atPositionB()) flower.toggle();
        if (s.actions.contains(Action.INTAKE)) intake.intake();
        else intake.stop();

        if (s.path == null) {
            // No driving: hold the spot, then shoot (or go straight on to the next step)
            follower.hold(s.spot);
            if (s.actions.contains(Action.SHOOT)) beginShooting(s.spot);
            else startStep(index + 1);
            return;
        }
        follower.follow(s.path);
        phase = Phase.DRIVING;
        phaseTimer.reset();
    }

    private void beginShooting(Pose pose) {
        phase = Phase.SHOOTING;
        phaseTimer.reset();
        fedSec = 0.0;
        feeding = false;
        heldHeading = Double.NaN;
        shootSpot = pose;
        intake.stop();
        blocker.open();
    }

    /** Same rule as TeleOp: feed only with a possible shot, the speed in the band and the shooter on target. */
    private void shoot(ShotCalculator.Solution shot, Pose pose, double dt) {
        boolean aimed;
        if (turret != null) {
            aimed = turret.onTarget();
        } else {
            // Turn on the spot until the shooter faces the aim point
            if (!Double.isNaN(aimErrorDeg)) {
                double want = pose.heading() + Math.toRadians(aimErrorDeg);
                if (Double.isNaN(heldHeading)
                        || Math.abs(Math.toDegrees(wrap(want - heldHeading))) > REAIM_DEG) {
                    heldHeading = want;
                    follower.hold(new Pose(shootSpot.x(), shootSpot.y(), heldHeading));
                }
            }
            aimed = HeadingAim.onTarget(aimErrorDeg);
        }

        boolean ready = shot.valid && flywheel.inWindow(shot.minRpm, shot.maxRpm) && aimed;
        boolean hold = !shot.valid || flywheel.outsideWindow(shot.minRpm, shot.maxRpm);
        feeding = blocker.fullyOpen() && (ready || (feeding && !hold && aimed));

        if (feeding) {
            intake.feed(AUTO_FEED_POWER);
            fedSec += dt;
        } else {
            intake.stop();
        }

        boolean atFlower = current().actions.contains(Action.FLOWER_DOWN);   // the 2nd FLOWER: mech down
        if (fedSec >= (atFlower ? FLOWER_FEED_SEC : FEED_SEC)
                || phaseTimer.seconds() > (atFlower ? FLOWER_SHOOT_TIMEOUT_SEC : SHOOT_TIMEOUT_SEC)) {
            intake.stop();
            phase = Phase.CLEARING;
            phaseTimer.reset();
        }
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
