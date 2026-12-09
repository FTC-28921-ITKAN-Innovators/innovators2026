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
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.TurretLock;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

/**
 * Shared qualification autonomous. BlueQualiAuto and RedQualiAuto only give the start pose and
 * the steps (the paths drawn in the Pedro visualizer, files in the repo's paths/ folder).
 *
 * Each step drives one path. While it drives, the step's actions run (intake on, flower mech
 * down or up). A step marked SHOOT shoots once the robot has stopped at the end of its path.
 *
 * Shooting works like the "(simple shoot)" TeleOps: no aiming and no shot table. The flywheel
 * spins to Flywheel.SIMPLE_SHOOT_RPM from the start, the robot is aimed by the heading drawn
 * at the end of the path, and the turret servos just hold the turret still (no turret encoder
 * needed: point the turret straight out the back before INIT).
 */
public abstract class QualiAuto extends OpMode {

    /** How long to feed balls into the flywheel at each shooting spot, seconds. */
    public static double FEED_SEC = 1.5;
    /** Give up on a shot after this long (e.g. the flywheel never gets to speed), seconds. */
    public static double SHOOT_TIMEOUT_SEC = 3.0;
    /** After feeding: wait this long before closing the blocker, so the last ball gets through. */
    public static double BLOCKER_CLOSE_DELAY_SEC = 0.2;
    /** Give up on a path after this long and go on with the next step (e.g. robot stuck), seconds. */
    public static double PATH_TIMEOUT_SEC = 6.0;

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
        /** Parking: intake and flywheel off. */
        PARK
    }

    protected static final class Step {
        final String name;
        final Path path;
        final Set<Action> actions;

        Step(String name, Path path, Action... actions) {
            this.name = name;
            this.path = path;
            this.actions = actions.length == 0 ? EnumSet.noneOf(Action.class)
                    : EnumSet.copyOf(Arrays.asList(actions));
        }
    }

    protected static Step step(String name, Path path, Action... actions) {
        return new Step(name, path, actions);
    }

    protected abstract FieldConstants.Alliance alliance();

    /** Where the robot is placed before the match (the path file's start point). */
    protected abstract Pose startPose();

    /** The steps, in order. Built once in init(). */
    protected abstract List<Step> buildSteps();

    private enum Phase { DRIVING, SHOOTING, CLEARING, DONE }

    private List<LynxModule> hubs;
    private Follower follower;
    private Intake intake;
    private Flywheel flywheel;
    private Blocker blocker;
    private Flower flower;
    private TurretLock turretLock;

    private List<Step> steps = new ArrayList<>();
    private int index = -1;
    private Phase phase = Phase.DONE;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double fedSec = 0.0;
    private boolean feeding = false;
    private boolean flywheelOn = true;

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
        turretLock = new TurretLock(hardwareMap);   // holds the turret still, no encoder needed

        steps = buildSteps();   // paths are built here, before the match
        follower.setPose(startPose());
        OpModeStorage.alliance = alliance();
        OpModeStorage.lastPose = null;   // an old pose must not leak into TeleOp if we stop in INIT

        telemetry.addData("Auto", "%s quali, %d steps", alliance(), steps.size());
        telemetry.addData("Start here", "x %.1f  y %.1f  heading %.0f°",
                startPose().x(), startPose().y(), Math.toDegrees(startPose().heading()));
        telemetry.addLine("Point the turret straight out the back.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        turretLock.update();
    }

    @Override
    public void start() {
        blocker.start();
        flower.start();
        follower.setPose(startPose());   // again, in case the localizer reset during INIT
        follower.update();
        flywheel.setEnabled(true);       // spin up now, so it's ready for the first shot
        loopTimer.reset();
        startStep(0);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double dt = Math.min(0.1, loopTimer.seconds());
        loopTimer.reset();

        follower.update();
        flywheel.update(flywheelOn ? Flywheel.SIMPLE_SHOOT_RPM : Double.NaN);
        turretLock.update();

        switch (phase) {
            case DRIVING:
                if (!follower.isBusy() || phaseTimer.seconds() > PATH_TIMEOUT_SEC) {
                    if (current().actions.contains(Action.SHOOT)) {
                        beginShooting();
                    } else {
                        startStep(index + 1);
                    }
                }
                break;
            case SHOOTING:
                shoot(dt);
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
        OpModeStorage.lastPose = follower.pose();

        Pose pose = follower.pose();
        telemetry.addData("Step", phase == Phase.DONE ? "done"
                : String.format("%d / %d: %s", index + 1, steps.size(), current().name));
        telemetry.addData("Doing", phase);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flywheel", "target %.0f / actual %.0f RPM%s%s",
                flywheel.targetRpm(), flywheel.currentRpm(),
                flywheel.atSpeed() ? "  AT SPEED" : "",
                flywheel.encoderFault() ? "  !! OFF: encoder fault" : "");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) OpModeStorage.lastPose = follower.pose();
        if (turretLock != null) turretLock.hold();
        if (intake != null) intake.stop();
        if (flywheel != null) flywheel.stop();
    }

    private Step current() {
        return steps.get(index);
    }

    private void startStep(int i) {
        index = i;
        if (index >= steps.size()) {
            phase = Phase.DONE;
            index = steps.size() - 1;
            intake.stop();
            flywheelOn = false;
            return;
        }
        Step s = current();
        if (s.actions.contains(Action.FLOWER_DOWN) && !flower.atPositionB()) flower.toggle();
        if (s.actions.contains(Action.FLOWER_UP) && flower.atPositionB()) flower.toggle();
        if (s.actions.contains(Action.PARK)) flywheelOn = false;
        if (s.actions.contains(Action.INTAKE)) intake.intake();
        else intake.stop();

        follower.follow(s.path);
        phase = Phase.DRIVING;
        phaseTimer.reset();
    }

    private void beginShooting() {
        phase = Phase.SHOOTING;
        phaseTimer.reset();
        fedSec = 0.0;
        feeding = false;
        intake.stop();
        blocker.open();
    }

    /**
     * Same rule as simple shoot: start feeding once the wheel is within READY_TOLERANCE_RPM of
     * its target, keep going until a ball knocks it more than twice that far off.
     */
    private void shoot(double dt) {
        double off = Math.abs(flywheel.currentRpm() - flywheel.targetRpm());
        boolean ready = flywheel.atSpeed();
        boolean hold = !flywheel.enabled() || flywheel.encoderFault()
                || off > 2 * Flywheel.READY_TOLERANCE_RPM;
        feeding = blocker.fullyOpen() && (ready || (feeding && !hold));

        if (feeding) {
            intake.feed();
            fedSec += dt;
        } else {
            intake.stop();
        }

        if (fedSec >= FEED_SEC || phaseTimer.seconds() > SHOOT_TIMEOUT_SEC) {
            intake.stop();
            phase = Phase.CLEARING;
            phaseTimer.reset();
        }
    }
}
