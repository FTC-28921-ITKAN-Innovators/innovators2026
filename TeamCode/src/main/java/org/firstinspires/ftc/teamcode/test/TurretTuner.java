package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Tunes the turret from the gamepad, without redeploying. The turret must be STRAIGHT (out the
 * right side) at the first INIT after the robot powers on.
 *
 * Gamepad 1
 *   A                   next mode: POWER, AIM, TRACK (starts in POWER, where nothing moves by itself)
 *   D-pad left / right  pick a number
 *   D-pad up / down     change it
 *   Y                   clear a turret fault
 *
 *   POWER   hold left bumper = turn left at TEST_POWER, right bumper = turn right.
 *           Finds STALL_DEADBAND and KS.
 *   AIM     the robot doesn't drive. X / B move the target 30 degrees left / right. Tunes KP, KD, KS.
 *   TRACK   drive with the sticks; the turret keeps pointing at a spot 48 in away.
 *           X picks a new spot (where the turret points now). Tunes ROBOT_TURN_FF and DRIVE_FF.
 *
 * Changed numbers stay until the robot app restarts. Copy them into subsystems/Turret.java.
 */
@TeleOp(name = "Turret Tuner", group = "Test")
public class TurretTuner extends OpMode {

    private enum Mode { POWER, AIM, TRACK }

    private static final String[] NAMES = {
            "TEST_POWER", "STALL_DEADBAND", "KS", "KP", "KD", "ROBOT_TURN_FF", "DRIVE_FF"};
    private static final double[] STEPS = {0.01, 0.01, 0.005, 0.002, 0.0001, 0.05, 0.05};
    private static final double SPOT_DISTANCE_IN = 48.0;
    private static final double AIM_STEP_DEG = 30.0;
    private static final double TURN_SCALE = 0.75;

    private Follower follower;
    private Turret turret;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private Mode mode = Mode.POWER;
    private int selected = 0;
    private double testPower = 0.04;
    private double aimDeg = Turret.STRAIGHT_DEG;   // AIM mode target, degrees from the robot's front
    private Pose spot;                             // the point AIM and TRACK aim at
    private Pose lastPivot;
    private double vx = 0.0, vy = 0.0;             // turret pivot speed, inches per second
    private double lastAngle = Turret.STRAIGHT_DEG;
    private double turretSpeed = 0.0;              // degrees per second

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        turret = new Turret(hardwareMap, !OpModeStorage.turretHomed);
        OpModeStorage.turretHomed = true;
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret must be STRAIGHT (out the right side) at the first INIT.");
        telemetry.addData("Turret encoder", turret.encoderLine());
        telemetry.addLine("Turn it left by hand: the angle must go UP.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(72.0, 72.0, 0.0));   // only movement matters here, not the spot on the field
        follower.update();
        lastAngle = turret.angle();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        handleButtons();

        if (mode == Mode.TRACK) {
            follower.manual(new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    gamepad1.right_stick_x * TURN_SCALE));
        } else {
            follower.manual(new DrivePowers(0.0, 0.0, 0.0));
        }
        follower.update();
        Pose pose = follower.pose();

        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        Pose pivot = Turret.pivotPose(pose);
        if (lastPivot != null) {
            vx += 0.3 * ((pivot.x() - lastPivot.x()) / dt - vx);   // smoothed
            vy += 0.3 * ((pivot.y() - lastPivot.y()) / dt - vy);
        }
        lastPivot = pivot;
        double angle = turret.angle();
        turretSpeed += 0.3 * ((angle - lastAngle) / dt - turretSpeed);
        lastAngle = angle;

        if (mode == Mode.POWER) {
            double power = gamepad1.left_bumper ? testPower : gamepad1.right_bumper ? -testPower : 0.0;
            turret.testPower(power);
        } else if (mode == Mode.AIM) {
            turret.update(pose, 0.0, spotAt(pose, aimDeg), 0.0);
        } else {
            double swing = Turret.goalSwingDegPerSec(pivot.x(), pivot.y(), spot.x(), spot.y(), vx, vy);
            turret.update(pose, follower.velocity().omega, spot, swing);
        }

        show(angle);
    }

    private void handleButtons() {
        if (gamepad1.aWasPressed()) nextMode();
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % NAMES.length;
        if (gamepad1.dpadLeftWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (gamepad1.dpadUpWasPressed()) change(STEPS[selected]);
        if (gamepad1.dpadDownWasPressed()) change(-STEPS[selected]);
        if (gamepad1.yWasPressed()) turret.clearFault();

        boolean x = gamepad1.xWasPressed();
        boolean b = gamepad1.bWasPressed();
        if (mode == Mode.AIM) {
            if (x) aimDeg += AIM_STEP_DEG;
            if (b) aimDeg -= AIM_STEP_DEG;
            aimDeg = Math.max(Turret.minAngle(), Math.min(Turret.maxAngle(), aimDeg));
        } else if (mode == Mode.TRACK && x) {
            spot = spotAt(follower.pose(), turret.angle());
        }
    }

    private void nextMode() {
        mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
        turret.stop();
        if (turret.fault() == null) turret.clearFault();   // only resets the stall timer
        aimDeg = turret.angle();                           // AIM holds still until X or B
        spot = spotAt(follower.pose(), turret.angle());
    }

    /** A point SPOT_DISTANCE_IN from the turret, this many degrees from the robot's front. */
    private static Pose spotAt(Pose robot, double degreesFromFront) {
        Pose pivot = Turret.pivotPose(robot);
        double field = robot.heading() + Math.toRadians(degreesFromFront);
        return new Pose(pivot.x() + SPOT_DISTANCE_IN * Math.cos(field),
                pivot.y() + SPOT_DISTANCE_IN * Math.sin(field), 0.0);
    }

    private double value(int which) {
        switch (which) {
            case 0: return testPower;
            case 1: return Turret.STALL_DEADBAND;
            case 2: return Turret.KS;
            case 3: return Turret.KP;
            case 4: return Turret.KD;
            case 5: return Turret.ROBOT_TURN_FF;
            default: return Turret.DRIVE_FF;
        }
    }

    private void change(double step) {
        double v = Math.max(0.0, Math.round((value(selected) + step) * 10000.0) / 10000.0);
        switch (selected) {
            case 0: testPower = Math.min(v, 0.5); break;   // gentle: this is for finding small powers
            case 1: Turret.STALL_DEADBAND = v; break;
            case 2: Turret.KS = v; break;
            case 3: Turret.KP = v; break;
            case 4: Turret.KD = v; break;
            case 5: Turret.ROBOT_TURN_FF = v; break;
            default: Turret.DRIVE_FF = v; break;
        }
    }

    private void show(double angle) {
        if (turret.fault() != null) telemetry.addLine("!! TURRET STOPPED: " + turret.fault());
        telemetry.addData("Mode (A)", mode == Mode.POWER ? "POWER: hold LB = left, RB = right"
                : mode == Mode.AIM ? "AIM: X / B move the target" : "TRACK: drive; X = new spot");
        telemetry.addData("Angle from straight", "%.1f°", angle - Turret.STRAIGHT_DEG);
        if (mode != Mode.POWER) {
            telemetry.addData("Error", "%.1f°%s", turret.targetAngle() - angle,
                    turret.onTarget() ? "  ON TARGET" : "");
        }
        telemetry.addData("Turret speed", "%.0f °/s", turretSpeed);
        telemetry.addLine();
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == selected ? "> " : "   ") + NAMES[i], "%.4f", value(i));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }
}
