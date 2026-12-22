package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * Checks the Pinpoint's heading. The robot spins on the spot by itself: 10 full turns to the
 * left, then 10 to the right if you press X. It stops when the Pinpoint says the turns are done.
 *
 * If the Pinpoint heading is right, the robot ends up pointing EXACTLY where it started. If it
 * is off, the robot is short of or past the start by some angle. That angle is what to tell
 * Claude.
 *
 * Needs about 1 metre of clear floor around the robot (it turns on the spot, but it can creep).
 *
 * Before Start: put a strip of tape on the floor and line a robot edge up with it.
 *   A during INIT: nothing. Start: waits 5 s (measures drift), spins 10 turns left, stops.
 *   Then: X = spin 10 turns right too. Hold B or press STOP to stop at any time.
 */
@TeleOp(name = "Pinpoint Heading Check", group = "Test")
public class PinpointHeadingCheck extends LinearOpMode {

    private static final double TURNS = 10.0;
    private static final double MAX_POWER = 0.5;
    private static final double MIN_POWER = 0.12;
    private static final double SLOW_DOWN_DEG = 120.0;   // starts slowing this far from the end
    /** In this drive a POSITIVE turn power spins CLOCKWISE (TeleOp: right stick right = +turn), so left = negative. */
    private static final double TURN_LEFT = -1.0;

    private Follower follower;
    private final ElapsedTime clock = new ElapsedTime();
    private double unwrapped = 0.0;       // total degrees turned, left positive
    private double lastHeading;
    private String status = "";
    private String report = "";

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72.0, 72.0, 0.0));
        follower.update();
        lastHeading = follower.pose().heading();

        while (!isStarted() && !isStopRequested()) {
            follower.update();
            trackHeading();
            telemetry.addLine("PINPOINT HEADING CHECK: the robot will spin 10 turns by itself.");
            telemetry.addLine("1. Clear 1 metre of floor around the robot.");
            telemetry.addLine("2. Put tape on the floor and line a robot edge up with it.");
            telemetry.addLine("3. Press Start. Hold B or press STOP to stop.");
            telemetry.addData("Heading now", "%.1f deg", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        try {
            // 1. Stand still: how much does the heading drift?
            status = "Standing still for 5 s (drift)";
            double h0 = unwrapped;
            double t0 = clock.seconds();
            while (clock.seconds() - t0 < 5.0) { step(0.0); }
            double drift = unwrapped - h0;
            report = String.format(Locale.US, "Still for 5 s: heading drifted %.2f deg.", drift);

            // 2. Ten turns left
            spin(+1);
            report += String.format(Locale.US, "\nLEFT: Pinpoint says %.1f deg turned (%.2f turns).", unwrapped, unwrapped / 360.0);
            report += "\nLook at the robot: it should point EXACTLY where it started. Tell Claude how many degrees it is SHORT of or PAST the start (left or right).";

            // 3. Optionally ten turns right
            status = "Press X to spin 10 turns to the right too. B or STOP to finish.";
            while (opModeIsActive() && !gamepad1.xWasPressed()) {
                step(0.0);
                if (gamepad1.b) break;
            }
            if (opModeIsActive() && !gamepad1.b) {
                double before = unwrapped;
                spin(-1);
                report += String.format(Locale.US, "\nRIGHT: Pinpoint says %.1f deg turned. Tell Claude where it ended up this time too.", unwrapped - before);
            }
        } catch (RuntimeException e) {
            report += "\nSTOPPED: " + e.getMessage();
        }
        follower.manual(new DrivePowers(0.0, 0.0, 0.0));
        status = "DONE";
        RobotLog.ii("PinpointHeadingCheck", report);
        while (opModeIsActive()) {
            follower.manual(new DrivePowers(0.0, 0.0, 0.0));
            follower.update();
            show();
            sleep(100);
        }
    }

    /** Spins on the spot until the Pinpoint says 10 turns, slowing down near the end, then stops. */
    private void spin(int dir) {
        double start = unwrapped;
        double goal = TURNS * 360.0;
        status = dir > 0 ? "Spinning left, 10 turns" : "Spinning right, 10 turns";
        while (true) {
            double done = dir * (unwrapped - start);
            double remaining = goal - done;
            if (remaining <= 0.5) break;
            double power = MIN_POWER + (MAX_POWER - MIN_POWER) * Math.min(1.0, remaining / SLOW_DOWN_DEG);
            if (done < -90.0) throw new RuntimeException("heading went the WRONG way while spinning: tell Claude");
            step(TURN_LEFT * dir * power);
        }
        double t0 = clock.seconds();
        while (clock.seconds() - t0 < 2.0) step(0.0);   // let it settle
    }

    /** One loop: drive, update the Pinpoint, count the turn, show, and watch for stop. */
    private void step(double turn) {
        if (isStopRequested()) throw new RuntimeException("STOP pressed");
        if (gamepad1.b) throw new RuntimeException("B held");
        follower.manual(new DrivePowers(0.0, 0.0, turn));
        follower.update();
        trackHeading();
        show();
    }

    /** Adds up the heading changes so many turns do not wrap at 360. Left (counterclockwise) is positive. */
    private void trackHeading() {
        double h = follower.pose().heading();
        double d = Math.toDegrees(h - lastHeading);
        while (d > 180.0) d -= 360.0;
        while (d < -180.0) d += 360.0;
        unwrapped += d;
        lastHeading = h;
    }

    private double lastShow = -1.0;

    private void show() {
        double now = clock.seconds();
        if (now - lastShow < 0.2) return;
        lastShow = now;
        telemetry.addData("Step", status);
        telemetry.addData("Pinpoint total turned", "%.1f deg (%.2f turns)", unwrapped, unwrapped / 360.0);
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        if (!report.isEmpty()) for (String line : report.split("\n")) telemetry.addLine(line);
        telemetry.update();
    }
}
