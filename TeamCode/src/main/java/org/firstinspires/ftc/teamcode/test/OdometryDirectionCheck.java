package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Checks that the Pinpoint's x, y and heading count the right way. The ROBOT drives itself, so
 * nobody has to know which end is the front: it drives a short way forward, then left, then
 * turns left, and after each move says whether the odometry agreed.
 *
 *   forward = the end the robot drives toward with the left stick up (robot-centric)
 *   left    = the side opposite the shooter
 *   turn    = counterclockwise, seen from above
 *
 * Then it SPINS half a turn left on the spot. If the pod offsets are right, x and y hardly move.
 * If they move, the turret aim drifts whenever the robot turns: the screen then gives the pod
 * offsets to put in pedro/Constants.java (same math as Pedro's Pinpoint Tuner offsets step).
 *
 * Needs about 1 metre of clear floor on the robot's front and left. Press A for each move.
 * Hold B or press STOP to stop. Nothing is changed in the code: it only tells you what to change.
 */
@TeleOp(name = "Odometry Direction Check", group = "Test")
public class OdometryDirectionCheck extends LinearOpMode {

    private static final double POWER = 0.3;
    /** In this drive a POSITIVE turn power spins CLOCKWISE (TeleOp: right stick right = +turn), so left = negative. */
    private static final double TURN_LEFT = -1.0;
    private static final double MOVE_SEC = 0.8;
    private static final double SETTLE_SEC = 0.7;
    /** A move smaller than this (inches or degrees) is "didn't move", not a direction. */
    private static final double MIN_MOVE = 2.0;

    private Follower follower;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> results = new ArrayList<>();
    private String status = "";

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72.0, 72.0, 0.0));
        follower.update();

        while (!isStarted() && !isStopRequested()) {
            follower.update();
            telemetry.addLine("ODOMETRY DIRECTION CHECK: the robot drives itself a short way 3 times.");
            telemetry.addLine("1. Clear about 1 metre of floor in front of the robot and on its left.");
            telemetry.addLine("2. Press Start, then A for each move. Hold B or STOP to stop.");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        try {
            waitForA("Press A: the robot drives FORWARD (watch which end leads: that's the front)");
            double[] d = move(POWER, 0.0, 0.0, "Driving forward");
            results.add(verdict("FORWARD", "x (forward pod)", d[0], "c.xPodDirection"));
            results.add(crossTalk("forward", d[1]));

            waitForA("Press A: the robot drives LEFT (the side opposite the shooter)");
            d = move(0.0, POWER, 0.0, "Driving left");
            results.add(verdict("LEFT", "y (strafe pod)", d[1], "c.yPodDirection"));
            results.add(crossTalk("left", d[0]));

            waitForA("Press A: the robot TURNS LEFT (counterclockwise)");
            d = move(0.0, 0.0, TURN_LEFT * POWER, "Turning left");
            if (Math.abs(d[2]) < MIN_MOVE) {
                results.add(String.format(Locale.US, "TURN: heading changed only %.1f deg. Didn't turn? Try again.", d[2]));
            } else if (d[2] > 0) {
                results.add(String.format(Locale.US, "TURN: heading +%.0f deg. OK", d[2]));
            } else {
                results.add(String.format(Locale.US, "TURN: heading %.0f deg (went DOWN). WRONG: tell Claude "
                        + "(Pinpoint upside down?). First check the robot really turned counterclockwise.", d[2]));
            }

            waitForA("Press A: the robot SPINS half a turn left on the spot (clear 1 m all round)");
            spinCheck();
            status = "DONE. Send Claude a photo of this screen.";
        } catch (RuntimeException e) {
            status = "STOPPED: " + e.getMessage();
        }
        follower.manual(new DrivePowers(0.0, 0.0, 0.0));
        RobotLog.ii("OdometryDirectionCheck", String.join(" | ", results));
        while (opModeIsActive()) {
            follower.manual(new DrivePowers(0.0, 0.0, 0.0));
            follower.update();
            show();
            sleep(100);
        }
    }

    /**
     * Spins about 180 degrees counterclockwise on the spot. A wrong pod offset makes x and y move
     * while the robot only turns: the centre seems to move by (I - R(turn)) * m, where m comes from
     * the offset error. Pedro's Pinpoint Tuner uses the same idea (with 180 deg: offsets = -move / 2).
     */
    private void spinCheck() {
        status = "Spinning half a turn left";
        Pose start = follower.pose();
        double last = start.heading();
        double turned = 0.0;
        double t0 = clock.seconds();
        while (turned < 179.0) {
            if (clock.seconds() - t0 > 10.0) throw new RuntimeException("spin took over 10 s: is the robot stuck?");
            double remaining = 180.0 - turned;
            step(0.0, 0.0, TURN_LEFT * (remaining > 40.0 ? 0.35 : 0.15));
            double h = follower.pose().heading();
            double d = Math.toDegrees(h - last);
            while (d > 180.0) d -= 360.0;
            while (d < -180.0) d += 360.0;
            turned += d;
            last = h;
            if (turned < -30.0) throw new RuntimeException("heading went DOWN while spinning left: did the robot spin clockwise? Tell Claude");
        }
        t0 = clock.seconds();
        while (clock.seconds() - t0 < 1.0) {
            step(0.0, 0.0, 0.0);
            double h = follower.pose().heading();
            double d = Math.toDegrees(h - last);
            while (d > 180.0) d -= 360.0;
            while (d < -180.0) d += 360.0;
            turned += d;
            last = h;
        }
        Pose end = follower.pose();
        double dx = end.x() - start.x(), dy = end.y() - start.y();
        double h = start.heading();
        double fwd = dx * Math.cos(h) + dy * Math.sin(h);     // in the robot's frame at the start
        double lft = -dx * Math.sin(h) + dy * Math.cos(h);
        double moved = Math.hypot(fwd, lft);
        results.add(String.format(Locale.US, "SPIN: turned %.0f deg, centre seemed to move %.1f in (forward %.1f, left %.1f)",
                turned, moved, fwd, lft));
        if (moved < 1.0) {
            results.add("SPIN: OK, the pod offsets are right.");
            return;
        }
        double th = Math.toRadians(turned);
        double a = 1.0 - Math.cos(th), b = Math.sin(th);
        double det = a * a + b * b;
        double mx = (a * fwd - b * lft) / det;   // (I - R)^-1 * move
        double my = (b * fwd + a * lft) / det;
        double oldX = Constants.localizerConfig.xPodOffset.get();   // mm
        double oldY = Constants.localizerConfig.yPodOffset.get();
        double newX = oldX - 25.4 * my;
        double newY = oldY - 25.4 * mx;
        results.add(String.format(Locale.US, "SPIN: pod offsets look WRONG. Try xPodOffset %.1f mm (now %.1f), yPodOffset %.1f mm (now %.1f).",
                newX, oldX, newY, oldY));
        results.add("   Send Claude this photo. Run it twice: the numbers should come out about the same.");
    }

    /** "OK" or which setting to flip, from how far the robot moved the way it was driven. */
    private static String verdict(String move, String what, double inches, String setting) {
        if (Math.abs(inches) < MIN_MOVE) {
            return String.format(Locale.US, "%s: %s changed only %.1f in. Didn't move? Check the wheels and try again.",
                    move, what, inches);
        }
        if (inches > 0) return String.format(Locale.US, "%s: %s +%.1f in. OK", move, what, inches);
        return String.format(Locale.US, "%s: %s %.1f in (went DOWN). WRONG: flip %s in pedro/Constants.java.",
                move, what, inches, setting);
    }

    /** The other axis should hardly change; a big change means the pods are swapped. */
    private static String crossTalk(String move, double inches) {
        if (Math.abs(inches) < 3.0) return String.format(Locale.US, "   (sideways drift while %s: %.1f in, fine)", move, inches);
        return String.format(Locale.US, "   (the OTHER axis moved %.1f in while driving %s: pods swapped in the X / Y ports? Tell Claude)",
                inches, move);
    }

    /**
     * Drives with these robot-centric powers for MOVE_SEC, stops, waits SETTLE_SEC.
     * @return {forward inches, left inches, degrees turned (counterclockwise +)}, in the robot's own frame
     */
    private double[] move(double forward, double left, double turn, String what) {
        status = what;
        Pose start = follower.pose();
        double t0 = clock.seconds();
        while (clock.seconds() - t0 < MOVE_SEC) step(forward, left, turn);
        t0 = clock.seconds();
        while (clock.seconds() - t0 < SETTLE_SEC) step(0.0, 0.0, 0.0);
        Pose end = follower.pose();
        double dx = end.x() - start.x(), dy = end.y() - start.y();
        double h = start.heading();
        double fwd = dx * Math.cos(h) + dy * Math.sin(h);
        double lft = -dx * Math.sin(h) + dy * Math.cos(h);
        double dh = Math.toDegrees(end.heading() - start.heading());
        while (dh > 180.0) dh -= 360.0;
        while (dh < -180.0) dh += 360.0;
        return new double[] {fwd, lft, dh};
    }

    private void waitForA(String prompt) {
        status = prompt;
        while (!gamepad1.aWasPressed()) step(0.0, 0.0, 0.0);
    }

    private void step(double forward, double left, double turn) {
        if (isStopRequested()) throw new RuntimeException("STOP pressed");
        if (gamepad1.b) throw new RuntimeException("B held");
        follower.manual(new DrivePowers(forward, left, turn));   // +strafe = left (TeleOp: -left_stick_x), +turn = clockwise
        follower.update();
        show();
    }

    private double lastShow = -1.0;

    private void show() {
        double now = clock.seconds();
        if (now - lastShow < 0.2) return;
        lastShow = now;
        telemetry.addData("Step", status);
        Pose p = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }
}
