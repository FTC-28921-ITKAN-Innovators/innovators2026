package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * The simple autonomous: shoot, go forward a little, go left, go forward.
 *
 *   1. SHOOT from the start spot (it nudges 1 in first, only so the shoot step has a path to finish).
 *   2. FORWARD_1_IN forward.
 *   3. LEFT_IN to the left.
 *   4. FORWARD_2_IN forward.
 *
 * *** TO CHANGE THE DISTANCES, EDIT THE THREE NUMBERS BELOW (inches). ***
 * A negative number goes the other way (-12 on LEFT_IN = 12 in to the right).
 *
 * "Forward" and "left" are the way the driver sees them standing behind the robot at its start spot,
 * looking out the shooter side (the same as field-centric TeleOp): forward is out the shooter side,
 * left is the robot's front. Blue and Red both use these same words and the robot's own
 * directions, so the numbers are the same for both colours.
 *
 * It uses the same shooting code as the LM2 autos (Lm2Auto): the flywheel spins up, and it feeds
 * once the speed is right and the shooter is aimed. The robot's heading is held the same all the
 * way, it only slides. It has NO TURRET: the robot turns on the spot to aim, then turns back.
 */
public abstract class SimpleAuto extends Lm2Auto {

    /** Step 2: how far forward, inches. */
    public static double FORWARD_1_IN = 12;
    /** Step 3: how far left, inches. */
    public static double LEFT_IN = 12;
    /** Step 4: how far forward again, inches. */
    public static double FORWARD_2_IN = 24;

    /** The tiny move at the start that the shoot step finishes on, inches. Leave it alone. */
    private static final double NUDGE_IN = 1.0;

    @Override
    protected boolean fixedShooter() {
        return true;
    }

    @Override
    protected List<Step> buildSteps() {
        Pose start = startPose();
        double h = start.heading();
        double fwdX = Math.cos(h - Math.PI / 2), fwdY = Math.sin(h - Math.PI / 2);   // out the shooter side
        double leftX = Math.cos(h), leftY = Math.sin(h);                              // the robot's front

        Pose nudged = move(start, fwdX, fwdY, NUDGE_IN);
        Pose p1 = move(nudged, fwdX, fwdY, FORWARD_1_IN);
        Pose p2 = move(p1, leftX, leftY, LEFT_IN);
        Pose p3 = move(p2, fwdX, fwdY, FORWARD_2_IN);

        List<Step> steps = new ArrayList<>();
        steps.add(step("Shoot from the start spot",
                line(start, nudged).constant(h), Action.SHOOT));
        steps.add(step("Forward",
                line(nudged, p1).constant(h)));
        steps.add(step("Left",
                line(p1, p2).constant(h)));
        steps.add(step("Forward again",
                line(p2, p3).constant(h), Action.PARK));
        return steps;
    }

    private static Pose move(Pose from, double dirX, double dirY, double inches) {
        return new Pose(from.x() + dirX * inches, from.y() + dirY * inches, from.heading());
    }
}
