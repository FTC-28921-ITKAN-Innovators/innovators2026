package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * The simple autonomous: shoot, then move forward.
 *
 *   1. SHOOT from the start spot (it nudges 1 in first, only so the shoot step has a path to finish).
 *   2. FORWARD_IN forward.
 *
 * *** TO CHANGE THE DISTANCE, EDIT THE NUMBER BELOW (inches). ***
 * A negative number goes backward.
 *
 * "Forward" is the way the driver sees it standing behind the robot at its start spot, looking out
 * the shooter side (the same as field-centric TeleOp). Blue and Red use the robot's own directions,
 * so the number is the same for both colours.
 *
 * It uses the same shooting code as the LM2 autos (Lm2Auto): the flywheel spins up, and it feeds
 * once the speed is right and the shooter is aimed. The robot's heading is held the same all the
 * way, it only slides. It has NO TURRET: the robot turns on the spot to aim, then turns back.
 */
public abstract class SimpleAuto extends Lm2Auto {

    /** Step 2: how far forward, inches. */
    public static double FORWARD_IN = 24;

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

        Pose nudged = move(start, fwdX, fwdY, NUDGE_IN);
        Pose end = move(nudged, fwdX, fwdY, FORWARD_IN);

        List<Step> steps = new ArrayList<>();
        steps.add(step("Shoot from the start spot",
                line(start, nudged).constant(h), Action.SHOOT));
        steps.add(step("Forward",
                line(nudged, end).constant(h), Action.PARK));
        return steps;
    }

    private static Pose move(Pose from, double dirX, double dirY, double inches) {
        return new Pose(from.x() + dirX * inches, from.y() + dirY * inches, from.heading());
    }
}
