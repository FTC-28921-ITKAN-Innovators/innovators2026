package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.FieldConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * Blue 2 TIP autonomous: tips our HIVE twice. Starts where Blue LM2 starts (same spot, same
 * setup: sideways along the wall, turret straight, facing the HIVE).
 *   1. Shoot the preload right where it starts (no driving) into the raised (top) CELL: tip 1.
 *   2. Into the side wall FLOWER (mech down, intake) and take its POLLEN.
 *   3. Down beside the HIVE and round its corner to LM2's FLOWER spot, then shoot into the
 *      other CELL, now raised (bottom): tip 2.
 *   4. Straight into the end wall FLOWER (the 2nd FLOWER), take its POLLEN and shoot it into
 *      the bottom CELL too, so tip 2 gets enough balls.
 *   5. Park beside the HIVE, like LM2.
 * The paths are Blue LM2's own (paths/blue_lm2_turret.pp), the same points as BlueLm2Auto; only
 * the GARDEN pickup and the LOADING ZONE trip are left out. How many balls tip the HIVE is not
 * modelled: each SHOOT feeds for Lm2Auto.FEED_SEC. Not run on the robot.
 */
@Autonomous(name = "Blue 2 Tip", group = "Blue")
public class Blue2TipAuto extends Lm2Auto {

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return BlueLm2Auto.START;
    }

    @Override
    protected List<Step> buildSteps() {
        List<Step> steps = new ArrayList<>();
        steps.add(stay("Shoot the preload right at the start (tip 1, top CELL)",
                BlueLm2Auto.START, Action.SHOOT));
        steps.add(step("Over The HIVE's Corner Into The Side Wall FLOWER (mech down, intake: take its POLLEN)",
                curve(BlueLm2Auto.START, new Pose(103, 124), new Pose(101, 96.5), BlueLm2Auto.P3)
                        .heading(Interpolator.piecewise()   // spin half a turn first, so the intake (the back) leads
                        .until(0.15, Interpolator.linear(Math.toRadians(0), Math.toRadians(90)))
                        .until(0.3, Interpolator.linear(Math.toRadians(90), Math.toRadians(180)))
                        .until(1, Interpolator.constant(Math.toRadians(180)))),
                Action.FLOWER_DOWN, Action.INTAKE));
        steps.add(step("Back Off It, Turning, Down Beside The HIVE",
                curve(BlueLm2Auto.P3, new Pose(104, 96.5), new Pose(107.5, 80), BlueLm2Auto.P4)
                        .heading(Interpolator.piecewise()
                        .until(0.026, Interpolator.constant(Math.toRadians(180)))
                        .until(0.064, Interpolator.linear(Math.toRadians(180), Math.toRadians(177.2)))
                        .until(0.103, Interpolator.linear(Math.toRadians(177.2), Math.toRadians(168.8)))
                        .until(0.414, Interpolator.linear(Math.toRadians(168.8), Math.toRadians(101.2)))
                        .until(0.466, Interpolator.linear(Math.toRadians(101.2), Math.toRadians(92.8)))
                        .until(0.512, Interpolator.linear(Math.toRadians(92.8), Math.toRadians(90)))
                        .until(1, Interpolator.constant(Math.toRadians(90)))),
                Action.INTAKE));   // flower mech stays down (the team asked)
        steps.add(step("Round The HIVE's Corner Into The FLOWER Spot: shoot the POLLEN (tip 2, bottom CELL)",
                curve(BlueLm2Auto.P4, new Pose(107.5, 32), new Pose(103, 25), BlueLm2Auto.P5)
                        .constant(Math.toRadians(90)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Straight Into The End Wall FLOWER (the 2nd one): take its POLLEN, shoot it (tip 2, bottom CELL)",
                line(BlueLm2Auto.P5, BlueLm2Auto.P6)
                        .constant(Math.toRadians(90)),
                Action.FLOWER_DOWN, Action.INTAKE, Action.SHOOT));
        steps.add(step("Park: Up Beside The HIVE, turning, intake toward the wall",
                curve(BlueLm2Auto.P6, new Pose(107.5, 33), new Pose(109, 46), BlueLm2Auto.P9)
                        .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(Math.toRadians(90), Math.toRadians(180)))),
                Action.FLOWER_UP, Action.PARK));
        return steps;
    }
}
