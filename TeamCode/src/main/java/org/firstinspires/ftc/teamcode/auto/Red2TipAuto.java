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
 * Red 2 TIP autonomous: tips our HIVE twice. Starts where Red LM2 starts (same spot, same
 * setup: sideways along the wall, turret straight, facing the HIVE).
 *   1. Back 3 in to LM2's rear spot and shoot the preload into the raised (top) CELL: tip 1.
 *   2. Into the side wall FLOWER (mech down, intake) and take its POLLEN.
 *   3. Down beside the HIVE and round its corner to LM2's FLOWER spot, then shoot into the
 *      other CELL, now raised (bottom): tip 2.
 *   4. Park beside the HIVE, like LM2.
 * The paths are Red LM2's own (paths/red_lm2_turret.pp), the same points as RedLm2Auto; only
 * the GARDEN pickup and the second FLOWER trip are left out. How many balls tip the HIVE is not
 * modelled: each SHOOT feeds for Lm2Auto.FEED_SEC. Not run on the robot.
 */
@Autonomous(name = "Red 2 Tip", group = "Red")
public class Red2TipAuto extends Lm2Auto {

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return RedLm2Auto.START;
    }

    @Override
    protected List<Step> buildSteps() {
        List<Step> steps = new ArrayList<>();
        steps.add(step("Back To The Rear Spot: shoot the preload (tip 1, top CELL)",
                line(RedLm2Auto.START, RedLm2Auto.P2)
                        .constant(Math.toRadians(180)),
                Action.SHOOT));
        steps.add(step("Over The HIVE's Corner Into The Side Wall FLOWER (mech down, intake: take its POLLEN)",
                curve(RedLm2Auto.P2, new Pose(38.5, 17.5), new Pose(40.5, 45), RedLm2Auto.P3)
                        .constant(Math.toRadians(180)),
                Action.FLOWER_DOWN, Action.INTAKE));
        steps.add(step("Back Off It, Turning, Down Beside The HIVE",
                curve(RedLm2Auto.P3, new Pose(37.5, 45), new Pose(34, 61.5), RedLm2Auto.P4)
                        .heading(Interpolator.piecewise()
                        .until(0.026, Interpolator.constant(Math.toRadians(180)))
                        .until(0.064, Interpolator.linear(Math.toRadians(180), Math.toRadians(177.2)))
                        .until(0.103, Interpolator.linear(Math.toRadians(177.2), Math.toRadians(168.8)))
                        .until(0.414, Interpolator.linear(Math.toRadians(168.8), Math.toRadians(101.2)))
                        .until(0.466, Interpolator.linear(Math.toRadians(101.2), Math.toRadians(92.8)))
                        .until(0.512, Interpolator.linear(Math.toRadians(92.8), Math.toRadians(90)))
                        .until(1, Interpolator.constant(Math.toRadians(90)))),
                Action.FLOWER_UP, Action.INTAKE));
        steps.add(step("Round The HIVE's Corner Into The FLOWER Spot: shoot the POLLEN (tip 2, bottom CELL)",
                curve(RedLm2Auto.P4, new Pose(34, 109.5), new Pose(38.5, 116.5), RedLm2Auto.P5)
                        .constant(Math.toRadians(90)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Park: Up Beside The HIVE, turning to face the wall",
                curve(RedLm2Auto.P5, new Pose(32.5, 108.5), new Pose(32.5, 95.5), RedLm2Auto.P9)
                        .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(Math.toRadians(90), Math.toRadians(180)))),
                Action.PARK));
        return steps;
    }
}
