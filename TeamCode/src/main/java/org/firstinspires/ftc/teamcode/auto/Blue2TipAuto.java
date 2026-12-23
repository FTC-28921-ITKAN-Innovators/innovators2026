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
 *   1. Back 3 in to LM2's rear spot and shoot the preload into the raised (top) CELL: tip 1.
 *   2. Into the side wall FLOWER (mech down, intake) and take its POLLEN.
 *   3. Down beside the HIVE and round its corner to LM2's FLOWER spot, then shoot into the
 *      other CELL, now raised (bottom): tip 2.
 *   4. Park beside the HIVE, like LM2.
 * The paths are Blue LM2's own (paths/blue_lm2_turret.pp), the same points as BlueLm2Auto; only
 * the GARDEN pickup and the second FLOWER trip are left out. How many balls tip the HIVE is not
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
        steps.add(step("Back To The Rear Spot: shoot the preload (tip 1, top CELL)",
                line(BlueLm2Auto.START, BlueLm2Auto.P2)
                        .constant(Math.toRadians(0)),
                Action.SHOOT));
        steps.add(step("Over The HIVE's Corner Into The Side Wall FLOWER (mech down, intake: take its POLLEN)",
                curve(BlueLm2Auto.P2, new Pose(103, 124), new Pose(101, 96.5), BlueLm2Auto.P3)
                        .constant(Math.toRadians(0)),
                Action.FLOWER_DOWN, Action.INTAKE));
        steps.add(step("Back Off It, Turning, Down Beside The HIVE",
                curve(BlueLm2Auto.P3, new Pose(104, 96.5), new Pose(107.5, 80), BlueLm2Auto.P4)
                        .heading(Interpolator.piecewise()
                        .until(0.026, Interpolator.constant(Math.toRadians(0)))
                        .until(0.064, Interpolator.linear(Math.toRadians(0), Math.toRadians(357.2)))
                        .until(0.103, Interpolator.linear(Math.toRadians(357.2), Math.toRadians(348.8)))
                        .until(0.414, Interpolator.linear(Math.toRadians(348.8), Math.toRadians(281.2)))
                        .until(0.466, Interpolator.linear(Math.toRadians(281.2), Math.toRadians(272.8)))
                        .until(0.512, Interpolator.linear(Math.toRadians(272.8), Math.toRadians(270)))
                        .until(1, Interpolator.constant(Math.toRadians(270)))),
                Action.FLOWER_UP, Action.INTAKE));
        steps.add(step("Round The HIVE's Corner Into The FLOWER Spot: shoot the POLLEN (tip 2, bottom CELL)",
                curve(BlueLm2Auto.P4, new Pose(107.5, 32), new Pose(103, 25), BlueLm2Auto.P5)
                        .constant(Math.toRadians(270)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Park: Up Beside The HIVE, turning to face the wall",
                curve(BlueLm2Auto.P5, new Pose(107.5, 33), new Pose(109, 46), BlueLm2Auto.P9)
                        .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(Math.toRadians(270), Math.toRadians(0)))),
                Action.PARK));
        return steps;
    }
}
