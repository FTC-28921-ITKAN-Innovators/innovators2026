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
 * Red LM2 autonomous. Paths from paths/red_lm2_turret.pp (Pedro visualizer),
 * coordinates in inches and headings in degrees, exactly as drawn there. What each step
 * does is in Lm2Auto.
 *
 * To change a path: edit it in the visualizer, save the .pp file into paths/, and copy the
 * new numbers here (or ask for this file to be regenerated from it).
 */
@Autonomous(name = "Red LM2", group = "Red")
public class RedLm2Auto extends Lm2Auto {

    static final Pose START = new Pose(61.5, 9, Math.toRadians(180));
    static final Pose P1 = new Pose(8, 9);
    static final Pose P2 = new Pose(61.5, 12);
    static final Pose P3 = new Pose(11.5, 45);
    static final Pose P4 = new Pose(34, 101.5);
    static final Pose P5 = new Pose(47, 121.5);
    static final Pose P6 = new Pose(47, 132.5);    // 2nd (end wall) FLOWER: was y 129.5, 3 in further back into it (the team asked)
    static final Pose P7 = new Pose(10, 104);
    static final Pose P8 = new Pose(47, 124.5);
    static final Pose P9 = new Pose(32.5, 69.5);
    static final Pose P10 = new Pose(12.5, 71.5);
    static final Pose P11 = new Pose(10, 95);

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return START;
    }

    @Override
    protected List<Step> buildSteps() {
        List<Step> steps = new ArrayList<>();
        steps.add(step("Garden Line (intake)",
                line(START, P1)
                        .heading(Interpolator.piecewise()   // spin half a turn first, so the intake (the back) leads
                        .until(0.15, Interpolator.linear(Math.toRadians(180), Math.toRadians(270)))
                        .until(0.3, Interpolator.linear(Math.toRadians(270), Math.toRadians(0)))
                        .until(1, Interpolator.constant(Math.toRadians(0)))),
                Action.INTAKE));
        steps.add(step("Straight Back To The Rear Spot: shoot the GARDEN",
                line(P1, P2)
                        .constant(Math.toRadians(0)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Over The HIVE's Corner Into The Side Wall FLOWER, intake first (mech down, blocker shut, intake: hold its POLLEN)",
                curve(P2, new Pose(38.5, 17.5), new Pose(40.5, 45), P3)
                        .constant(Math.toRadians(0)),
                Action.FLOWER_DOWN, Action.INTAKE));
        steps.add(step("Back Off It, Turning, Down Beside The HIVE (about 3 in off it)",
                curve(P3, new Pose(37.5, 45), new Pose(34, 61.5), P4)
                        .heading(Interpolator.piecewise()
                        .until(0.026, Interpolator.constant(Math.toRadians(0)))
                        .until(0.064, Interpolator.linear(Math.toRadians(0), Math.toRadians(357.2)))
                        .until(0.103, Interpolator.linear(Math.toRadians(357.2), Math.toRadians(348.8)))
                        .until(0.414, Interpolator.linear(Math.toRadians(348.8), Math.toRadians(281.2)))
                        .until(0.466, Interpolator.linear(Math.toRadians(281.2), Math.toRadians(272.8)))
                        .until(0.512, Interpolator.linear(Math.toRadians(272.8), Math.toRadians(270)))
                        .until(1, Interpolator.constant(Math.toRadians(270)))),
                Action.INTAKE));   // flower mech stays down (the team asked)
        steps.add(step("Round The HIVE's Corner Into The FLOWER Spot: shoot the side wall FLOWER's POLLEN",
                curve(P4, new Pose(34, 109.5), new Pose(38.5, 116.5), P5)
                        .constant(Math.toRadians(270)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Straight Into The End Wall FLOWER: intake + shoot",
                line(P5, P6)
                        .constant(Math.toRadians(270)),
                Action.FLOWER_DOWN, Action.INTAKE, Action.SHOOT));
        steps.add(step("Out Of The FLOWER Into The LOADING ZONE In One S, half a turn evenly (intake first)",
                curve(P6, new Pose(47, 117.5), new Pose(37.5, 117.5), new Pose(23.5, 115.5), new Pose(10, 116), P7)
                        .heading(Interpolator.piecewise()
                        .until(0.056, Interpolator.constant(Math.toRadians(270)))
                        .until(0.155, Interpolator.linear(Math.toRadians(270), Math.toRadians(275.6)))
                        .until(0.259, Interpolator.linear(Math.toRadians(275.6), Math.toRadians(292.5)))
                        .until(0.755, Interpolator.linear(Math.toRadians(292.5), Math.toRadians(67.5)))
                        .until(0.849, Interpolator.linear(Math.toRadians(67.5), Math.toRadians(84.4)))
                        .until(0.945, Interpolator.linear(Math.toRadians(84.4), Math.toRadians(90)))
                        .until(1, Interpolator.constant(Math.toRadians(90)))),
                Action.FLOWER_UP, Action.INTAKE));
        steps.add(step("Back Out To The FLOWER Spot, Shoot (the partner's)",
                curve(P7, new Pose(13, 122), new Pose(30, 123), P8)
                        .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(Math.toRadians(90), Math.toRadians(0)))),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Park: Sideways Up Beside The HIVE, intake toward the wall",
                curve(P8, new Pose(29.5, 108.5), new Pose(32.5, 95.5), P9)
                        .constant(Math.toRadians(0)),
                Action.PARK));
        steps.add(step("Park: U-Turn Over To The Wall, its one quarter turn",
                curve(P9, new Pose(32.5, 55.5), new Pose(12.5, 55.5), P10)
                        .heading(Interpolator.piecewise()
                        .until(0.05, Interpolator.constant(Math.toRadians(0)))
                        .until(0.133, Interpolator.linear(Math.toRadians(0), Math.toRadians(357.2)))
                        .until(0.226, Interpolator.linear(Math.toRadians(357.2), Math.toRadians(348.8)))
                        .until(0.804, Interpolator.linear(Math.toRadians(348.8), Math.toRadians(281.2)))
                        .until(0.884, Interpolator.linear(Math.toRadians(281.2), Math.toRadians(272.8)))
                        .until(0.957, Interpolator.linear(Math.toRadians(272.8), Math.toRadians(270)))
                        .until(1, Interpolator.constant(Math.toRadians(270)))),
                Action.PARK));
        steps.add(step("Park Along The Wall",
                line(P10, P11)
                        .constant(Math.toRadians(270)),
                Action.PARK));
        return steps;
    }
}
