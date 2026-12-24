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
 * Blue LM2 autonomous. Paths from paths/blue_lm2_turret.pp (Pedro visualizer),
 * coordinates in inches and headings in degrees, exactly as drawn there. What each step
 * does is in Lm2Auto.
 *
 * To change a path: edit it in the visualizer, save the .pp file into paths/, and copy the
 * new numbers here (or ask for this file to be regenerated from it).
 */
@Autonomous(name = "Blue LM2", group = "Blue")
public class BlueLm2Auto extends Lm2Auto {

    static final Pose START = new Pose(80, 132.5, Math.toRadians(0));
    static final Pose P1 = new Pose(133.5, 132.5);
    static final Pose P2 = new Pose(80, 129.5);
    static final Pose P3 = new Pose(130, 96.5);
    static final Pose P4 = new Pose(107.5, 40);
    static final Pose P5 = new Pose(94, 20);
    static final Pose P6 = new Pose(94, 9);    // 2nd (end wall) FLOWER: was y 12, 3 in further back into it (the team asked)
    static final Pose P7 = new Pose(131.5, 37.5);
    static final Pose P8 = new Pose(94, 17);
    static final Pose P9 = new Pose(109, 72);
    static final Pose P10 = new Pose(129, 70);
    static final Pose P11 = new Pose(131.5, 46.5);

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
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
                        .until(0.15, Interpolator.linear(Math.toRadians(0), Math.toRadians(90)))
                        .until(0.3, Interpolator.linear(Math.toRadians(90), Math.toRadians(180)))
                        .until(1, Interpolator.constant(Math.toRadians(180)))),
                Action.INTAKE));
        steps.add(step("Straight Back To The Rear Spot: shoot the GARDEN",
                line(P1, P2)
                        .constant(Math.toRadians(180)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Over The HIVE's Corner Into The Side Wall FLOWER, intake first (mech down, blocker shut, intake: hold its POLLEN)",
                curve(P2, new Pose(103, 124), new Pose(101, 96.5), P3)
                        .constant(Math.toRadians(180)),
                Action.FLOWER_DOWN, Action.INTAKE));
        steps.add(step("Back Off It, Turning, Down Beside The HIVE (about 3 in off it)",
                curve(P3, new Pose(104, 96.5), new Pose(107.5, 80), P4)
                        .heading(Interpolator.piecewise()
                        .until(0.026, Interpolator.constant(Math.toRadians(180)))
                        .until(0.064, Interpolator.linear(Math.toRadians(180), Math.toRadians(177.2)))
                        .until(0.103, Interpolator.linear(Math.toRadians(177.2), Math.toRadians(168.8)))
                        .until(0.414, Interpolator.linear(Math.toRadians(168.8), Math.toRadians(101.2)))
                        .until(0.466, Interpolator.linear(Math.toRadians(101.2), Math.toRadians(92.8)))
                        .until(0.512, Interpolator.linear(Math.toRadians(92.8), Math.toRadians(90)))
                        .until(1, Interpolator.constant(Math.toRadians(90)))),
                Action.INTAKE));   // flower mech stays down (the team asked)
        steps.add(step("Round The HIVE's Corner Into The FLOWER Spot: shoot the side wall FLOWER's POLLEN",
                curve(P4, new Pose(107.5, 32), new Pose(103, 25), P5)
                        .constant(Math.toRadians(90)),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Straight Into The End Wall FLOWER: intake + shoot",
                line(P5, P6)
                        .constant(Math.toRadians(90)),
                Action.FLOWER_DOWN, Action.INTAKE, Action.SHOOT));
        steps.add(step("Out Of The FLOWER Into The LOADING ZONE In One S, half a turn evenly (intake first)",
                curve(P6, new Pose(94, 24), new Pose(104, 24), new Pose(118, 26), new Pose(131.5, 25.5), P7)
                        .heading(Interpolator.piecewise()
                        .until(0.056, Interpolator.constant(Math.toRadians(90)))
                        .until(0.155, Interpolator.linear(Math.toRadians(90), Math.toRadians(95.6)))
                        .until(0.259, Interpolator.linear(Math.toRadians(95.6), Math.toRadians(112.5)))
                        .until(0.755, Interpolator.linear(Math.toRadians(112.5), Math.toRadians(247.5)))
                        .until(0.849, Interpolator.linear(Math.toRadians(247.5), Math.toRadians(264.4)))
                        .until(0.945, Interpolator.linear(Math.toRadians(264.4), Math.toRadians(270)))
                        .until(1, Interpolator.constant(Math.toRadians(270)))),
                Action.FLOWER_UP, Action.INTAKE));
        steps.add(step("Back Out To The FLOWER Spot, Shoot (the partner's)",
                curve(P7, new Pose(128.5, 19.5), new Pose(111.5, 18.5), P8)
                        .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(Math.toRadians(270), Math.toRadians(180)))),
                Action.INTAKE, Action.SHOOT));
        steps.add(step("Park: Sideways Up Beside The HIVE, intake toward the wall",
                curve(P8, new Pose(112, 33), new Pose(109, 46), P9)
                        .constant(Math.toRadians(180)),
                Action.PARK));
        steps.add(step("Park: U-Turn Over To The Wall, its one quarter turn",
                curve(P9, new Pose(109, 86), new Pose(129, 86), P10)
                        .heading(Interpolator.piecewise()
                        .until(0.05, Interpolator.constant(Math.toRadians(180)))
                        .until(0.133, Interpolator.linear(Math.toRadians(180), Math.toRadians(177.2)))
                        .until(0.226, Interpolator.linear(Math.toRadians(177.2), Math.toRadians(168.8)))
                        .until(0.804, Interpolator.linear(Math.toRadians(168.8), Math.toRadians(101.2)))
                        .until(0.884, Interpolator.linear(Math.toRadians(101.2), Math.toRadians(92.8)))
                        .until(0.957, Interpolator.linear(Math.toRadians(92.8), Math.toRadians(90)))
                        .until(1, Interpolator.constant(Math.toRadians(90)))),
                Action.PARK));
        steps.add(step("Park Along The Wall",
                line(P10, P11)
                        .constant(Math.toRadians(90)),
                Action.PARK));
        return steps;
    }
}
