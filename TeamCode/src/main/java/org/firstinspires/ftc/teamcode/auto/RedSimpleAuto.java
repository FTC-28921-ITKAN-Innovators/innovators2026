package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.FieldConstants;

/** Red simple auto: shoot, forward, left, forward. The distances are in SimpleAuto.java. */
@Autonomous(name = "Red Simple (shoot, move)", group = "Red")
public class RedSimpleAuto extends SimpleAuto {
    // Same start as Red LM2: sideways along the wall, shooter facing the HIVE
    static final Pose START = new Pose(61.5, 9, Math.toRadians(180));

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return START;
    }
}
