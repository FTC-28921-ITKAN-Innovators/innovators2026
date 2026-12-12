package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.FieldConstants;

/** Blue simple auto: shoot, forward, left, forward. The distances are in SimpleAuto.java. */
@Autonomous(name = "Blue Simple (shoot, move)", group = "Blue")
public class BlueSimpleAuto extends SimpleAuto {
    // Same start as Blue LM2: sideways along the wall, shooter facing the HIVE
    static final Pose START = new Pose(80, 132.5, Math.toRadians(0));

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return START;
    }
}
