package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/** Red Simple TeleOp with odometry auto-align. See SimpleAlignTeleOp. */
@TeleOp(name = "Simple Align TeleOp (Red)", group = "Red")
public class RedSimpleAlignTeleOp extends SimpleAlignTeleOp {
    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }
}
