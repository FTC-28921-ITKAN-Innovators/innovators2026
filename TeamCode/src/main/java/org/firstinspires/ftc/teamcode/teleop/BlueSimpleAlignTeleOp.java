package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/** Blue Simple TeleOp with odometry auto-align. See SimpleAlignTeleOp. */
@TeleOp(name = "Simple Align TeleOp (Blue)", group = "Blue")
public class BlueSimpleAlignTeleOp extends SimpleAlignTeleOp {
    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }
}
