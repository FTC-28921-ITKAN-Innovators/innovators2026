package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Blue alliance, robot-centric driving.
 * Pushing the stick forward drives the way the robot faces.
 */
@TeleOp(name = "Blue Robot Centric", group = "Blue")
public class BlueRobotCentricTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }
}
