package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Red alliance, robot-centric driving.
 * Pushing the stick forward drives the way the robot faces.
 */
@TeleOp(name = "Red Robot Centric", group = "Red")
public class RedRobotCentricTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }
}
