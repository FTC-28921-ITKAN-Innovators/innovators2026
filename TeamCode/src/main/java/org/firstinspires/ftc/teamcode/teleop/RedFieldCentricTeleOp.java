package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Red alliance, field-centric driving.
 * Pushing the stick away from you drives away from you, whichever way the robot faces.
 */
@TeleOp(name = "Red Field Centric", group = "Red")
public class RedFieldCentricTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return true;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }
}
