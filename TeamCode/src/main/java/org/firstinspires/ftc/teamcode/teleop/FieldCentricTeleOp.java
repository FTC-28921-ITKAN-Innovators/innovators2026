package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Pushing the stick away from you always drives the robot away from you, whichever
 * way it faces. Needs working Pinpoint localization. Press Start to re-set "forward".
 */
@TeleOp(name = "Field Centric TeleOp", group = "Competition")
public class FieldCentricTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return true;
    }
}
