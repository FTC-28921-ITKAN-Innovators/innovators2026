package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Pushing the stick forward drives toward the robot's front, whichever way it faces. */
@TeleOp(name = "Robot Centric TeleOp", group = "Competition")
public class RobotCentricTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }
}
