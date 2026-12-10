package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Blue alliance, robot-centric driving, NO TURRET: the turret is held still pointing straight out the right side and the
 * robot turns to aim while you hold shoot. For when the turret encoder isn't fitted.
 * The "Blue Robot Centric" TeleOp is the version with the turret.
 */
@TeleOp(name = "Blue Robot Centric (no turret)", group = "Blue")
public class BlueRobotCentricNoTurretTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;
    }

    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
