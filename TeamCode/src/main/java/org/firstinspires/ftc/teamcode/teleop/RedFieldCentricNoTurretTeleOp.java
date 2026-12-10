package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Red alliance, field-centric driving, NO TURRET: the turret is held still pointing straight out the right side and the
 * robot turns to aim while you hold shoot. For when the turret encoder isn't fitted.
 * The "Red Field Centric" TeleOp is the version with the turret.
 */
@TeleOp(name = "Red Field Centric (no turret)", group = "Red")
public class RedFieldCentricNoTurretTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return true;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }

    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
