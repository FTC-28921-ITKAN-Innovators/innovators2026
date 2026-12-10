package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Red alliance, robot-centric driving, SIMPLE SHOOT: no turret encoder needed (the turret
 * servos hold it still, straight out the right side), no auto-aim and no shot table. Hold the right
 * trigger: the flywheel spins to a fixed speed (Flywheel.SIMPLE_SHOOT_RPM) and feeds once it gets
 * there. You aim by driving. The other Red TeleOps are unchanged.
 */
@TeleOp(name = "Red Robot Centric (simple shoot)", group = "Red")
public class RedRobotCentricSimpleShootTeleOp extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.RED;
    }

    @Override
    protected boolean fixedShooter() {
        return true;
    }

    @Override
    protected boolean simpleShoot() {
        return true;
    }
}
