package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;

/**
 * Blue alliance, robot-centric driving, SIMPLE SHOOT: no turret encoder needed (the turret
 * servos hold it still, straight out the right side), no auto-aim and no shot table. Hold the right
 * trigger: the flywheel spins to a fixed speed (Flywheel.SIMPLE_SHOOT_RPM) and feeds once it gets
 * there. You aim by driving. The other Blue TeleOps are unchanged.
 */
@TeleOp(name = "Blue Robot Centric (simple shoot)", group = "Blue")
public class BlueRobotCentricSimpleShootTeleOp extends BaseTeleOp {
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

    @Override
    protected boolean simpleShoot() {
        return true;
    }
}
