package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red 2 Tip with NO TURRET: the same paths, but the turret servos hold the turret still (straight,
 * out the right side) and the robot turns on the spot at each shooting spot until the shooter
 * faces the HIVE. For when the turret encoder isn't fitted.
 */
@Autonomous(name = "Red 2 Tip (no turret)", group = "Red")
public class Red2TipNoTurretAuto extends Red2TipAuto {
    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
