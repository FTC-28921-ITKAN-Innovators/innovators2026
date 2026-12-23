package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue 2 Tip with NO TURRET: the same paths, but the turret servos hold the turret still (straight,
 * out the right side) and the robot turns on the spot at each shooting spot until the shooter
 * faces the HIVE. For when the turret encoder isn't fitted.
 */
@Autonomous(name = "Blue 2 Tip (no turret)", group = "Blue")
public class Blue2TipNoTurretAuto extends Blue2TipAuto {
    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
