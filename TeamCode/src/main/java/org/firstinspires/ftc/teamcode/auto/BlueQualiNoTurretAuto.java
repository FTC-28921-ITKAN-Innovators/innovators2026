package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue Quali with NO TURRET: the same paths, but the turret servos hold the turret still (pointing
 * out the back) and the robot turns on the spot at each shooting spot until the shooter faces the
 * HIVE. For when the turret encoder isn't fitted. "Blue Quali" is the version where the turret aims.
 */
@Autonomous(name = "Blue Quali (no turret)", group = "Blue")
public class BlueQualiNoTurretAuto extends BlueQualiAuto {
    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
