package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue LM2 with NO TURRET: the same paths (paths/blue_lm2_turret.pp, drawn for the turret robot), but the turret servos hold the turret still (straight,
 * out the right side, the way it starts) and the robot turns on the spot at each shooting spot until the shooter faces the
 * HIVE. For when the turret encoder isn't fitted. "Blue LM2" is the version where the turret aims.
 */
@Autonomous(name = "Blue LM2 (no turret)", group = "Blue")
public class BlueLm2NoTurretAuto extends BlueLm2Auto {
    @Override
    protected boolean fixedShooter() {
        return true;
    }
}
