package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.teleop.BaseTeleOp;

/**
 * Fills in shooting/DistanceTable.java. It is the blue turret TeleOp (robot centric) with one change:
 * X saves the speed at the distance the robot is at. Park, hold right trigger, D-pad until shots
 * go in, press X. Then copy the two lines on the screen into DistanceTable.java.
 */
@TeleOp(name = "Distance Table Tuner (Blue)", group = "Test")
public class BlueDistanceTableTuner extends BaseTeleOp {

    @Override protected boolean fieldCentric() { return false; }
    @Override protected FieldConstants.Alliance alliance() { return FieldConstants.Alliance.BLUE; }
    @Override protected boolean tableTuner() { return true; }
}
