package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.OpModeStorage;

/**
 * Main TeleOp V1: a copy of "Blue/Red Robot Centric (no turret)" that works for either colour.
 * Robot-centric driving, NO TURRET (the turret is held still pointing straight out the right side
 * and the robot turns to aim while you hold shoot). All the controls are in BaseTeleOp.
 *
 * Pick the alliance during INIT (before you press Start) on gamepad 1:
 *   X = BLUE   (the default)
 *   B = RED
 * The Driver Station shows the colour it will use.
 */
@TeleOp(name = "Main TeleOp V1", group = "Main")
public class MainTeleOpV1 extends BaseTeleOp {
    @Override
    protected boolean fieldCentric() {
        return false;
    }

    @Override
    protected FieldConstants.Alliance alliance() {
        return FieldConstants.Alliance.BLUE;   // the default until X or B is pressed
    }

    @Override
    protected boolean fixedShooter() {
        return true;
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) OpModeStorage.alliance = FieldConstants.Alliance.BLUE;
        if (gamepad1.b) OpModeStorage.alliance = FieldConstants.Alliance.RED;
        telemetry.addLine("Press X for BLUE or B for RED before Start.");
        super.init_loop();
    }
}
