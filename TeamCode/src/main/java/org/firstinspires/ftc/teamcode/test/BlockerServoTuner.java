package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Blocker;

/** Finds Blocker.CLOSED_POS and OPEN_POS. Controls are in {@link ServoTuner}. */
@TeleOp(name = "Blocker Servo Tuner", group = "Test")
public class BlockerServoTuner extends ServoTuner {

    @Override protected String mechName() { return "Blocker"; }
    @Override protected String hardwareName() { return Blocker.HARDWARE_NAME; }
    @Override protected String javaFile() { return "subsystems/Blocker.java"; }

    @Override
    protected String fieldName(int which) { return which == 1 ? "CLOSED_POS" : "OPEN_POS"; }

    @Override
    protected String meaning(int which) {
        return which == 1 ? "closed, stops balls (where it starts)" : "open, lets balls into the flywheel";
    }

    @Override
    protected double getSaved(int which) { return which == 1 ? Blocker.CLOSED_POS : Blocker.OPEN_POS; }

    @Override
    protected void setSaved(int which, double value) {
        if (which == 1) Blocker.CLOSED_POS = value; else Blocker.OPEN_POS = value;
    }
}
