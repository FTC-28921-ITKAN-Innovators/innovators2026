package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Flower;

/** Finds Flower.POSITION_A and POSITION_B. Controls are in {@link ServoTuner}. */
@TeleOp(name = "Flower Servo Tuner", group = "Test")
public class FlowerServoTuner extends ServoTuner {

    @Override protected String mechName() { return "Flower"; }
    @Override protected String hardwareName() { return Flower.HARDWARE_NAME; }
    @Override protected String javaFile() { return "subsystems/Flower.java"; }

    @Override
    protected String fieldName(int which) { return which == 1 ? "POSITION_A" : "POSITION_B"; }

    @Override
    protected String meaning(int which) {
        return which == 1 ? "up, where it starts" : "down (auto's FLOWER_DOWN)";
    }

    @Override
    protected double getSaved(int which) { return which == 1 ? Flower.POSITION_A : Flower.POSITION_B; }

    @Override
    protected void setSaved(int which, double value) {
        if (which == 1) Flower.POSITION_A = value; else Flower.POSITION_B = value;
    }
}
