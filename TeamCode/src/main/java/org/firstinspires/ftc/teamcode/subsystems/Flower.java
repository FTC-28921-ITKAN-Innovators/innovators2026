package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** SWYFT servo on the flower mech: one button flips it between two positions. */
public class Flower {

    // TODO: find these with a servo tester or by trying values
    public static double POSITION_A = 0.0;   // where it starts
    public static double POSITION_B = 0.6;

    private final Servo servo;
    private boolean atB = false;

    public Flower(HardwareMap hardwareMap) {
        // No position is sent here: servos must not move during INIT.
        servo = hardwareMap.get(Servo.class, "flower");   // Servo Hub port 0
    }

    /** Call at Start: moves to position A. */
    public void start() {
        atB = false;
        servo.setPosition(POSITION_A);
    }

    public void toggle() {
        atB = !atB;
        servo.setPosition(atB ? POSITION_B : POSITION_A);
    }

    public boolean atPositionB() { return atB; }
}
