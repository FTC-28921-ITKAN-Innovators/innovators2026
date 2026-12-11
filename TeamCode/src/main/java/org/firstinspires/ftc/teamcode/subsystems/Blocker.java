package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * SWYFT servo that blocks balls from reaching the flywheel. Closed by default,
 * opened only while shooting with the flywheel at speed.
 */
public class Blocker {

    /** Closed and open, measured on the robot by the team. Fine-tune with the Blocker Servo Tuner. */
    public static double CLOSED_POS = 0.750;
    public static double OPEN_POS = 0.590;
    /** Time for the servo to swing open before the intake starts pushing. */
    public static double OPEN_TIME_SEC = 0.15;

    /** Name in the Driver Station configuration (Control Hub servo port 0, the shooter blocker). */
    public static final String HARDWARE_NAME = "gate";

    private final Servo servo;
    private final ElapsedTime sinceOpened = new ElapsedTime();
    private boolean open;

    public Blocker(HardwareMap hardwareMap) {
        // No position is sent here: servos must not move during INIT.
        servo = hardwareMap.get(Servo.class, HARDWARE_NAME);
    }

    /** Call at Start: sends the closed position for the first time. */
    public void start() {
        servo.setPosition(CLOSED_POS);
        open = false;
    }

    public void open() {
        if (!open) {
            servo.setPosition(OPEN_POS);
            sinceOpened.reset();
            open = true;
        }
    }

    public void close() {
        if (open) {
            servo.setPosition(CLOSED_POS);
            open = false;
        }
    }

    public boolean isOpen() { return open; }

    /** True once the blocker has had time to physically get out of the way. */
    public boolean fullyOpen() {
        return open && sinceOpened.seconds() >= OPEN_TIME_SEC;
    }
}
