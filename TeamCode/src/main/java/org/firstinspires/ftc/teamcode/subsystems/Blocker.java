package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * SWYFT servo that blocks balls from reaching the flywheel. Closed by default,
 * opened only while shooting with the flywheel at speed.
 */
public class Blocker {

    /** Closed: 0.990, the team's first reading. Check it with the Blocker Servo Tuner (Test group). */
    public static double CLOSED_POS = 0.990;
    /**
     * Open: 90° clockwise from closed. Worked out, not measured yet: the hub sends 600-2400 µs for
     * positions 0 to 1, and a SWYFT servo turns 270° over 500-2500 µs, so 0 to 1 is about 243° and
     * 90° is 0.370. From 0.990 it can only go down, so 0.990 - 0.370 = 0.620. Check it with the
     * tuner (Y). If lowering the number turns it counterclockwise instead, 90° clockwise from
     * 0.990 is out of reach: refit the horn (README, servo tuners) and find both again.
     */
    public static double OPEN_POS = 0.620;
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
