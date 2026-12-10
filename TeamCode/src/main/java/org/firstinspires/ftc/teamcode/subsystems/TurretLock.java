package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * For the no-turret TeleOps: holds the turret still with its 4 CR servos and never turns it.
 * It doesn't touch the turret encoder, so it works with the encoder unplugged.
 *
 * The servos get 0 power (their "stop" signal) from INIT on, and again every RESEND_SEC.
 * With no signal at all a servo turns freely; told to stop, it resists being turned. How
 * firmly depends on the servo: check by hand that the turret doesn't swing easily.
 *
 * Limit: without the encoder the code can't see where the turret is, so it can't push it
 * back if something knocks it. Point the turret straight (out the right side, where it starts in auto:
 * HeadingAim.SHOOTER_FACING_DEG) before INIT. For matches, also lock it mechanically (pin or zip tie).
 */
public class TurretLock {

    /** Send the stop signal again this often, seconds, in case a servo lost it. */
    public static double RESEND_SEC = 1.0;

    private final CRServo[] servos = new CRServo[4];
    private final ElapsedTime sinceSent = new ElapsedTime();

    public TurretLock(HardwareMap hardwareMap) {
        for (int i = 0; i < servos.length; i++) {
            servos[i] = hardwareMap.get(CRServo.class, "turret" + (i + 1));   // same names as Turret
            servos[i].setDirection(Turret.SERVO_DIRECTION);
        }
        hold();   // brake straight away, so the turret doesn't flop around during INIT
    }

    /** Call every loop. */
    public void update() {
        if (sinceSent.seconds() >= RESEND_SEC) hold();
    }

    /** 0 power to all four servos: stopped and braking. */
    public void hold() {
        for (CRServo servo : servos) servo.setPower(0.0);
        sinceSent.reset();
    }
}
