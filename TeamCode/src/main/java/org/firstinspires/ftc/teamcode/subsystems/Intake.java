package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Two SWYFT 5.18:1 motors that intake and feed the shooter. They spin in opposite
 * directions: the second motor is reversed in software, so the same power value
 * turns them opposite ways.
 */
public class Intake {

    // TODO: if the motors fight each other or spin the wrong way, flip these
    public static DcMotorSimple.Direction IN1_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction IN2_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public static double INTAKE_POWER = 1.0;
    public static double OUTTAKE_POWER = -0.8;
    public static double FEED_POWER = 0.7;   // pushing POLLEN into the flywheel (was 0.8; the team asked for 0.7)

    public enum State { STOPPED, INTAKING, OUTTAKING, FEEDING }

    private final DcMotorEx left;
    private final DcMotorEx right;
    private State state = State.STOPPED;
    private double lastPower = Double.NaN;

    public Intake(HardwareMap hardwareMap) {
        left = hardwareMap.get(DcMotorEx.class, "in1");    // Expansion Hub motor port 3
        right = hardwareMap.get(DcMotorEx.class, "in2");   // Expansion Hub motor port 1

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        left.setDirection(IN1_DIRECTION);
        right.setDirection(IN2_DIRECTION);
    }

    public void intake() { set(State.INTAKING); }
    public void outtake() { set(State.OUTTAKING); }
    public void feed() { set(State.FEEDING); }
    /** Feed at this power instead of FEED_POWER (the autos feed slower). */
    public void feed(double power) {
        state = State.FEEDING;
        if (power != lastPower) {
            left.setPower(power);
            right.setPower(power);
            lastPower = power;
        }
    }
    public void stop() { set(State.STOPPED); }

    public State state() { return state; }

    private void set(State newState) {
        state = newState;
        double power;
        switch (newState) {
            case INTAKING:  power = INTAKE_POWER; break;
            case OUTTAKING: power = OUTTAKE_POWER; break;
            case FEEDING:   power = FEED_POWER; break;
            default:        power = 0.0;
        }
        // Only talk to the hub when the power actually changes (keeps loops fast)
        if (power != lastPower) {
            left.setPower(power);
            right.setPower(power);
            lastPower = power;
        }
    }
}
