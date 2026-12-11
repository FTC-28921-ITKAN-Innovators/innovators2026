package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;

import java.util.Locale;

/**
 * Finds the two positions of a two-position servo (the flower mech, the shooter blocker).
 * Move the servo a little at a time until it sits where you want, save that as position 1 or 2,
 * then press A to flip between them like the robot does. The screen shows only the values.
 *
 * Controls (gamepad 1):
 *   D-pad up / down       move by FINE_STEP (0.01)
 *   D-pad right / left    move by COARSE_STEP (0.05)
 *   hold either trigger   ten times smaller steps (0.001 and 0.005)
 *   X / Y                 go to position 1 / position 2
 *   A                     flip between position 1 and position 2
 *   left / right bumper   save where the servo is now as position 1 / position 2
 *   B                     send the position again (turns the output back on if the hub cut it)
 *
 * The servo doesn't move during INIT or at Start: the saved positions may still be untuned and
 * could drive the mech into a hard stop. The first press decides: X or Y goes to a saved
 * position, a D-pad button starts from the middle (0.5).
 * Saved positions are used by every OpMode until the robot is powered off or new code is
 * installed. To keep them for good, copy the numbers into the subsystem's Java file.
 *
 * Why every move clears the SDK's memory first: the SDK remembers it has turned a port's output
 * on and never sends that command again. If the hub turns the port off by itself (for example
 * after the servo stalls against a hard stop), the servo goes limp and later positions do
 * nothing until a new OpMode starts. So each move makes the SDK send "output on" again.
 */
public abstract class ServoTuner extends OpMode {

    public static double FINE_STEP = 0.01;
    public static double COARSE_STEP = 0.05;
    /** Holding a trigger multiplies the steps by this. */
    public static double PRECISE_FACTOR = 0.1;
    /** Where the first D-pad press puts the servo. */
    public static double START_POSITION = 0.5;

    private Servo servo;
    private double position = Double.NaN;   // NaN until the first command: the servo is off
    private int lastGoTo = 0;   // 1 or 2 when the servo is at that saved position, else 0

    /** Name shown on telemetry, for example "Flower". */
    protected abstract String mechName();
    /** Name in the Driver Station configuration. */
    protected abstract String hardwareName();
    /** Java file the positions live in, for example "subsystems/Flower.java". */
    protected abstract String javaFile();
    /** Field names of position 1 and 2, for example "POSITION_A". */
    protected abstract String fieldName(int which);
    /** What position 1 and 2 mean, for example "up, where it starts". */
    protected abstract String meaning(int which);
    protected abstract double getSaved(int which);
    protected abstract void setSaved(int which, double value);

    @Override
    public void init() {
        // No position is sent here: servos must not move during INIT.
        servo = hardwareMap.get(Servo.class, hardwareName());
        showValues();
    }

    @Override
    public void init_loop() {
        showValues();
    }

    @Override
    public void loop() {
        // Read every press once, every loop.
        boolean pressUp = gamepad1.dpadUpWasPressed();
        boolean pressDown = gamepad1.dpadDownWasPressed();
        boolean pressRight = gamepad1.dpadRightWasPressed();
        boolean pressLeft = gamepad1.dpadLeftWasPressed();
        boolean pressX = gamepad1.xWasPressed();
        boolean pressY = gamepad1.yWasPressed();
        boolean pressA = gamepad1.aWasPressed();
        boolean pressB = gamepad1.bWasPressed();
        boolean pressLB = gamepad1.leftBumperWasPressed();
        boolean pressRB = gamepad1.rightBumperWasPressed();
        boolean precise = gamepad1.left_trigger > 0.5 || gamepad1.right_trigger > 0.5;
        double scale = precise ? PRECISE_FACTOR : 1.0;

        double move = 0.0;
        if (pressUp) move += FINE_STEP * scale;
        if (pressDown) move -= FINE_STEP * scale;
        if (pressRight) move += COARSE_STEP * scale;
        if (pressLeft) move -= COARSE_STEP * scale;
        if (pressUp || pressDown || pressRight || pressLeft) {
            moveTo(Double.isNaN(position) ? START_POSITION : position + move);
            lastGoTo = 0;
        }

        if (pressX) goTo(1);
        if (pressY) goTo(2);
        if (pressA) goTo(lastGoTo == 1 ? 2 : 1);
        // Saving never moves the servo. Nothing to save until it has been sent somewhere.
        if (pressLB && !Double.isNaN(position)) save(1);
        if (pressRB && !Double.isNaN(position)) save(2);
        // B sends the same position again, which turns the output back on without moving the servo.
        if (pressB && !Double.isNaN(position)) moveTo(position);

        showValues();
    }

    /** The only telemetry: where the servo is and the two saved positions. */
    private void showValues() {
        telemetry.addData(mechName() + " servo", Double.isNaN(position) ? "-"
                : String.format(Locale.US, "%.3f", position));
        for (int which = 1; which <= 2; which++) {
            telemetry.addData(fieldName(which), String.format(Locale.US, "%.3f", getSaved(which)));
        }
    }

    private void save(int which) {
        setSaved(which, position);
        lastGoTo = which;   // the servo is at that position now, so A flips away from it
    }

    private void goTo(int which) {
        moveTo(getSaved(which));
        lastGoTo = which;
    }

    private void moveTo(double target) {
        // Round to 0.001 so the shown value is exactly what's sent, with no 0.30000000004s.
        position = Math.round(Math.max(0.0, Math.min(1.0, target)) * 1000.0) / 1000.0;
        // Make the SDK forget what it last sent, so setPosition really sends the position AND the
        // "output on" command, even if the hub has turned the port off by itself.
        ServoController controller = servo.getController();
        if (controller instanceof LynxServoController) {
            ((LynxServoController) controller).forgetLastKnown();
        } else if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmDisable();   // the next setPosition turns it back on
        }
        servo.setPosition(position);
    }
}
