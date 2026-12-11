package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.lynx.LynxController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Finds the two positions of a two-position servo (the flower mech, the shooter blocker).
 * Move the servo a little at a time until it sits where you want, save that as position 1 or 2,
 * then press A to flip between them like the robot does.
 *
 * Controls (gamepad 1):
 *   D-pad up / down       move by FINE_STEP (0.01)
 *   D-pad right / left    move by COARSE_STEP (0.05)
 *   hold either trigger   ten times smaller steps (0.001 and 0.005)
 *   X / Y                 go to position 1 / position 2
 *   A                     flip between position 1 and position 2
 *   left / right bumper   save where the servo is now as position 1 / position 2
 *   B                     turn the servo's output back on where it is (after the hub cut it)
 *
 * The servo doesn't move during INIT or at Start: the saved positions may still be untuned and
 * could drive the mech into a hard stop. The first press decides: X or Y goes to a saved
 * position, a D-pad button starts from the middle (0.5).
 * Saved positions are used by every OpMode until the robot is powered off or new code is
 * installed. To keep them for good, copy the two lines shown on the Driver Station into the
 * subsystem's Java file.
 *
 * Why every move clears the SDK's memory first: the SDK remembers it has turned a port's output
 * on and never sends that command again. If the hub turns the port off by itself (for example
 * after the servo stalls against a hard stop), the servo goes limp and later positions do
 * nothing until a new OpMode starts. So each move makes the SDK send "output on" again, and the
 * hub's real output state is read twice a second and shown on the Driver Station.
 *
 * Hubs: from INIT on, telemetry lists every hub (Control Hub, Expansion Hub, Servo Hub), whether
 * it is answering, the battery voltage it measures, and how many times it stopped answering
 * during this run, so a hub that drops out for a moment still shows. The servo's own hub is
 * marked. Any warning the SDK has for a hub (for example that it reset) is shown under it.
 */
public abstract class ServoTuner extends OpMode {

    public static double FINE_STEP = 0.01;
    public static double COARSE_STEP = 0.05;
    /** Holding a trigger multiplies the steps by this. */
    public static double PRECISE_FACTOR = 0.1;
    /** Where the first D-pad press puts the servo. */
    public static double START_POSITION = 0.5;
    /** How often the hub's real output state is read, seconds (each read is one message to the hub). */
    public static double OUTPUT_CHECK_SEC = 0.5;
    /** How often every hub is checked, seconds (one voltage read per hub, which also tests the link). */
    public static double HUB_CHECK_SEC = 0.5;

    private Servo servo;
    private List<LynxModule> hubs;
    private boolean[] hubDown;     // not answering at the last check
    private int[] hubDrops;        // times it went from answering to not answering
    private double[] hubVolts;     // battery voltage the hub measured at its last good check
    private int servoHubAddress = -1;   // module address of the servo's hub, -1 if unknown
    private final ElapsedTime sinceHubCheck = new ElapsedTime();
    private double position = Double.NaN;   // NaN until the first command: the servo is off
    private int lastGoTo = 0;   // 1 or 2 when the servo is at that saved position, else 0
    private final ElapsedTime sinceOutputCheck = new ElapsedTime();
    private Boolean hubOutputOn;   // what the hub last said about this port's output; null = it can't say
    private boolean outputChecked = false;   // false from each move until the next check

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
        hubs = hardwareMap.getAll(LynxModule.class);
        hubDown = new boolean[hubs.size()];
        hubDrops = new int[hubs.size()];
        hubVolts = new double[hubs.size()];
        // The connection info reads like "... module 3; port 0": the number is the hub's address
        Matcher m = Pattern.compile("module\\s*(\\d+)").matcher(String.valueOf(servo.getConnectionInfo()));
        if (m.find()) servoHubAddress = Integer.parseInt(m.group(1));
        checkHubs();
        telemetry.addLine(mechName() + " servo tuner. The servo stays still at Start: press X or Y to go to a "
                + "saved position, or a D-pad button to start from the middle.");
        showSaved();
    }

    @Override
    public void init_loop() {
        telemetry.addLine(mechName() + " servo tuner. Press Start when the hubs below are all connected.");
        showHubs();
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
        if (gamepad1.bWasPressed() && !Double.isNaN(position)) moveTo(position);

        if (!Double.isNaN(position) && sinceOutputCheck.seconds() >= OUTPUT_CHECK_SEC) {
            hubOutputOn = readHubOutput();
            outputChecked = true;
            sinceOutputCheck.reset();
        }

        telemetry.addData(mechName() + " servo", Double.isNaN(position) ? "off (not sent yet)"
                : String.format(Locale.US, "%.3f%s", position,
                        lastGoTo == 0 ? "" : String.format(Locale.US, "  (at position %d)", lastGoTo)));
        if (!Double.isNaN(position)) {
            telemetry.addData("Port output (read from the hub)",
                    !outputChecked ? "checking..." : hubOutputOn == null ? "can't be read"
                            : hubOutputOn ? "ON" : "OFF");
            if (outputChecked && Boolean.FALSE.equals(hubOutputOn)) {
                telemetry.addLine("The hub turned this port OFF, so the servo is limp. This usually means it "
                        + "stalled against a hard stop. Pick a position away from the stop, or press B to "
                        + "turn it back on where it is.");
            }
        }
        telemetry.addLine(String.format(Locale.US,
                "D-pad up/down %.3f, right/left %.3f. Hold a trigger for steps x%.1f.",
                FINE_STEP, COARSE_STEP, PRECISE_FACTOR));
        telemetry.addLine("X / Y go to position 1 / 2, A flips between them. LB / RB saves here as 1 / 2. "
                + "B turns the output back on.");
        showSaved();
        showHubs();
    }

    /** Checks every hub (at most every HUB_CHECK_SEC) and shows the result. */
    private void showHubs() {
        if (sinceHubCheck.seconds() >= HUB_CHECK_SEC) checkHubs();
        telemetry.addLine();
        telemetry.addLine("Hubs (checked twice a second):");
        if (hubs.isEmpty()) telemetry.addLine("  no hubs found in the configuration");
        boolean servoHubListed = false;
        for (int i = 0; i < hubs.size(); i++) {
            LynxModule hub = hubs.get(i);
            boolean servos = hub.getModuleAddress() == servoHubAddress;
            servoHubListed |= servos;
            String state = hubDown[i] ? "NOT CONNECTED" : String.format(Locale.US, "connected, %.1f V", hubVolts[i]);
            String drops = hubDrops[i] == 0 ? "" : String.format(Locale.US, ", dropped out %d time%s",
                    hubDrops[i], hubDrops[i] == 1 ? "" : "s");
            telemetry.addLine(String.format(Locale.US, "  %s (address %d): %s%s%s", hubName(hub),
                    hub.getModuleAddress(), state, drops, servos ? "  <- this servo" : ""));
            for (String warning : hub.getGlobalWarnings()) telemetry.addLine("    ! " + warning);
        }
        ServoController controller = servo.getController();
        if (controller instanceof LynxController) {
            LynxController lynx = (LynxController) controller;
            telemetry.addLine(String.format(Locale.US, "  %s servo controller: %s, %s", mechName(),
                    lynx.getHealthStatus(), lynx.getArmingState()));
        }
        if (!servoHubListed) {
            telemetry.addLine("  This servo's hub isn't in the list above (" + servo.getConnectionInfo() + ")");
        }
    }

    private void checkHubs() {
        for (int i = 0; i < hubs.size(); i++) {
            LynxModule hub = hubs.get(i);
            boolean down = hub.isNotResponding();
            if (!down) {
                // A read the hub has to answer: if it doesn't, the SDK marks it not responding
                double volts = hub.getInputVoltage(VoltageUnit.VOLTS);
                down = hub.isNotResponding();
                if (!down) hubVolts[i] = volts;
            }
            if (down && !hubDown[i]) hubDrops[i]++;
            hubDown[i] = down;
        }
        sinceHubCheck.reset();
    }

    /** The hub's name in the robot configuration, such as "Servo Hub 3". */
    private String hubName(LynxModule hub) {
        Set<String> names = hardwareMap.getNamesOf(hub);
        return names.isEmpty() ? hub.getDeviceName() : names.iterator().next();
    }

    private void showSaved() {
        telemetry.addLine();
        telemetry.addLine("Saved (used until power off or new code). To keep them, put these in " + javaFile() + ":");
        for (int which = 1; which <= 2; which++) {
            telemetry.addLine(String.format(Locale.US, "  public static double %s = %.3f;   // %d: %s",
                    fieldName(which), getSaved(which), which, meaning(which)));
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
        sinceOutputCheck.reset();   // give the hub a moment before checking the output
        outputChecked = false;      // shows "checking..." until then, not "can't be read"
    }

    /** Asks the hub whether this port's output is on. Null if this controller can't say. */
    private Boolean readHubOutput() {
        ServoController controller = servo.getController();
        if (!(controller instanceof LynxServoController)) return null;
        // With the memory cleared, the SDK asks the hub instead of answering from memory. That also
        // stores the real answer, so the next move turns the output back on if it was off.
        LynxServoController lynx = (LynxServoController) controller;
        lynx.forgetLastKnown();
        return lynx.isServoPwmEnabled(servo.getPortNumber());
    }
}
