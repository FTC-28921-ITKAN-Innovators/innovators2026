package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.OptionalDouble;

/**
 * Robot constants for Pedro Pathing 3.
 *
 * The Pinpoint block holds the measured robot v9-solar values (in millimetres). The other blocks
 * are placeholders. Fill them in with AutoTune:
 *   1. Deploy the code, connect to the robot's Wi-Fi, open http://192.168.43.1:10158
 *   2. Run the Mecanum, then Pinpoint, then Foresight procedures (see Tuning.java)
 *   3. Each procedure's Java tab gives you a block: paste it over the matching one here.
 *      Replace the WHOLE block, unit lines included: the tuners work in inches.
 */
public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                // SWYFT Drive V2 (110 mm mecanum). Left side reversed (tested on the robot).
                // Control Hub motor ports: 0 bl, 1 fl, 2 br, 3 fr
                // Diagonal pairs swapped (fl <-> br, fr <-> bl), each motor keeping its own direction.
                // With fl/bl/fr/br in their own slots, forward and strafe were right but a POSITIVE turn
                // spun the robot CLOCKWISE (Odometry Direction Check, Dec 2026). Pedro needs positive =
                // counterclockwise (its heading control and HeadingAim count that way). Swapping the
                // diagonals flips only the turn: the two motors of a diagonal get the same forward and
                // strafe power and opposite turn power.
                c.frontLeftName.set("br");
                c.backLeftName.set("fr");
                c.frontRightName.set("bl");
                c.backRightName.set("fl");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);    // motor "br"
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);     // motor "fr"
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);   // motor "bl"
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);    // motor "fl"

                // Brake when the driver lets go of the sticks
                c.manualBrakeMode.set(true);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");

                // SWYFT linear odometry pods are not a built-in Pinpoint pod type.
                // SWYFT's value: 4096 PPR / (38 mm * pi) = 34.311 ticks per mm.
                c.encoderResolutionUnit.set(DistanceUnit.MM);
                c.ticksPerUnit.set(OptionalDouble.of(34.311));

                // Robot v9-solar: pod directions and offsets, in millimetres (goBILDA convention).
                // Check on the robot (README checklist) that the sign and directions are right.
                c.offsetUnits.set(DistanceUnit.MM);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                // REVERSED: Odometry Direction Check (Dec 2026): the robot slid left (away from the shooter) and y went down.
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                // Offsets from the Odometry Direction Check's half spin (Dec 2026). The CAD said 142.25 / 0,
                // but with those the centre seemed to move 16 in during a half spin on the spot.
                c.xPodOffset.set(-60.1);    // forward (X) pod: mm to the SIDE of centre, left = +
                c.yPodOffset.set(46.6);     // strafe (Y) pod: mm forward of centre, forward = +
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // TODO: replace with the Foresight AutoTune result.
                // These are the example numbers from the Pedro docs, not tuned for this robot.
                Controller primaryTranslationalForward = Controller.proportional(0.3);
                Controller secondaryTranslationalForward = Controller.proportional(0.1);
                Controller primaryTranslationalLateral = Controller.proportional(0.3);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
                c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
                c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));
                c.headingFeedback.set(Controller.proportional(5.258721785960744));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));
                c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));
                c.maxAchievableForwardVelocity.set(72.72923108818539);
                c.maxAchievableStrafeVelocity.set(52.34323936525474);
                c.naturalForwardDeceleration.set(85.01144677379789);
                c.naturalStrafeDeceleration.set(104.49787535782846);
            }
    );

    /** Builds the Follower from the three configs above. */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
