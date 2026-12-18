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

public class Constants {
    /**
     * Four goBILDA bare motors, each 20T -> 64T GT2 then 16T -> 56T HTD5 (11.2:1, ~536 rpm) to a 104 mm mecanum
     * wheel. The directions are a guess: replace this with the MecanumTuner output.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    /**
     * goBILDA 4-bar pods. Offsets from the CAD (2026-10-27), relative to the center of the four wheels: the forward
     * pod is 3.16 in. left of center, the strafe pod 3.13 in. behind it. Directions are a guess: replace this with
     * the PinpointTuner output.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.16);
        c.yPodOffset.set(-3.13);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.30555661928341454);
                Controller secondaryTranslationalForward = Controller.proportional(0.1128950062019844);
                Controller primaryTranslationalLateral = Controller.proportional(0.42770946350439965);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15802721815752716);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01759773276391592));
                c.brake.set(Controller.proportionalFeedforward(0.014958072849328532));

                c.headingFeedback.set(Controller.proportional(4.428924285052985));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03202331164561896, 0.006175732833979333));

                c.linearBrakeCoefficients.set(Matrix.diag(0.03771155307360848, 0.05082195782842475));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018087090512024008, 0.001300096378980068));

                c.maxAchievableForwardVelocity.set(75.52696669027048);
                c.maxAchievableStrafeVelocity.set(63.7438793435099);
                c.naturalForwardDeceleration.set(111.95248199583564);
                c.naturalStrafeDeceleration.set(142.62344322644535);
            }
    );

    public static Follower create(HardwareMap h) {
        // Keep the CorrectedLocalizer wrapper: it lets the turret camera fix odometry drift in the Pedro pose
        // (without it the camera correction is only used for aiming).
        // VoltageDrive: battery compensation, off (a plain pass-through) unless the modular auto turns it on
        // (AutoBlocks.DRIVE_BATTERY_BOOST): TeleOp and the non-modular auto drive exactly as Mecanum alone.
        com.qualcomm.robotcore.hardware.VoltageSensor battery = h.voltageSensor.iterator().hasNext()
                ? h.voltageSensor.iterator().next() : null;
        return new Follower(
                new CorrectedLocalizer(new PinpointLocalizer(h, localizerConfig)),
                new VoltageDrive(new Mecanum(h, drivetrainConfig),
                        () -> battery == null ? Double.NaN : battery.getVoltage()),
                new Foresight(foresightConfig)
        );
    }
}
