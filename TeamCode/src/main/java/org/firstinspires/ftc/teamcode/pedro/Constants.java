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
    public static Follower create(HardwareMap h) {
        Follower follower = new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );

        // The SDK default (LOCAL_TEST) throws out any position jump over 5000 mm (~197 in) and
        // keeps the old value forever, so a far setPose never sticks. CRC needs firmware v3+.
        GoBildaPinpointDriver pinpoint = h.get(GoBildaPinpointDriver.class, localizerConfig.name.get());
        if (pinpoint.getDeviceVersion() >= 3) {
            pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
        }

        return follower;
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.9626);
        c.yPodOffset.set(3.09055);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.28558392657203563);
                Controller secondaryTranslationalForward = Controller.proportional(0.10551562992530805);
                Controller primaryTranslationalLateral = Controller.proportional(0.3934986844710949);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1453872494335726);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012465694879508741));
                c.brake.set(Controller.proportionalFeedforward(0.010595840647582429));

                c.headingFeedback.set(Controller.proportional(3.9479685683632697));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06215893357043254, 0.0038911422695723655));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12139941047080292, 0.0682558143918505));
                c.quadraticBrakeCoefficients.set(Matrix.diag(6.190375764351669E-4, 0.001603177812418759));

                c.maxAchievableForwardVelocity.set(81.63711273024202);
                c.maxAchievableStrafeVelocity.set(66.78229337102991);
                c.naturalForwardDeceleration.set(30.0305119342623);
                c.naturalStrafeDeceleration.set(61.320019605202184);
            }
    );
//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.26058146874246385);
//                Controller secondaryTranslationalForward = Controller.proportional(0.09627788983525867);
//                Controller primaryTranslationalLateral = Controller.proportional(0.3665764624080778);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.1354402077563102);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.012601705718475143));
//                c.brake.set(Controller.proportionalFeedforward(0.010711449860703872));
//
//                c.headingFeedback.set(Controller.proportional(3.5584885702466775));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05294340382183972, 0.0032578049450192733));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.10183905826244738, 0.13704432132210725));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.00102265656932943, 3.9544741191127033E-4));
//
//                c.maxAchievableForwardVelocity.set(75.51211447762113);
//                c.maxAchievableStrafeVelocity.set(63.466523588751215);
//                c.naturalForwardDeceleration.set(34.814384624734174);
//                c.naturalStrafeDeceleration.set(64.51469625605137);
//            }
//    );
}