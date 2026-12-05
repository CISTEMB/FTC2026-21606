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
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.475393190158634);
        c.yPodOffset.set(3.942895423708938);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("front-left");
                c.frontRightName.set("front-right");
                c.backLeftName.set("back-left");
                c.backRightName.set("back-right");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.manualBrakeMode.set(true);
            }
    );
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4544188765904683);
                Controller secondaryTranslationalForward = Controller.proportional(0.16789563260416768);
                Controller primaryTranslationalLateral = Controller.proportional(0.7277179860289608);
                Controller secondaryTranslationalLateral = Controller.proportional(0.26887235085499095);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013426561127155465));
                c.brake.set(Controller.proportionalFeedforward(0.011412576958082146));

                c.headingFeedback.set(Controller.proportional(6.729989381605472));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05589636684842697, 0.007725685917179833));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05096935385264514, 0.05447480875288794));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0029116679497724132, 0.0017931200725953887));

                c.maxAchievableForwardVelocity.set(63.17844750644652);
                c.maxAchievableStrafeVelocity.set(49.041125043561486);
                c.naturalForwardDeceleration.set(50.13700942508332);
                c.naturalStrafeDeceleration.set(81.41873489565452);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
             );
    }
}