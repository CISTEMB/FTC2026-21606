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
        c.xPodOffset.set(3.536018515759566);
        c.yPodOffset.set(3.627909022053396);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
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
                Controller primaryTranslationalForward = Controller.proportional(0.48199004619041824);
                Controller secondaryTranslationalForward = Controller.proportional(0.1780824430561292);
                Controller primaryTranslationalLateral = Controller.proportional(0.755116881104984);
                Controller secondaryTranslationalLateral = Controller.proportional(0.27899551047362164);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013494282085702218));
                c.brake.set(Controller.proportionalFeedforward(0.011470139772846884));

                c.headingFeedback.set(Controller.proportional(6.745865699066156));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06143941890376817, 0.006000512569154824));

                c.linearBrakeCoefficients.set(Matrix.diag(0.26067954556772377, 0.04958512894263338));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-0.002805150256575123, 0.002177624264457935));

                c.maxAchievableForwardVelocity.set(71.73779835352576);
                c.maxAchievableStrafeVelocity.set(53.032462864521634);
                c.naturalForwardDeceleration.set(40.734367003325914);
                c.naturalStrafeDeceleration.set(70.90936951335604);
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