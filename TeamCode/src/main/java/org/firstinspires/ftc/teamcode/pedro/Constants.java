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
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("motorde");   // nomes da SUA configuração
                c.backLeftName.set("motorte");
                c.frontRightName.set("motordd");
                c.backRightName.set("motortd");

                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

                c.manualBrakeMode.set(true);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pod_odometria");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.700662327563669);
        c.yPodOffset.set(0.7839231415996402);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5668191516701976);
                Controller secondaryTranslationalForward = Controller.proportional(0.20942453085546325);
                Controller primaryTranslationalLateral = Controller.proportional(1.4080561107199685);
                Controller secondaryTranslationalLateral = Controller.proportional(0.5202391089588198);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013169160113173633));
                c.brake.set(Controller.proportionalFeedforward(0.011193786096197587));

                c.headingFeedback.set(Controller.proportional(9.477290507350682));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.09610681380803886, 0.005397004473602124));

                c.linearBrakeCoefficients.set(Matrix.diag(0.16113810832903208, 0.10830021342844882));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016485316997964074, 0.0013302567338850486));

                c.maxAchievableForwardVelocity.set(69.0300582412871);
                c.maxAchievableStrafeVelocity.set(45.57832939449066);
                c.naturalForwardDeceleration.set(32.75162341529877);
                c.naturalStrafeDeceleration.set(73.51801357340199);
            }
    );



    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}