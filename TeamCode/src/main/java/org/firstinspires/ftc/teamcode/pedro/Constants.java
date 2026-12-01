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
        c.xPodOffset.set(-6.8866591566190944);
        c.yPodOffset.set(0.5269709909994771);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5138282478312804);
                Controller secondaryTranslationalForward = Controller.proportional(0.18984580783001176);
                Controller primaryTranslationalLateral = Controller.proportional(1.8432140195934539);
                Controller secondaryTranslationalLateral = Controller.proportional(0.6810183286540982);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01371734891123736));
                c.brake.set(Controller.proportionalFeedforward(0.011659746574551755));

                c.headingFeedback.set(Controller.proportional(9.396951697333233));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05945774093309072, 0.009925981467013435));

                c.linearBrakeCoefficients.set(Matrix.diag(0.15647773549926514, 0.03263513321852044));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010435419828172777, 0.0030937632751868315));

                c.maxAchievableForwardVelocity.set(70.74702302345754);
                c.maxAchievableStrafeVelocity.set(51.28722567714213);
                c.naturalForwardDeceleration.set(41.541498883351835);
                c.naturalStrafeDeceleration.set(90.2050948875146);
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