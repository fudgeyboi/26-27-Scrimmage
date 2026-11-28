package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMULocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new ThreeWheelIMULocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, driveConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("FL");
                c.frontRightName.set("FR");
                c.backLeftName.set("RL");
                c.backRightName.set("RR");

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            });

    public static ThreeWheelIMUConfig localizerConfig = new ThreeWheelIMUConfig(
            c -> {
                c.leftEncoderName.set("FL");
                c.rightEncoderName.set("RR");
                c.strafeEncoderName.set("RL");
                c.imuName.set("imu");
                c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                        LogoFacingDirection.BACKWARD,
                        UsbFacingDirection.UP
                )));
                c.leftPodY.set(7.4);
                c.rightPodY.set(-8.00);
                c.strafePodX.set(-7.10);
                c.forwardTicksToInches.set(0.00213);
                c.strafeTicksToInches.set(0.00186);
                c.turnTicksToRadians.set(0.00209);
                c.leftEncoderDirection.set(Encoder.FORWARD);
                c.rightEncoderDirection.set(Encoder.FORWARD);
                c.strafeEncoderDirection.set(Encoder.REVERSE);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.107613379370053);
                Controller secondaryTranslationalForward = Controller.proportional(0.10887599291604034);
                Controller primaryTranslationalLateral = Controller.proportional(1.007494745237633);
                Controller secondaryTranslationalLateral = Controller.proportional(0.5005498827440741);

                //c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                //c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.strafeTranslational.set(primaryTranslationalLateral);
                c.forwardTranslational.set(primaryTranslationalForward);

                c.coast.set(Controller.proportionalFeedforward(0.017112075759908908));
                c.brake.set(Controller.proportionalFeedforward(0.014545264395922571));

                c.headingFeedback.set(Controller.piecewise(Controller.proportional(6)).put(0.18, Controller.proportional(10)));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.044126963097942014, 0.004642292765300954));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05751369774672129, 0.055864931790384986));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001267098010146178, 0.0013569125662637016));

                c.maxAchievableForwardVelocity.set(40.0);
                c.maxAchievableStrafeVelocity.set(25.0);
                c.naturalForwardDeceleration.set(36.31265498573714);
                c.naturalStrafeDeceleration.set(80.83433271749112);
            }
    );
}