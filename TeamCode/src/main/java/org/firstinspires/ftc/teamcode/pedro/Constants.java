package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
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
                c.strafePodX.set(-7.20);
                c.forwardTicksToInches.set(0.00201);
                c.strafeTicksToInches.set(0.00186);
                c.turnTicksToRadians.set(0.00209);
                c.leftEncoderDirection.set(Encoder.FORWARD);
                c.rightEncoderDirection.set(Encoder.FORWARD);
                c.strafeEncoderDirection.set(Encoder.REVERSE);
            }
    );
}