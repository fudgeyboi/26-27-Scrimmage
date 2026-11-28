package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous
public class pullRawEncoders extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx encoder = hardwareMap.get(DcMotorEx.class, "RL");

        waitForStart();

        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        while (!isStopRequested() && opModeIsActive()) {
            telemetry.addData("ticks", encoder.getCurrentPosition());
            telemetry.update();
        }


    }
}
