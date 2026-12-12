package org.firstinspires.ftc.teamcode.OpModes;

import static dev.nextftc.bindings.Bindings.button;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

import dev.nextftc.bindings.BindingManager;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
public class TeleOp extends LinearOpMode {
    
    final Pose shootLeft = new Pose(-14, -52, -90);
    final Pose shootRight = new Pose(-14, 52, 90);

    @Override
    public void runOpMode() throws InterruptedException {

        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        TelemetryManager grapher = PanelsTelemetry.INSTANCE.getTelemetry();


        double voltage = 0;

        // Create the drivetrain
        Follower drivetrain = Constants.create(hardwareMap);
        Scheduler.reset();

        // Create PIDs
        //Controller pollenController = Controller.sum(Controller.proportionalFeedforward(0.005), Controller.proportional(0.001).times(25));
        //Controller nectarController = Controller.sum(Controller.proportionalFeedforward(0.005), Controller.proportional(0.0025).times(25));

        //Controller pollenController = Controller.sum(Controller.pid(0.03, 0, 0.0005), Controller.proportionalFeedforward(0.004));
        //Controller nectarController = Controller.sum(Controller.pid(0.03, 0, 0.0005), Controller.proportionalFeedforward(0.004));

        Controller pollenController = Controller.sum(
                Controller.pid(0.03, 0, 0.0005),
                Controller.staticFeedforward(0.0006),
                Controller.proportionalFeedforward(0.00325));

        Controller nectarController = Controller.sum(
                Controller.pid(0.03, 0, 0.0005), // TODO: Tune this last, according to procedure below
                Controller.staticFeedforward(0.0005), // TODO: Tune this first, until the motor barely moves
                Controller.proportionalFeedforward(0.00325)); // TODO: Tune this second, to where the motor is within 5% of target

        /*
        TODO: Controller Tuning
        Increase kS until the motor barely moves
        Then increase kV until the motor is within 5% of target
        Last, tune PID according to below procedure:
        Increase kP until speed oscillates, then add in kD to stabilize it
        */
        
        // Get actuators
        CRServo pollenInjector1 = hardwareMap.get(CRServo.class, "P1");
        CRServo pollenInjector2 = hardwareMap.get(CRServo.class, "P2");
        CRServo nectarInjector = hardwareMap.get(CRServo.class, "N1");
        Servo linearServo = hardwareMap.get(Servo.class, "LS");

        DcMotorEx pollenShooter = hardwareMap.get(DcMotorEx.class, "PM");
        DcMotorEx nectarShooter = hardwareMap.get(DcMotorEx.class, "NM");
        DcMotor intake = hardwareMap.get(DcMotor.class, "IM");

        pollenInjector1.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenInjector2.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarInjector.setDirection(DcMotorSimple.Direction.FORWARD);

        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        Command runIntake = Command.build()
                .setStart(() -> {
                    intake.setPower(1);
                })
                .setEnd(endCondition -> {
                    intake.setPower(0);
                })
                .setDone(() -> true)
                .requiring(intake);

        Command spinLaunchers = Command.build()
                .setExecute(() -> {
                    nectarShooter.setPower(nectarController.calculate(285, 285 - nectarShooter.getVelocity(AngleUnit.DEGREES)));
                    pollenShooter.setPower(pollenController.calculate(265, 265 - pollenShooter.getVelocity(AngleUnit.DEGREES)));
                })
                .setEnd(endCondition -> {
                    nectarShooter.setPower(0);
                    pollenShooter.setPower(0);
                    pollenController.reset();
                    nectarController.reset();
                })
                .requiring(List.of(pollenShooter, nectarShooter, pollenController, nectarController));

        Command injectPollen = Command.build()
                .setStart(() -> {
                    pollenInjector1.setPower(0.25);
                    pollenInjector2.setPower(0.25);
                })
                .setEnd(endCondition -> {
                    pollenInjector1.setPower(0);
                    pollenInjector2.setPower(0);
                })
                .requiring(List.of(pollenInjector1, pollenInjector2));

        Command injectNectar = Command.build()
                .setStart(() -> {
                    nectarInjector.setPower(0.25);
                })
                .setEnd(endCondition -> {
                    nectarInjector.setPower(0);
                })
                .requiring(List.of(nectarInjector));

        // Map driver 2's actuators
        button(() -> gamepad2.left_bumper).whenBecomesTrue(() -> {
            pollenInjector1.setPower(0.25);
            pollenInjector2.setPower(0.25);
        }).whenBecomesFalse(() -> {
            pollenInjector1.setPower(0);
            pollenInjector2.setPower(0);
        });


        button(() -> gamepad2.right_bumper).whenBecomesTrue(() -> {
            nectarInjector.setPower(0.25);
        }).whenBecomesFalse(() -> {
            nectarInjector.setPower(0);
        });

        button(() -> gamepad2.dpad_up).whenTrue(() -> {
            nectarShooter.setPower(nectarController.calculate(285, 285 - nectarShooter.getVelocity(AngleUnit.DEGREES)));
            pollenShooter.setPower(pollenController.calculate(270, 270 - pollenShooter.getVelocity(AngleUnit.DEGREES)));
        }).whenBecomesFalse(() -> {
            nectarShooter.setPower(0);
            pollenShooter.setPower(0);
            pollenController.reset();
            nectarController.reset();
        });

        button(() -> gamepad1.right_bumper)
                .whenBecomesTrue(() -> {
                    drivetrain.setPose(new Pose(0, 0, 0));
                    drivetrain.manual(0, 0, 0);
                });

        button(() -> gamepad1.y)
                .whenBecomesTrue(() -> linearServo.setPosition(1))
                .whenBecomesFalse(() -> linearServo.setPosition(0));
        // Init limbo
        waitForStart();

        // Main loop
        while (opModeIsActive() && !isStopRequested()) {

            // Update external tools
            drivetrain.update();
            Scheduler.execute();
            BindingManager.update();

            // Calculate drive powers
            DrivePowers powers = ManualDrive.fieldCentric(
                    Math.pow(gamepad1.left_stick_y, 3),
                    Math.pow(gamepad1.left_stick_x, 3),
                    -Math.pow(gamepad1.right_stick_x, 3),
                    drivetrain.pose().heading()
            );

            // Set motor powers
            ManualDrive.driveOrHold(drivetrain, powers);
            //drivetrain.manual(powers);

            // Intake motors
            intake.setPower(gamepad2.right_trigger - gamepad2.left_trigger);

            // Telemetry block
            telemetry.addData("Pollen shooter velocity", pollenShooter.getVelocity(AngleUnit.DEGREES));
            telemetry.addData("Nectar shooter velocity", nectarShooter.getVelocity(AngleUnit.DEGREES));
            telemetry.update();

            // E-Stop
            if (gamepad1.back || gamepad2.back) {
                requestOpModeStop();
            }
        }

        // Reset binding manager
        BindingManager.reset();
    }
}
