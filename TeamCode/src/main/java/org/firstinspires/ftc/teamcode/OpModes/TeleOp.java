package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static dev.nextftc.bindings.Bindings.button;

import com.pedropathing.api.Paths;
import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PiecewiseController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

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

        // Create the drivetrain
        Follower drivetrain = Constants.create(hardwareMap);
        Scheduler.reset();

        // Create PIDs
        Controller pollenController = Controller.sum(Controller.proportionalFeedforward(0.005), Controller.proportional(0.001).times(25));
        Controller nectarController = Controller.sum(Controller.proportionalFeedforward(0.005), Controller.proportional(0.0025).times(25));

//Controller pollenController = Controller.sum(Controller.pid(a, 0, b), Controller.proportionalFeedforward(0.005));

//Controller nectarController = Controller.sum((Controller.pid(c, 0, d), Controller.proportionalFeedforward(0.005));

// TODO: Tune feed forward, then P, then D

        // Get actuators
        CRServo pollenInjector1 = hardwareMap.get(CRServo.class, "P1");
        CRServo pollenInjector2 = hardwareMap.get(CRServo.class, "P2");
        CRServo nectarInjector = hardwareMap.get(CRServo.class, "N1");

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
            pollenShooter.setPower(pollenController.calculate(265, 265 - pollenShooter.getVelocity(AngleUnit.DEGREES)));
        }).whenBecomesFalse(() -> {
            nectarShooter.setPower(0);
            pollenShooter.setPower(0);
            pollenController.reset();
            nectarController.reset();
        });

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
                    gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    drivetrain.pose().heading()
            );

            // Set motor powers
            ManualDrive.driveOrHold(drivetrain, powers);
            //drivetrain.manual(powers);

            // Intake motors
            intake.setPower(gamepad2.right_trigger - gamepad2.left_trigger);

            // Telemetry block
            telemetry.addData("Pollen shooter velocity", pollenShooter.getVelocity(AngleUnit.DEGREES));
            telemetry.addData("Pollen shooter power", pollenShooter.getPower());
            telemetry.addData("Nectar shooter velocity", nectarShooter.getVelocity(AngleUnit.DEGREES));
            telemetry.addData("Nectar shooter power", nectarShooter.getPower());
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
