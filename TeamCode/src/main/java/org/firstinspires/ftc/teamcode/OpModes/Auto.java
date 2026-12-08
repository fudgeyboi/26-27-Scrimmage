package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static dev.nextftc.bindings.Bindings.button;

import dev.nextftc.bindings.BindingManager;

import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous
public class Auto extends LinearOpMode {
    PoseFactory factory = PoseFactory.degrees();
    int index = 1;
    int delay = 0;

    @Override
    public void runOpMode() {

        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Create PIDs
        Controller pollenController = Controller.sum(Controller.pid(0.025, 0, 0.0005), Controller.proportionalFeedforward(0.004));
        Controller nectarController = Controller.sum(Controller.pid(0.025, 0, 0.0005), Controller.proportionalFeedforward(0.004));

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

        BindingManager.setLayer("select");
        Follower drivetrain = Constants.create(hardwareMap);
        Scheduler.reset();

        button(() -> gamepad1.a).inLayer("select")
                .whenBecomesTrue(() -> {
                    BindingManager.setLayer("init");
                    final Pose initial = switch (index) {
                        case 1 -> factory.of(-64, -48, 180);
                        case 2 -> factory.of(-36, -64, -90);
                        case 3 -> factory.of(-12, -64, -90);
                        default -> throw new IllegalStateException("Unexpected value: " + index);
                    };
                    drivetrain.setPose(initial);
                    Scheduler.schedule(
                            parallel(
                                    spinLaunchers,
                                    sequential(
                                            Commands.waitMs(delay * 1000),
                                            follow(drivetrain,
                                                    Paths.path(
                                                            Paths.line(initial, factory.of(-14, -52, -90))
                                                    ).linear(initial.heading(), Math.toRadians(-90))
                                            ),
                                            deadline(
                                                    Commands.waitMs(5000),
                                                    injectNectar,
                                                    injectPollen
                                            ),
                                            follow(drivetrain, Paths.path(
                                                    Paths.line(factory.of(-14, -52, -90), factory.of(-40, -52, -90)),
                                                    Paths.curve(factory.of(-40, -52, -90), factory.of(-48, -52, -90), factory.of(-48, -44, -90)),
                                                    Paths.line(factory.of(-48, -44, -90), factory.of(-48, 0, -90)),
                                                    Paths.line(factory.of(-48, 0, -90), factory.of(-54, 16, -90))).constant(Math.toRadians(-90))),
                                            Commands.waitMs(250),
                                            instant(this::requestOpModeStop)
                                    )
                            )
                    );
                });
        button(() -> gamepad1.dpad_up).inLayer("select")
                .whenBecomesTrue(() -> delay += delay < 15 ? 1 : 0);
        button(() -> gamepad1.dpad_down).inLayer("select")
                .whenBecomesTrue(() -> delay -= delay > 0 ? 1 : 0);
        button(() -> gamepad1.dpad_left).inLayer("select")
                .whenBecomesTrue(() -> index -= index > 1 ? 1 : 0);
        button(() -> gamepad1.dpad_right).inLayer("select")
                .whenBecomesTrue(() -> index += index < 3 ? 1 : 0);

        while (opModeInInit()) {
            BindingManager.update();
            telemetry.addData("Index", index);
            telemetry.addData("Delay", delay);
            telemetry.update();
        }

        while (!isStopRequested() && opModeIsActive()) {
            drivetrain.update();
            Scheduler.execute();
        }
        BindingManager.reset();
    }
}
