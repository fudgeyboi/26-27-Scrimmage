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

    @Override
    public void runOpMode() {

        // Create PIDs
        Controller pollenController = Controller.sum(Controller.proportionalFeedforward(0.00375), Controller.proportional(0.001).times(25));
        Controller nectarController = Controller.sum(Controller.proportionalFeedforward(0.005), Controller.proportional(0.0025).times(25));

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
                                            follow(drivetrain, buildAuto(index, initial)),
                                            deadline(
                                                    Commands.waitMs(10000),
                                                    injectNectar,
                                                    injectPollen
                                            ),
                                            instant(this::requestOpModeStop)
                                    )
                            )
                    );
                });
        button(() -> gamepad1.dpad_left).inLayer("select").whenBecomesTrue(() -> {
            if (index > 1) {
                index--;
            }
        });
        button(() -> gamepad1.dpad_right).inLayer("select").whenBecomesTrue(() -> {
            if (index < 3) {
                index++;
            }
        });

        while (opModeInInit()) {
            BindingManager.update();
        }

        while (!isStopRequested() && opModeIsActive()) {
            drivetrain.update();
            Scheduler.execute();
        }
        BindingManager.reset();
    }

    private Path buildAuto(int index, Pose initial) {
        return Paths.path(
                Paths.line(initial, new Pose(-14, -52, -90)),
Paths.line(-48, -52, -90),
Paths.line(-48, 16, -90)
        ).linear(initial.heading(), Math.toRadians(-90));
    }
}
