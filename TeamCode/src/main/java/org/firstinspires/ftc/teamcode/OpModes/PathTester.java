package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.util.PathBuilder.buildPath;
import static dev.nextftc.bindings.Bindings.button;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;

import dev.nextftc.bindings.BindingManager;

@TeleOp
public class PathTester extends LinearOpMode {

    ArrayList<Path> paths = new ArrayList<>();
    PoseFactory factory = PoseFactory.degrees();

    Pose initial = factory.of(-24, -48, 90);
    AtomicReference<Pose> lastTarget = new AtomicReference<>(initial);
    AtomicInteger x = new AtomicInteger();
    AtomicInteger y = new AtomicInteger();

    @Override
    public void runOpMode() {
        Follower drivetrain = Constants.create(hardwareMap);
        drivetrain.setPose(initial);
        Scheduler.reset();

        button(() -> gamepad1.dpad_right)
                .whenBecomesTrue(() -> x.addAndGet(24));
        button(() -> gamepad1.dpad_left)
                .whenBecomesTrue(() -> x.addAndGet(-24));
        button(() -> gamepad1.dpad_up)
                .whenBecomesTrue(() -> y.addAndGet(24));
        button(() -> gamepad1.dpad_down)
                .whenBecomesTrue(() -> y.addAndGet(-24));
        button(() -> gamepad1.a).whenBecomesTrue(() -> {
            Pose target = factory.of(x.get(), y.get(), 90);
            Scheduler.schedule(follow(drivetrain, buildPath(lastTarget.get(), target)));
            lastTarget.set(target);
        });

        waitForStart();

        while (!isStopRequested() && opModeIsActive()) {
            BindingManager.update();
            drivetrain.update();
            Scheduler.execute();
            telemetry.addData("X Target", x.get());
            telemetry.addData("Y Target", y.get());
            telemetry.addData("X", drivetrain.pose().x());
            telemetry.addData("Y", drivetrain.pose().y());
            telemetry.addData("Heading", Math.toDegrees(drivetrain.pose().heading()));
            telemetry.update();
        }
    }
}
