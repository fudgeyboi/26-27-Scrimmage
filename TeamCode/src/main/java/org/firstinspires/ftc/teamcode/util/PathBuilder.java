package org.firstinspires.ftc.teamcode.util;

import static java.lang.Math.signum;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathBuilder {

    public static Path buildPath(Pose start, Pose target) {
        double poseDeltaX = target.x() - start.x();
        double poseDeltaY = target.y() - start.y();

        double xSign = signum(poseDeltaX);
        double ySign = signum(poseDeltaY);

        if (Math.abs(poseDeltaX) < 12 || Math.abs(poseDeltaY) < 12) {
            return Paths.path(Paths.line(start, target))
                    .linear(start, target);
        }

        Path path1 = Paths.path(
                Paths.line(start, new Pose(target.x() - 16 * xSign, start.y())),
                Paths.curve(new Pose(target.x() - 16 * xSign, start.y()), new Pose(target.x(), start.y()), new Pose(target.x(), start.y() + 16 * ySign)),
                Paths.line(new Pose(target.x(), start.y() + 16 * ySign), target)
        ).linear(start, target);

        Path path2 = Paths.path(
                Paths.line(start, new Pose(start.x(), target.y() - 16 * ySign)),
                Paths.curve(new Pose(start.x(), target.y() - 16 * ySign), new Pose(start.x(), target.y()), new Pose(start.x() + 16 * xSign, target.y())),
                Paths.line(new Pose(start.x() + 16 * xSign, target.y()), target)
        ).linear(start, target);

        return ((start.x() > -36 && start.x() < -12) || (start.x() > 12 && start.x() < 36)) ? path1 : path2;
    }
}
