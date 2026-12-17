package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "PracticeAuto", group = "Autonomous")
public class PracticeAuto extends LinearOpMode {

    private Follower follower;

    ElapsedTime delay = new ElapsedTime();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, -90);
    private final Pose point1 = poseFactory.of(56.0547, 7.6429, -90);
    private final Pose path1 = poseFactory.of(56, 13.4202, -90);
    private final Pose point3Start = poseFactory.of(56, 13.4202, -90);
    private final Pose point3 = poseFactory.of(7.6311, 8.1889, 180);
    private final Pose point4Start = poseFactory.of(7.6311, 8.1889, 180);
    private final Pose point4 = poseFactory.of(47.1478, 123.5282, 105);
    private final Pose point4Control1 = poseFactory.of(22.9422, 83.3708, 0);
    private final Pose point5Start = poseFactory.of(47.1478, 123.5282, 105);
    private final Pose point5 = poseFactory.of(47.2556, 123.1542, 90);
    private final Pose point6 = poseFactory.of(46.6673, 127.4683, 90);
    private final Pose point7Start = poseFactory.of(46.6673, 127.4683, 90);
    private final Pose point7 = poseFactory.of(46.7279, 123.3115, 105);
    private final Pose point8Start = poseFactory.of(46.7279, 123.3115, 105);
    private final Pose point8 = poseFactory.of(20.4534, 46.0746, 180);
    private final Pose point8Control1 = poseFactory.of(9.0256, 78.2259, 0);
    private final Pose point9 = poseFactory.of(13.0881, 46.4174, 180);
    private final Pose point10Start = poseFactory.of(13.0881, 46.4174, 180);
    private final Pose point10 = poseFactory.of(18.7246, 11.5094, -140);
    private final Pose point11 = poseFactory.of(11.7634, 90.8744, -140);
    private final Pose point11Control1 = poseFactory.of(43.2822, 43.5991, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),   waitMs(3000),
                follow(follower, path1_2()),
                follow(follower, path3()),   waitMs(500),
                follow(follower, path4()),   waitMs(3000),
                follow(follower, path5()),
                follow(follower, path6()),   waitMs(1250),
                follow(follower, path7()),   waitMs(3000),
                follow(follower, path8()),
                follow(follower, path9()),   waitMs(1250),
                follow(follower, path10()),  waitMs(3000),
                follow(follower, path11())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path1_2() {
        return Paths.line(point1, path1).constant(path1);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.curve(point10, point11Control1, point11).constant(point11);
    }
}