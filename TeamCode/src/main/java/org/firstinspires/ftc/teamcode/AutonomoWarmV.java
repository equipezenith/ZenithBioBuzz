package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutonomoVermelho", group = "Autonomous")
public class AutonomoWarmV extends LinearOpMode {

    private Follower follower;

    funcoes robo;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start1325 = poseFactory.of(61, 132, 270);
    private final Pose point1 = poseFactory.of(47.0732, 128.078, 90);
    private final Pose point1Control1 = poseFactory.of(61.7734, 103.6558, 0);
    private final Pose point2 = poseFactory.of(46.9921, 121.2256, 89.3222);
    private final Pose point3Start = poseFactory.of(46.9921, 121.2256, 280);
    private final Pose point3 = poseFactory.of(46.9644, 121.1561, 280);
    private final Pose point4Start = poseFactory.of(46.9644, 121.1561, 270);
    private final Pose point4 = poseFactory.of(9, 120.4283, 0);
    private final Pose point4Control1 = poseFactory.of(48.6031, 117.9417, 0);

    public Path path1() {
        return Paths.curve(start1325, point1Control1, point1).linear(start1325, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                autoShot().until(() -> getRuntime() >= 25),   // roda a ação; para sozinha aos 20 s
                instant(() -> robo.pararShooters()),
                instant(() -> robo.motor_in.setPower(0)),
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.VERMELHO);
        Scheduler.reset();
        follower = robo.follower();
        follower.setPose(start1325);
        follower.update();

        waitForStart();
        resetRuntime();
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


    private Command autoShot(){
        return  infinite(() -> {
            if (robo.tagVisivel(31)) {
                robo.shooters(false, true, telemetry);
                robo.motor_in.setPower(1);
            } else {
                robo.pararShooters();
                robo.motor_in.setPower(0);
            }
        });
    }
}
