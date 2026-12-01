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
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutonomoAzul", group = "Autonomous")
public class AutonomoWarmA extends LinearOpMode {

    private Follower follower;

    funcoes robo;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    ;
    private final Pose start1325 = poseFactory.of(61.5, 132.5, 270);
    private final Pose point1 = poseFactory.of(9, 122.5, 0);
    private final Pose point1Control1 = poseFactory.of(53.5, 117, 0);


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
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.AZUL);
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

    public Path path1() {
        return Paths.curve(start1325, point1Control1, point1).linear(start1325, point1);
    }

    private Command autoShot(){
        return  infinite(() -> {
            if (robo.tagVisivel(39)) {
                robo.shooters(false, true, telemetry);
                robo.intake(false, false);
            } else {
                robo.pararShooters();
                robo.motor_in.setPower(0);
            }
        });
    }
    private Command atirarPor(double segundos) {
        return lazy(() -> {
            double fim = getRuntime() + segundos;
            return autoShot().until(() -> getRuntime() >= fim);
        });
    }
}