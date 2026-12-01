package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Autonomo1Azul", group = "Autonomous")
public class Autonomo1A extends LinearOpMode {

    // ===================== TEMPOS (CALIBRE NO ROBÔ) =====================
    private static final double TEMPO_TIRO = 6;          // tempo médio ATIRANDO (só conta com a tag visível)
    private static final double LIMITE_TIRO = 12;        // trava: se a tag nunca aparecer, segue mesmo assim
    private static final int TAG_ID = 39;

    // ===================== OBJETOS =====================
    private Follower follower;
    private funcoes robo;

    // Estado do tiro (o lazy zera a cada início de tiro)
    private double tempoAtirando = 0;
    private double ultimoT = 0;

    // ===================== POSES =====================
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(80, 9, 90);
    private final Pose path1 = poseFactory.of(94.9229, 13.1465, 270);
    private final Pose path1Control1 = poseFactory.of(97.2419, 51.9914, 0);
    private final Pose point2Start = poseFactory.of(94.9229, 13.1465, 270);
    private final Pose point2 = poseFactory.of(80, 9, 90);
    private final Pose point2Control1 = poseFactory.of(96.8648, 52.3097, 0);
    private final Pose point3Start = poseFactory.of(80, 9, 90);
    private final Pose point3 = poseFactory.of(131.2823, 23.9021, 0);
    private final Pose point3Control1 = poseFactory.of(84.2571, 36.1885, 0);

    // ===================== PATHS =====================
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    // ===================== ROTINA =====================
    public Command autoRoutine() {
        return sequential(
                instant(() -> robo.inFlower.setPosition(1)),
                // 1) Primeiro tiro: espera a tag e atira até acumular TEMPO_TIRO de tiro de verdade
                atirarAteTerminar(TEMPO_TIRO, LIMITE_TIRO),
                pararTudo(),

                // 2) Path 1, já com o intake ligado
                parallel(
                        follow(follower, path1()),
                        instant(() -> robo.motor_in.setPower(-1))
                ),

                // 3) Fica parado mais 3 s com o intake ligado
                waitMs(3000),
                instant(() -> robo.motor_in.setPower(0)),

                // 4) Path 2: volta para a posição de tiro
                follow(follower, path2()),

                // 5) Segundo tiro
                atirarAteTerminar(TEMPO_TIRO, LIMITE_TIRO),
                pararTudo(),

                // 6) Park
                follow(follower, path3())
        );
    }


    private Command atirarAteTerminar(double duracaoTiro, double limiteTotal) {
        return lazy(() -> {
            tempoAtirando = 0;
            ultimoT = getRuntime();
            double fimMax = getRuntime() + limiteTotal;

            return infinite(() -> {
                double agora = getRuntime();
                double dt = agora - ultimoT;
                ultimoT = agora;

                if (robo.tagVisivel(TAG_ID)) {
                    tempoAtirando += dt;
                    robo.shooters(false, true, telemetry);
                    robo.motor_in.setPower(-1);
                } else {
                    robo.pararShooters();
                    robo.motor_in.setPower(0);
                }
            }).until(() -> tempoAtirando >= duracaoTiro || getRuntime() >= fimMax);
        });
    }

    private Command pararTudo() {
        return instant(() -> {
            robo.pararShooters();
            robo.motor_in.setPower(0);
        });
    }

    // ===================== OPMODE =====================
    @Override
    public void runOpMode() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.AZUL);
        Scheduler.reset();
        follower = robo.follower();
        follower.setPose(start);        // pose real de largada do robô
        follower.update();

        waitForStart();
        resetRuntime();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("modo", follower.mode());
            telemetry.addData("tempoAtirando (s)", tempoAtirando);
            telemetry.update();
        }

        robo.pararShooters();
        robo.motor_in.setPower(0);
    }
}