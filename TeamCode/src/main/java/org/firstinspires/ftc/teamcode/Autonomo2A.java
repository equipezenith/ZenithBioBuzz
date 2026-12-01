package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.ams.AMSColorSensor;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Autonomo2Azul", group = "Autonomous")
public class Autonomo2A extends LinearOpMode {

    // ===================== TEMPOS (CALIBRE NO ROBÔ) =====================
    private static final double TEMPO_TIRO = 6;          // tempo médio ATIRANDO (só conta com a tag visível)
    private static final double LIMITE_TIRO = 12;        // trava: se a tag nunca aparecer, segue mesmo assim
    private static final long ESTABILIZAR_MS = 300;      // espera a câmera "assentar" antes de checar a tag
    private static final int TAG_ID = 43;

    // ===================== OBJETOS =====================
    private Follower follower;
    private funcoes robo;

    // Estado do tiro (o lazy zera a cada início de tiro)
    private double tempoAtirando = 0;
    private double ultimoT = 0;

    // ===================== POSES =====================
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(80.566, 132.2056, 270);
    private final Pose path1 = poseFactory.of(111.4208, 132, 0);
    private final Pose path1Control1 = poseFactory.of(104.6491, 115.4019, 0);
    private final Pose point2Start = poseFactory.of(111.4208, 132, 0);
    private final Pose point2 = poseFactory.of(132, 132.2839, 0);
    private final Pose point3Start = poseFactory.of(132, 132.2839, 0);
    private final Pose point3 = poseFactory.of(80.6, 132.2, 270);
    private final Pose point3Control1 = poseFactory.of(107.3042, 107.0507, 0);
    private final Pose point4Start = poseFactory.of(80.6, 132.2, 270);
    private final Pose point4 = poseFactory.of(127.8389, 42.2319, 270);
    private final Pose point4Control1 = poseFactory.of(124.2995, 82.8317, 0);



    // ===================== PATHS =====================
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    // ===================== ROTINA =====================
    public Command autoRoutine() {
        return sequential(
                instant(() -> robo.inFlower.setPosition(0)),
                // 1) Primeiro tiro: espera a tag e atira até acumular TEMPO_TIRO de tiro de verdade
                atirarAteTerminar(TEMPO_TIRO, LIMITE_TIRO),
                pararTudo(),

                // 2) Path 1
                follow(follower, path1()),

                // 3) Liga o intake e segue o path 2
                instant(() -> robo.motor_in.setPower(-1)),
                follow(follower, path2()),
                waitMs(1000),


                // 4) Path 3 (volta para a posição de tiro, intake ainda ligado)
                follow(follower, path3()),
                pararTudo(),

                // 5) Dá um instante para a câmera assentar e então confere a tag (decidido uma vez)
                waitMs(ESTABILIZAR_MS),
                conditional(
                        () -> robo.tagVisivel(TAG_ID),
                        // vê a tag: atira de novo
                        sequential(
                                atirarAteTerminar(TEMPO_TIRO, LIMITE_TIRO),
                                pararTudo()
                        ),
                        instant(() -> {})
                ),
                follow(follower, path4())
        );
    }

    // ===================== TIRO =====================

    /**
     * Atira (esperando a tag) até acumular 'duracaoTiro' segundos de tiro de verdade.
     * O tempo só conta enquanto a tag está visível. 'limiteTotal' é uma trava,
     * contada desde o início do tiro, caso a tag nunca apareça.
     */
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
        follower = robo.follower();     // usa o follower do chassi (evita criar um segundo)
        follower.setPose(start);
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
            telemetry.addData("Shooter:", robo.shooterPPronto);
            telemetry.update();
        }

        robo.pararShooters();
        robo.motor_in.setPower(0);
    }
}