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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "AutonomoVermelhoAtiraCompleto", group = "Autonomous")
public class Autonomo2VermelhoCompleto extends LinearOpMode {

    // ===================== TEMPOS (CALIBRE NO ROBÔ) =====================
    private static final double TEMPO_TIRO = 6;          // tempo médio ATIRANDO (só conta com a tag visível)
    private static final double LIMITE_TIRO = 12;        // trava: se a tag nunca aparecer, segue mesmo assim
    private static final long ESTABILIZAR_MS = 300;      // espera a câmera "assentar" antes de checar a tag
    private static final int TAG_ID = 35;
    private static final int TAG_ID_PATH5 = 32;          // tag do tiro depois do path 5
    private static final double TOLERANCIA_TAG = 0.5;     // segue atirando se a tag sumir por menos que isso (s)
    private static final double ESVAZIAR_SEG = 1;         // no fim do tiro, liga tudo por esse tempo para esvaziar o robô

    // ===================== OBJETOS =====================
    private Follower follower;
    private funcoes robo;

    // Estado do tiro (o lazy zera a cada início de tiro)
    private double tempoAtirando = 0;
    private double ultimoT = 0;
    private double ultimaTag = -10;                        // última vez que viu a tag
    private int piscadas = 0;                             // vezes que a tag sumiu durante o tiro
    private boolean intakeLiberado = false;               // vira true quando vê a tag pela primeira vez
    private boolean emTiro = false;
    private boolean rotinaTerminou = false;               // true no fim da rotina: desliga o intake
    private double fimEsvaziar = -1;                      // -1 = ainda não está esvaziando

    // ===================== POSES =====================
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start1325 = poseFactory.of(80.3767, 132, 90);
    private final Pose point1 = poseFactory.of(132.0941, 131.8117, 90);
    private final Pose point1Control1 = poseFactory.of(133.5469, 84.4635, 0);
    private final Pose point1Segment1Start = poseFactory.of(132.0941, 131.8117, 270);
    private final Pose point1Segment1End = poseFactory.of(132.0941, 131.8117, 90);
    private final Pose point1Segment2Start = poseFactory.of(132.0941, 131.8117, 90);
    private final Pose point1Segment2End = poseFactory.of(132.0941, 131.8117, 90);
    private final Pose point2Start = poseFactory.of(132.0941, 131.8117, 90);
    private final Pose point2 = poseFactory.of(80.3767, 132, 270);
    private final Pose point2Control1 = poseFactory.of(80.752, 105.2302, 0);

    private final Pose point4Start = poseFactory.of(80.3767, 132, 270);
    private final Pose point4 = poseFactory.of(127.84, 42.23, 270);
    private final Pose point4Control1 = poseFactory.of(124.2995, 82.8317, 0);
    private final Pose path5 = poseFactory.of(105.3285, 16.7403, 130);
    private final Pose path5Control1 = poseFactory.of(139.7156, 72.1233, 0);
    private final Pose path6 = poseFactory.of(127.84, 42.23, 270);



    // ===================== PATHS =====================
    public Path path1() {
        return Paths.curve(start1325, point1Control1, point1).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point1Segment1Start, point1Segment1End)).until(1, Interpolator.linear(point1Segment2Start, point1Segment2End)));
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(start1325, path5Control1, path5).linear(start1325, path5);
    }

    public Path path6() {
        return Paths.line(path5, path6).constant(path6);
    }

    // ===================== ROTINA =====================
    public Command autoRoutine() {
        return sequential(
                instant(() -> robo.inFlower1.setPosition(1)),
                instant(() -> robo.inFlower2.setPosition(0)),
                // 1) Primeiro tiro: espera a tag e atira até acumular TEMPO_TIRO de tiro de verdade
                atirarAteTerminar(TAG_ID, TEMPO_TIRO, LIMITE_TIRO),
                pararTudo(),

                // 2) Path 1
                follow(follower, path1()),
                waitMs(1000),

                // 3) Segue o path 2
                follow(follower, path2()),

                pararTudo(),

                // 5) Dá um instante para a câmera assentar e então confere a tag (decidido uma vez)
                waitMs(ESTABILIZAR_MS),
                conditional(
                        () -> robo.tagVisivel(TAG_ID),
                        // vê a tag: atira de novo
                        sequential(
                                atirarAteTerminar(TAG_ID, TEMPO_TIRO, LIMITE_TIRO),
                                pararTudo(),
                                follow(follower, path4())
                        ),
                        // não vê a tag: vai para a segunda posição, atira e estaciona
                        sequential(
                                follow(follower, path5()),
                                atirarAteTerminar(TAG_ID_PATH5, TEMPO_TIRO, LIMITE_TIRO),
                                pararTudo(),
                                follow(follower, path6())
                        )
                )
                ,
                // fim da rotina: desliga o intake
                instant(() -> rotinaTerminou = true)
        );
    }

    // ===================== TIRO =====================

    /**
     * Atira (esperando a tag) até acumular 'duracaoTiro' segundos de tiro de verdade.
     * O tempo só conta enquanto a tag está visível. 'limiteTotal' é uma trava,
     * contada desde o início do tiro, caso a tag nunca apareça.
     */
    private Command atirarAteTerminar(int tagId, double duracaoTiro, double limiteTotal) {
        return lazy(() -> {
            tempoAtirando = 0;
            ultimoT = getRuntime();
            ultimaTag = -10;
            piscadas = 0;
            emTiro = true;
            fimEsvaziar = -1;
            double fimMax = getRuntime() + limiteTotal;

            return infinite(() -> {
                double agora = getRuntime();
                double dt = agora - ultimoT;
                ultimoT = agora;

                boolean vendo = robo.tagVisivel(tagId);
                if (vendo) {
                    if (ultimaTag > 0 && ultimaTag < agora - dt - 1e-6) piscadas++;
                    ultimaTag = agora;
                    tempoAtirando += dt;
                }
                // último segundo do tiro (só se já viu a tag): esvazia, mesmo se a tag sumir
                boolean acabando = tempoAtirando >= duracaoTiro - ESVAZIAR_SEG || agora >= fimMax - ESVAZIAR_SEG;
                if (fimEsvaziar < 0 && acabando && ultimaTag > 0) {
                    fimEsvaziar = agora + ESVAZIAR_SEG;
                }
                robo.esvaziar = fimEsvaziar > 0;

                if (robo.esvaziar || agora - ultimaTag < TOLERANCIA_TAG) {
                    robo.shooters(false, true, telemetry);

                } else {
                    robo.pararShooters();
                }
            }).until(() -> fimEsvaziar > 0 ? getRuntime() >= fimEsvaziar : getRuntime() >= fimMax);
        });
    }

    private Command pararTudo() {
        return instant(() -> {
            robo.pararShooters();
            emTiro = false;
        });
    }

    // ===================== OPMODE =====================
    @Override
    public void runOpMode() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.AZUL);
        Scheduler.reset();
        follower = robo.follower();     // usa o follower do chassi (evita criar um segundo)
        follower.setPose(start1325);
        follower.update();

        waitForStart();
        resetRuntime();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // intake: liga ao ver a tag e fica ligado; durante o tiro, só com o shooter pronto
            if (robo.tagVisivel(TAG_ID, TAG_ID_PATH5)) intakeLiberado = true;
            boolean intakeLigado = (intakeLiberado || emTiro) && !rotinaTerminou;
            robo.motor_in.setPower(intakeLigado ? -1 : 0);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("modo", follower.mode());
            telemetry.addData("tempoAtirando (s)", tempoAtirando);
            telemetry.addData("Tag piscou", piscadas);
            telemetry.addData("Bateria V", hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.addData("Shooter:", robo.shooterPPronto);
            telemetry.update();
        }

        robo.pararShooters();
        robo.motor_in.setPower(0);
    }
}
