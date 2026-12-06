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

@Autonomous(name = "Autonomo1VerEsperaCompleto", group = "Autonomous")
public class Autonomo1VermelhoCompleto extends LinearOpMode {

    // ===================== TEMPOS (CALIBRE NO ROBÔ) =====================
    private static final double TEMPO_TIRO = 6;          // tempo médio ATIRANDO (só conta com a tag visível)
    private static final double LIMITE_TIRO = 12;        // tempo máximo do tiro, contado a partir de ver a tag
    private static final double ESPERA_TAG_1 = 15;       // 1º tiro: sem ver a tag por esse tempo, faz os paths 4 e 5
    private static final double ESPERA_TAG_2 = 12;       // 2º tiro: sem ver a tag por esse tempo, estaciona
    private static final double ESPERA_TAG_3 = 5;        // tiro depois do path 4: sem ver a tag por esse tempo, faz o path 5
    private static final int TAG_ID = 32;
    private static final int TAG_ID_PATH4 = 35;          // tag do tiro entre os paths 4 e 5
    private static final double TOLERANCIA_TAG = 0.5;     // segue atirando se a tag sumir por menos que isso (s)
    private static final double ESVAZIAR_SEG = 1;         // no fim do tiro, liga tudo por esse tempo para esvaziar o robô

    // ===================== OBJETOS =====================
    private Follower follower;
    private funcoes robo;

    // Estado do tiro (o lazy zera a cada início de tiro)
    private double tempoAtirando = 0;
    private double ultimoT = 0;
    private double ultimaTag = -10;                        // última vez que viu a tag
    private double primeiraTag = -1;                      // quando viu a tag neste tiro (-1 = ainda não viu)
    private int piscadas = 0;                             // vezes que a tag sumiu durante o tiro
    private boolean intakeLiberado = false;               // vira true quando vê a tag pela primeira vez
    private boolean emTiro = false;
    private boolean rotinaTerminou = false;               // true no fim da rotina: desliga o intake
    private double fimEsvaziar = -1;                      // -1 = ainda não está esvaziando

    // ===================== POSES =====================
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(80, 9, 90);
    private final Pose path1 = poseFactory.of(95.1112, 18.0269, 270);
    private final Pose path1Control1 = poseFactory.of(96.3002, 45.5878, 0);
    private final Pose point2Start = poseFactory.of(95.1112, 18.0269, 270);
    private final Pose point2 = poseFactory.of(95.1909, 12, 270);
    private final Pose point3Start = poseFactory.of(95.1909, 12, 270);
    private final Pose point3 = poseFactory.of(95.1902, 15.3181, 270);
    private final Pose point4Start = poseFactory.of(95.1902, 15.3181, 270);
    private final Pose point4 = poseFactory.of(95.2252, 10.5309, 270);
    private final Pose point5 = poseFactory.of(95.2807, 20.4321, -90.3215);
    private final Pose point6 = poseFactory.of(100.908, 14.4931, 133.4564);
    private final Pose point7Start = poseFactory.of(100.908, 14.4931, 0);
    private final Pose point7 = poseFactory.of(132.0647, 25.3673, 0);
    private final Pose path8 = poseFactory.of(83.7104, 126.4028, -90);
    private final Pose path8Segment1Start = poseFactory.of(83.7104, 126.4028, 90);
    private final Pose path8Segment1End = poseFactory.of(83.7104, 126.4028, 90);
    private final Pose path8Segment2Start = poseFactory.of(83.7104, 126.4028, 90);
    private final Pose path8Segment2End = poseFactory.of(83.7104, 126.4028, 270);
    private final Pose path9Start = poseFactory.of(83.7104, 126.4028, 0);
    private final Pose path9 = poseFactory.of(131.2823, 23.9021, 0);
    private final Pose path9Control1 = poseFactory.of(141.5, 141.5, 0);
    private final Pose path9Control2 = poseFactory.of(77.9372, 6.7326, 0);

    // ===================== PATHS =====================

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(start, path8).heading(Interpolator.piecewise().until(0.6488, Interpolator.linear(path8Segment1Start, path8Segment1End)).until(1, Interpolator.linear(path8Segment2Start, path8Segment2End)));
    }

    public Path path9() {
        return Paths.curve(path9Start, path9Control1, path9Control2, path9).linear(path9Start, path9);
    }

    // ===================== ROTINA =====================
    public Command autoRoutine() {
        return sequential(
                instant(() -> robo.inFlower1.setPosition(0)),
                instant(() -> robo.inFlower2.setPosition(1)),
                // 1) Primeiro tiro: espera a tag e atira até acumular TEMPO_TIRO de tiro de verdade
                atirarAteTerminar(TAG_ID, TEMPO_TIRO, LIMITE_TIRO, ESPERA_TAG_1),
                pararTudo(),

                conditional(
                        () -> primeiraTag >= 0,
                        // viu a tag: coleta, volta, atira de novo e estaciona
                        sequential(
                                follow(follower, path1()),
                                follow(follower, path2()),
                                waitMs(1000),
                                follow(follower, path3()),
                                follow(follower, path4()),
                                waitMs(2000),
                                follow(follower, path5()),
                                follow(follower, path6()),
                                atirarAteTerminar(TAG_ID, TEMPO_TIRO, LIMITE_TIRO, ESPERA_TAG_2),
                                pararTudo(),
                                follow(follower, path7())
                        ),
                        // não viu a tag em ESPERA_TAG_1
                        sequential(
                                instant(() -> robo.inFlower1.setPosition(1)),
                                instant(() -> robo.inFlower2.setPosition(0)),
                                follow(follower, path8()),
                                atirarAteTerminar(TAG_ID_PATH4, TEMPO_TIRO, LIMITE_TIRO, ESPERA_TAG_3),
                                pararTudo(),
                                follow(follower, path9())
                        )
                )
                ,
                instant(() -> rotinaTerminou = true)
        );
    }


    private Command atirarAteTerminar(int tagId, double duracaoTiro, double limiteTiro, double esperaTag) {
        return lazy(() -> {
            tempoAtirando = 0;
            ultimoT = getRuntime();
            ultimaTag = -10;
            primeiraTag = -1;
            piscadas = 0;
            emTiro = true;
            fimEsvaziar = -1;
            double fimEspera = getRuntime() + esperaTag;

            return infinite(() -> {
                double agora = getRuntime();
                double dt = agora - ultimoT;
                ultimoT = agora;

                boolean vendo = robo.tagVisivel(tagId);
                if (vendo) {
                    if (primeiraTag < 0) primeiraTag = agora;
                    if (ultimaTag > 0 && ultimaTag < agora - dt - 1e-6) piscadas++;
                    ultimaTag = agora;
                    tempoAtirando += dt;
                }
                // último segundo do tiro (só se já viu a tag): esvazia, mesmo se a tag sumir
                boolean acabando = primeiraTag >= 0
                        && (tempoAtirando >= duracaoTiro - ESVAZIAR_SEG
                        || agora - primeiraTag >= limiteTiro - ESVAZIAR_SEG);
                if (fimEsvaziar < 0 && acabando) {
                    fimEsvaziar = agora + ESVAZIAR_SEG;
                }
                robo.esvaziar = fimEsvaziar > 0;

                if (robo.esvaziar || agora - ultimaTag < TOLERANCIA_TAG) {
                    robo.shooters(false, true, telemetry);
                } else {
                    robo.pararShooters();
                }
            }).until(() -> primeiraTag < 0
                    ? getRuntime() >= fimEspera
                    : fimEsvaziar > 0 && getRuntime() >= fimEsvaziar);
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
        follower = robo.follower();
        follower.setPose(start);        // pose real de largada do robô
        follower.update();

        waitForStart();
        resetRuntime();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // intake: liga ao ver a tag e fica ligado; durante o tiro, só com o shooter pronto
            if (robo.tagVisivel(TAG_ID, TAG_ID_PATH4)) intakeLiberado = true;
            boolean intakeLigado = (intakeLiberado || emTiro) && !rotinaTerminou;
            robo.motor_in.setPower(intakeLigado ? -1 : 0);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("modo", follower.mode());
            telemetry.addData("tempoAtirando (s)", tempoAtirando);
            telemetry.addData("Tag piscou", piscadas);
            telemetry.addData("Bateria V", hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.update();
        }

        robo.pararShooters();
        robo.motor_in.setPower(0);
    }
}
