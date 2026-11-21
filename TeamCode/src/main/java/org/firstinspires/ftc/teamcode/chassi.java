package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Arrays;

public class chassi {

    // ===================== manche =====================
    public static double ZONA_MORTA = 0.05;
    public static double STICK_CANCEL = 0.15;

    // ===================== Limelight =====================
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_AZUL = 0;      // pipeline com as tags do azul
    public static int PIPELINE_VERMELHO = 1;  // pipeline com as tags do vermelho
    public static int POLL_RATE_HZ = 100;
    public static double CAMERA_HEIGHT_MM = 262.88; // altura da lente no chão
    public static double CAMERA_ANGLE_DEG = 49;     // + = inclinada para cima
    public static double TAG_HEIGHT_MM = 1261;      // altura do centro da tag
    private static final double MM_TO_IN = 1.0 / 25.4;

    // ===================== resets =====================
    public static double RESET_BL_X = 9, RESET_BL_Y = 9, RESET_BL_HEADING_DEG = 90;
    public static double RESET_TL_X = 9, RESET_TL_Y = 135, RESET_TL_HEADING_DEG = 90;

    // ===================== alinhamento =====================
    public static double DESIRED_RANGE_IN = 30;    // distância horizontal até a tag (polegadas). MEÇA.
    public static double RANGE_TOLERANCE_IN = 1.0;
    public static double kRange = 0.03;
    public static double MAX_DRIVE = 0.4;

    public static double GOAL_X = 0;               // tx desejado (graus)
    public static double ANGLE_TOLERANCE = 0.5;
    public static double kP = 0.002;
    public static double kD = 0.0001;
    public static double MAX_ROTATE = 0.4;
    public static double CAMERA_TURN_SIGN = 1;     // -1 se girar para o lado errado
    public static double kHeadingP = 0.015;        // fallback pela odometria
    public static double ALIGN_TIMEOUT_S = 5;

    // ===================== aliança =====================
    // A posição em relação ao próprio hive é a mesma para os dois times (arco e alinhamento não mudam).
    // O que muda é a pipeline da Limelight, a tabela de tags e os resets, que são absolutos e espelhados em X.
    public static final double CAMPO = 144;

    public enum Alianca { AZUL, VERMELHO }

    // ===================== tags das faces do hive =====================
    // Arco de cima (superior) e de baixo (inferior) de cada aliança
    private static final int[] TAGS_AZUL_SUPERIOR = {38, 39, 40, 41};
    private static final int[] TAGS_AZUL_INFERIOR = {42, 43, 44, 45};
    private static final int[] TAGS_VERMELHO_SUPERIOR = {30, 31, 32, 33};
    private static final int[] TAGS_VERMELHO_INFERIOR = {34, 35, 36, 37};

    private enum Estado { MANUAL, INDO_ARCO, ALINHANDO }

    private final Follower follower;
    private final Limelight3A limelight;
    private final Alianca alianca;
    private final ElapsedTime tempo = new ElapsedTime();

    private Estado estado = Estado.MANUAL;
    private boolean superiorAlvo = false;
    private int[] tagsAlinhamento;
    private String faceEscolhida = "inferior";
    private String ultimoReset = "nenhum";
    private boolean cancelado = false;
    private LLResultTypes.FiducialResult tagVista = null;

    private boolean aPrev, upPrev, downPrev, leftPrev, rightPrev;
    private double lastError = 0;
    private double lastTime = 0;
    private double alignStart = 0;
    private boolean hasLastError = false;

    /** Padrão: aliança azul. */
    public chassi(HardwareMap hardwareMap, Pose poseInicial) {
        this(hardwareMap, poseInicial, Alianca.AZUL);
    }

    /**
     * @param poseInicial pose de partida já no campo da aliança escolhida
     * @param alianca     AZUL ou VERMELHO (muda hive, arcos, tags e resets)
     */
    public chassi(HardwareMap hardwareMap, Pose poseInicial, Alianca alianca) {
        this.alianca = alianca;
        follower = Constants.create(hardwareMap);
        follower.setPose(poseInicial);

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(alianca == Alianca.VERMELHO ? PIPELINE_VERMELHO : PIPELINE_AZUL);
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.start(); // sem start() os resultados nunca são válidos

        tagsAlinhamento = tagsDaFace(false);
        follower.update();
    }

    /** Chamar em TODO loop do OpMode. Faz tudo: entradas, sequência automática e drive. */
    public void Movimentacao(Gamepad gp) {
        follower.update();
        Pose pose = follower.pose();
        tagVista = melhorFiducial(tagsAlinhamento);

        // 1) Manche cancela o automático
        boolean frenteTrasMov = Math.abs(gp.left_stick_y) > STICK_CANCEL;
        boolean lateralMov = Math.abs(gp.left_stick_x) > STICK_CANCEL;
        boolean giroMov = Math.abs(gp.right_stick_x) > STICK_CANCEL;
        boolean cancela = (estado == Estado.INDO_ARCO && (frenteTrasMov || lateralMov || giroMov))
                || (estado == Estado.ALINHANDO && (frenteTrasMov || giroMov));
        if (cancela) {
            cancelarAlinhamento();
        }

        // 2) D-pad esquerda/direita: reset de posição, só parado
        boolean left = gp.dpad_left;
        boolean right = gp.dpad_right;
        if (estado == Estado.MANUAL && !follower.isBusy()) {
            if (left && !leftPrev) {
                resetarPose(RESET_TL_X, RESET_TL_Y, RESET_TL_HEADING_DEG);
                ultimoReset = "canto superior esquerdo";
            }
            if (right && !rightPrev) {
                resetarPose(RESET_BL_X, RESET_BL_Y, RESET_BL_HEADING_DEG);
                ultimoReset = "canto inferior esquerdo";
            }
        }
        leftPrev = left;
        rightPrev = right;

        // 3) A: começa a sequência
        boolean a = gp.a;
        if (a && !aPrev) {
            alinharHive();
        }
        aPrev = a;

        // 4) Drive conforme o estado
        double frente = -gp.left_stick_y;
        double lateral = gp.left_stick_x;
        double giro = gp.right_stick_x;

        switch (estado) {
            case MANUAL:
                andarManual(frente, lateral, giro);
                break;

            case INDO_ARCO:
                // O Pedro dirige sozinho enquanto o caminho roda
                if (!follower.isBusy()) {
                    comecarAlinhamento();
                    estado = Estado.ALINHANDO;
                }
                break;

            case ALINHANDO:
                alinharComCamera(pose, lateral);
                break;
        }
    }

    /** Começa a ir ao arco escolhido (D-pad) e depois alinhar. Retorna false se não puder começar agora. */
    public boolean alinharHive() {
        if (estado != Estado.MANUAL) return false;

        Pose pose = follower.pose();

        Pose alvo = ArcoHive.nearestPoseOnArc(pose, superiorAlvo);
        cancelado = false;

        if (ArcoHive.distance(pose, alvo) > ArcoHive.ON_ARC_TOLERANCE) {
            follower.follow(ArcoHive.buildPath(pose, alvo));
            estado = Estado.INDO_ARCO;
        } else {
            comecarAlinhamento();
            estado = Estado.ALINHANDO;
        }
        return true;
    }

    /** Interrompe a ida ou o alinhamento e devolve o controle ao manche. */
    public void cancelarAlinhamento() {
        follower.stop();
        hasLastError = false;
        estado = Estado.MANUAL;
        cancelado = true;
    }

    public void definirAlvo(Gamepad gamepad){
        // 2) D-pad cima/baixo: escolhe o arco-alvo
        boolean left = gamepad.dpad_left;
        boolean right = gamepad.dpad_right;
        if (left && !upPrev) superiorAlvo = true;
        if (right && !downPrev) superiorAlvo = false;
        upPrev = left;
        downPrev = right;
    }

    public void telemetria(Telemetry t) {
        Pose p = follower.pose();
        t.addData("Estado", estado);
        t.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        t.addData("Aliança", alianca);
        t.addData("Alvo (D-pad ↑/↓)", superiorAlvo ? "superior" : "inferior");
        t.addData("Face usada", faceEscolhida);
        t.addData("Tags procuradas", Arrays.toString(tagsAlinhamento));
        t.addData("Último reset", ultimoReset);
        if (cancelado) t.addLine("Automático cancelado pelo manche");
        if (tagVista != null) {
            t.addData("Tag vista", tagVista.getFiducialId());
            t.addData("Distância horizontal", "%.1f in (alvo %.1f)", distanciaHorizontalIn(tagVista), DESIRED_RANGE_IN);
            t.addData("tx", "%.2f°", tagVista.getTargetXDegrees());
        } else {
            t.addLine("Nenhuma tag do lado ativo visível");
        }
    }

    /** Fecha a Limelight. Chamar no stop() do OpMode. */
    public void parar() {
        limelight.stop();
    }

    // ===================== acesso direto (opcional) =====================

    public Pose pose() { return follower.pose(); }
    public void setPose(Pose pose) { follower.setPose(pose); }
    public Follower follower() { return follower; }
    public boolean ocupado() { return estado != Estado.MANUAL; }

    // ===================== internos =====================

    //  Verifica se esta vendo uma tag em especifico
    public boolean tagVisivel(int... ids) {
        return melhorFiducial(ids) != null;
    }

    private void andarManual(double frente, double lateral, double giro) {
        boolean mexeu = Math.abs(frente) > ZONA_MORTA
                || Math.abs(lateral) > ZONA_MORTA
                || Math.abs(giro) > ZONA_MORTA;
        if (mexeu) {
            ManualDrive.driveOrHold(follower, frente, lateral, giro);
        } else {
            ManualDrive.driveOrHold(follower, 0, 0, 0); // hold
        }
    }

    private void alinharComCamera(Pose pose, double lateral) {
        double now = tempo.seconds();
        double dt = now - lastTime;
        lastTime = now;

        double forward = 0;
        double rotate = 0;

        if (now - alignStart > ALIGN_TIMEOUT_S) {
            estado = Estado.MANUAL;
        } else if (tagVista != null) {
            double bearingErr = GOAL_X - tagVista.getTargetXDegrees();
            double rangeErr = distanciaHorizontalIn(tagVista) - DESIRED_RANGE_IN;

            boolean rotOk = Math.abs(bearingErr) < ANGLE_TOLERANCE;
            boolean rangeOk = Math.abs(rangeErr) < RANGE_TOLERANCE_IN;

            if (rotOk && rangeOk) {
                estado = Estado.MANUAL;
                hasLastError = false;
            } else {
                double derivative = (hasLastError && dt > 0) ? (bearingErr - lastError) / dt : 0;
                lastError = bearingErr;
                hasLastError = true;

                rotate = CAMERA_TURN_SIGN * Range.clip(bearingErr * kP + derivative * kD, -MAX_ROTATE, MAX_ROTATE);
                forward = rangeOk ? 0 : Range.clip(rangeErr * kRange, -MAX_DRIVE, MAX_DRIVE);
            }
        } else {
            // Tag fora de vista: gira pela odometria em direção ao hive
            hasLastError = false;
            double desired = ArcoHive.headingToHive(pose.x(), pose.y())
                    + Math.toRadians(ArcoHive.HEADING_OFFSET_DEG);
            double hErr = ArcoHive.normalize180(Math.toDegrees(desired - pose.heading()));
            rotate = Range.clip(hErr * kHeadingP, -MAX_ROTATE, MAX_ROTATE);
        }

        // Lateral continua vindo do manche (correção manual); frente e giro vêm da câmera
        ManualDrive.driveOrHold(follower, forward, lateral, rotate);
    }

    private void comecarAlinhamento() {
        tagsAlinhamento = tagsDaFace(superiorAlvo);
        faceEscolhida = superiorAlvo ? "superior" : "inferior";
        hasLastError = false;
        lastTime = tempo.seconds();
        alignStart = lastTime;
    }

    /**
     * Reset em coordenadas do azul. No vermelho, o canto é espelhado em X (144 - x) e o heading vira 180° - heading.
     * A pose de partida passada no construtor é absoluta: para o vermelho, passe a pose real dele.
     */
    private void resetarPose(double x, double y, double headingDeg) {
        double rad = Math.toRadians(headingDeg);
        if (alianca == Alianca.VERMELHO) {
            follower.setPose(new Pose(CAMPO - x, y, Math.PI - rad));
        } else {
            follower.setPose(new Pose(x, y, rad));
        }
    }

    /** Tags da face de cima (superior = true) ou de baixo da aliança atual. */
    private int[] tagsDaFace(boolean superior) {
        if (alianca == Alianca.VERMELHO) {
            return superior ? TAGS_VERMELHO_SUPERIOR : TAGS_VERMELHO_INFERIOR;
        }
        return superior ? TAGS_AZUL_SUPERIOR : TAGS_AZUL_INFERIOR;
    }

    /** Distância horizontal (chão) até a tag, em polegadas, a partir do ty. */
    private double distanciaHorizontalIn(LLResultTypes.FiducialResult f) {
        double angulo = Math.toRadians(CAMERA_ANGLE_DEG + f.getTargetYDegrees());
        double deltaH = (TAG_HEIGHT_MM - CAMERA_HEIGHT_MM) * MM_TO_IN;
        return deltaH / Math.tan(angulo);
    }

    /** Entre as tags visíveis da lista, devolve a mais centralizada (menor |tx|). */
    private LLResultTypes.FiducialResult melhorFiducial(int[] ids) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            if (!contem(ids, f.getFiducialId())) continue;
            if (best == null || Math.abs(f.getTargetXDegrees()) < Math.abs(best.getTargetXDegrees())) {
                best = f;
            }
        }
        return best;
    }

    private static boolean contem(int[] ids, int id) {
        for (int v : ids) {
            if (v == id) return true;
        }
        return false;
    }
}