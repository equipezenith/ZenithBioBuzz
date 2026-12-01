package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class chassi {

    // manche
    public static double ZONA_MORTA = 0.05;

    // Limelight
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_AZUL = 0;
    public static int PIPELINE_VERMELHO = 2;
    public static int POLL_RATE_HZ = 100;

    // mira na tag
    public static double GOAL_X = 0;               // tx desejado (graus)
    public static double MIRA_KP = 0.02;
    public static double MIRA_KD = 0.002;
    public static double MIRA_MAX_TURN = 0.5;
    public static double MIRA_MIN_TURN = 0.06;
    public static double MIRA_DEADBAND_DEG = 1.0;
    public static double MIRA_LOST_TIMEOUT_S = 0.5;
    public static double MIRA_SETTLE_S = 0.15;
    public static double MIRA_TURN_SIGN = 1;       // -1 se girar para o lado errado

    // shooters
    public static double SHOOTER_ESQUERDO_MM = 73;
    public static double SHOOTER_DIREITO_MM = 65;
    public static double SHOOTER_DIST_CM = 115;
    public static double SINAL_OFFSET_SHOOTER = 1;
    public static double AJUSTE_MIRA_GRAUS = 0;

    // resets (coordenadas do azul)
    public static double CAMPO = 144;
    public static double RESET_BL_X = 9, RESET_BL_Y = 9, RESET_BL_HEADING_DEG = 90;
    public static double RESET_TL_X = 9, RESET_TL_Y = 135, RESET_TL_HEADING_DEG = 270;

    private static final int[] TAGS_TIME_AZUL = {38, 39, 40, 41, 42, 43, 44, 45};
    private static final int[] TAGS_TIME_VERMELHO = {30, 31, 32, 33, 34, 35, 36, 37};
    // tags centrais: se alguma estiver visível, mira nela (a mais distante, se houver mais de uma)
    private static final int[] PRIORIDADE_AZUL = {39, 40, 43, 44};
    private static final int[] PRIORIDADE_VERMELHO = {31,32,35,36};

    public enum Alianca { AZUL, VERMELHO }

    private final Follower follower;
    private final Limelight3A limelight;
    private final Alianca alianca;
    private final ElapsedTime tempo = new ElapsedTime();

    private String ultimoReset = "nenhum";
    private boolean leftPrev, rightPrev;
    private boolean resetRecente = false;

    private boolean mirando = false;
    private boolean miraTemAlvo = false;
    private double miraHeadingAlvo = 0;
    private double miraErroDeg = 0;
    private int miraTagId = -1;
    private double miraUltimoErro = 0;
    private boolean miraTemUltimoErro = false;
    private double miraUltimoTempo = 0;
    private final ElapsedTime miraPerdida = new ElapsedTime();
    private final ElapsedTime miraEstavel = new ElapsedTime();

    public chassi(HardwareMap hardwareMap, Pose poseInicial, Alianca alianca) {
        this.alianca = alianca;
        follower = Constants.create(hardwareMap);
        follower.setPose(poseInicial);

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(alianca == Alianca.VERMELHO ? PIPELINE_VERMELHO : PIPELINE_AZUL);
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.start();

        follower.update();
    }

    public void atualizar(Gamepad gp) {
        mirando = false;
        follower.update();

        boolean left = gp.dpad_left;
        boolean right = gp.dpad_right;
        if (left && !leftPrev) {
            resetarPose(RESET_TL_X, RESET_TL_Y, RESET_TL_HEADING_DEG);
            ultimoReset = "canto superior esquerdo";
        }
        if (right && !rightPrev) {
            resetarPose(RESET_BL_X, RESET_BL_Y, RESET_BL_HEADING_DEG);
            ultimoReset = "canto inferior esquerdo";
        }
        leftPrev = left;
        rightPrev = right;

        andarManual(-gp.left_stick_y, -gp.left_stick_x, -gp.right_stick_x);
    }

    /** Mira na tag do time; o piloto ainda anda pelo manche esquerdo. Chamar no lugar de atualizar(). */
    public boolean mirarNaTag(Gamepad gp) {
        return mirarNaTag(-gp.left_stick_y, -gp.left_stick_x);
    }

    /** Mira na tag do time parado. Chamar no lugar de atualizar(). */
    public boolean mirarNaTag() {
        return mirarNaTag(0, 0);
    }

    private boolean mirarNaTag(double frente, double lateral) {
        if (!mirando) resetarMira();
        mirando = true;

        follower.update();
        LLResultTypes.FiducialResult alvo = tagAlvo();
        miraTagId = alvo != null ? alvo.getFiducialId() : -1;

        double heading = follower.pose().heading();
        double agora = tempo.seconds();
        double dt = Math.max(agora - miraUltimoTempo, 1e-3);
        miraUltimoTempo = agora;

        if (alvo != null) {
            double erroCamera = alvo.getTargetXDegrees() - (GOAL_X + Math.toDegrees(offsetMiraRad()));
            miraHeadingAlvo = anguloWrapRad(heading - Math.toRadians(erroCamera));
            miraTemAlvo = true;
            miraPerdida.reset();
        } else if (miraTemAlvo && miraPerdida.seconds() > MIRA_LOST_TIMEOUT_S) {
            miraTemAlvo = false;
            miraTemUltimoErro = false;
        }

        double giro = 0;
        boolean alinhado = false;

        if (miraTemAlvo) {
            miraErroDeg = Math.toDegrees(anguloWrapRad(miraHeadingAlvo - heading));
            double derivada = miraTemUltimoErro ? (miraErroDeg - miraUltimoErro) / dt : 0;
            miraUltimoErro = miraErroDeg;
            miraTemUltimoErro = true;

            if (Math.abs(miraErroDeg) < MIRA_DEADBAND_DEG) {
                alinhado = miraEstavel.seconds() >= MIRA_SETTLE_S;
            } else {
                miraEstavel.reset();
                double t = MIRA_KP * miraErroDeg + MIRA_KD * derivada;
                t = Math.copySign(Math.max(Math.abs(t), MIRA_MIN_TURN), t);
                giro = MIRA_TURN_SIGN * Range.clip(t, -MIRA_MAX_TURN, MIRA_MAX_TURN);
            }
        } else {
            miraEstavel.reset();
        }

        follower.manual(frente, lateral, giro); // sem hold enquanto mira
        return alinhado;
    }

    private void resetarMira() {
        miraTemAlvo = false;
        miraTemUltimoErro = false;
        miraUltimoErro = 0;
        miraErroDeg = 0;
        miraUltimoTempo = tempo.seconds();
        miraEstavel.reset();
    }

    public boolean tagVisivel(int... ids) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            if (contem(ids, f.getFiducialId())) return true;
        }
        return false;
    }

    public void telemetria(Telemetry t) {
        Pose p = follower.pose();
        t.addData("Aliança", alianca);
        t.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        t.addData("Tag do time visível", tagVisivel(tagsDoTime()) ? "sim" : "não");
        t.addData("Último reset", ultimoReset);
        if (mirando) t.addData("Mira", "tag %d | erro %.1f°", miraTagId, miraErroDeg);
    }

    public void parar() {
        limelight.stop();
    }

    public Follower follower() { return follower; }

    private void andarManual(double frente, double lateral, double giro) {
        boolean mexeu = Math.abs(frente) > ZONA_MORTA
                || Math.abs(lateral) > ZONA_MORTA
                || Math.abs(giro) > ZONA_MORTA;
        if (mexeu) {
            resetRecente = false;
            ManualDrive.driveOrHold(follower, frente, lateral, giro);
        } else if (resetRecente) {
            follower.manual(0, 0, 0); // sem hold logo após o reset
        } else {
            ManualDrive.driveOrHold(follower, 0, 0, 0);
        }
    }

    private void resetarPose(double x, double y, double headingDeg) {
        double rad = Math.toRadians(headingDeg);
        if (alianca == Alianca.VERMELHO) {
            follower.setPose(new Pose(CAMPO - x, y, Math.PI - rad));
        } else {
            follower.setPose(new Pose(x, y, rad));
        }
        resetRecente = true;
    }

    private int[] tagsDoTime() {
        return alianca == Alianca.VERMELHO ? TAGS_TIME_VERMELHO : TAGS_TIME_AZUL;
    }

    /**
     * Tag alvo: a mais distante (menor área) entre as prioritárias visíveis;
     * se nenhuma prioritária estiver visível, a mais próxima entre as do time. Null se nenhuma.
     */
    private LLResultTypes.FiducialResult tagAlvo() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        int[] prioridade = alianca == Alianca.VERMELHO ? PRIORIDADE_VERMELHO : PRIORIDADE_AZUL;

        LLResultTypes.FiducialResult melhorPrioritaria = null;
        LLResultTypes.FiducialResult melhorTime = null;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (contem(prioridade, id) && maisDistante(f, melhorPrioritaria)) melhorPrioritaria = f;
            if (contem(tagsDoTime(), id) && maisProxima(f, melhorTime)) melhorTime = f;
        }
        return melhorPrioritaria != null ? melhorPrioritaria : melhorTime;
    }

    private static boolean maisProxima(LLResultTypes.FiducialResult f, LLResultTypes.FiducialResult atual) {
        return atual == null || f.getTargetArea() > atual.getTargetArea();
    }

    private static boolean maisDistante(LLResultTypes.FiducialResult f, LLResultTypes.FiducialResult atual) {
        return atual == null || f.getTargetArea() < atual.getTargetArea();
    }

    /** Ponto médio entre os dois shooters, mais o ajuste manual. */
    private double offsetMiraRad() {
        double esq = Math.atan((SHOOTER_ESQUERDO_MM / 25.4) / (SHOOTER_DIST_CM / 2.54));
        double dir = Math.atan((SHOOTER_DIREITO_MM / 25.4) / (SHOOTER_DIST_CM / 2.54));
        return SINAL_OFFSET_SHOOTER * (esq - dir) / 2.0 + Math.toRadians(AJUSTE_MIRA_GRAUS);
    }

    private static double anguloWrapRad(double rad) {
        while (rad > Math.PI)  rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    private static boolean contem(int[] ids, int id) {
        for (int v : ids) {
            if (v == id) return true;
        }
        return false;
    }
}
