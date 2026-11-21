package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class funcoes extends chassi {

    // Máquina de estados do Indexer
    public enum Estado { ARMADO, SEGURANDO, TRAVADO }
    private Estado estado = Estado.ARMADO;
    private boolean shooterNPronto = false;
    private boolean shooterPPronto = false;

    public boolean liberar_indexer = false;

    public boolean novoCiclo = true;
    private Servo servoAtivo = null;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private static final double TEMPO_MINIMO_SEG = 1.5;

    // Configuração das posições dos servos
    public static final double POS_NECTAR_ABERTO = 0.0;
    public static final double POS_POLEN_ABERTO  = 0.0;
    public static final double POS_FECHADO       = 0.0; // Posição fechada (0.0)

    private double posAbertoAtual = POS_FECHADO; // Posição do ciclo ativo

    // Sistema de Visão
    public Sistema_visao vision_cor = new Sistema_visao();

    // Hardware
    DcMotorEx motor_in;
    DcMotorEx motor_tra;
    DcMotorEx motor_shoP;
    DcMotorEx motor_shoN;
    Servo indexerN;
    Servo indexerP;

    Servo inFlower;

    public boolean in_state = false;
    public Telemetry telemetry;

    public funcoes(HardwareMap hardwareMap, Telemetry telemetry, Alianca alianca) {
        super(hardwareMap, new Pose(9, 122.5, Math.toRadians(0)), alianca);
        this.telemetry = telemetry;

        motor_shoP = hardwareMap.get(DcMotorEx.class, "motorShoP");
        motor_shoP.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor_shoP.setDirection(DcMotorSimple.Direction.REVERSE);
        motor_shoN = hardwareMap.get(DcMotorEx.class, "motorShoN");

        motor_tra = hardwareMap.get(DcMotorEx.class, "motorTra");
        motor_tra.setDirection(DcMotorSimple.Direction.FORWARD);
        motor_in = hardwareMap.get(DcMotorEx.class, "motorIn");

        indexerP = hardwareMap.get(Servo.class, "indexerP");
        indexerP.setPosition(1.0);
        indexerN = hardwareMap.get(Servo.class, "indexerN");
        indexerN.setPosition(1.0);
        inFlower = hardwareMap.get(Servo.class, "intakeFlower");

        // Inicialização da visão com ID de tela padrão (0)
        vision_cor.init(hardwareMap, "CAMERA_COR", Sistema_visao.Mode.COLOR, 0);
    }

    public void intake(Gamepad g1, Gamepad g2) {
        boolean puxar   = g1.left_bumper  || g2.left_bumper;
        boolean expelir = g1.right_bumper || g2.right_bumper;

        double power = 0;
        if (puxar)  power = -1;
        else if (expelir) power = 1;

        motor_in.setPower(power);
        in_state = puxar && !expelir;
    }

    public void intakeFlower(Gamepad gamepad) {
        if (gamepad.a) {
            inFlower.setPosition(1);
        } else {
            inFlower.setPosition(0);
        }
    }


    private void controlN(Telemetry telemetry) {
        double kS = 0.447, kV = 0.000176, kP = 0.0465;
        double goalRPM = 1890;
        double goalTicks = (goalRPM * 28) / 60;
        double velocidade = motor_shoN.getVelocity();
        double rpmAtual = (motor_shoN.getVelocity() * 60) / 28;
        double power = kS + kV * goalRPM + kP * (goalRPM - rpmAtual);
        motor_shoN.setPower(Range.clip(power, 0, 1));


        if (velocidade >= goalTicks - 5) shooterNPronto = true;
        else if (velocidade < goalTicks - 20) shooterNPronto = false;

        telemetry.addData("RPM N", rpmAtual);
        telemetry.addData("N pronto?", shooterNPronto);
    }

    private void controlP(Telemetry telemetry) {
        double kS = 0.262, kV = 0.000227, kP = 0.0052;
        double goalRPM = 1700;
        double goalTicks = (goalRPM * 28) / 60;

        double velocidade = motor_shoP.getVelocity();      // ticks/s
        double rpmAtual = (velocidade * 60) / 28;

        double feedForward = (kV * goalRPM) + kS;
        double feedBack = (goalRPM - rpmAtual) * kP;
        motor_shoP.setPower(Range.clip(feedBack + feedForward, 0, 1));

        // Histerese: shooterPPronto é um campo da classe, então persiste entre os loops
        if (velocidade >= goalTicks - 9.5) {
            shooterPPronto = true;                 // chegou na meta (margem pequena)
        } else if (velocidade < goalTicks - 30) {
            shooterPPronto = false;                // caiu demais: volta a exigir a meta cheia
        }

        telemetry.addData("RPM P", rpmAtual);
        telemetry.addData("P pronto?", shooterPPronto);
    }

    public void shooters(boolean nAtivo, boolean pAtivo, Telemetry telemetry) {
        if (nAtivo) controlN(telemetry);
        else {
            motor_shoN.setPower(0);
            shooterNPronto = false;
        }

        if (pAtivo) controlP(telemetry);
        else {
            motor_shoP.setPower(0);
            shooterPPronto = false;
        }

        // Transfer só liga quando os shooters ativos estão prontos
        boolean liberar = (nAtivo || pAtivo)
                && (!nAtivo || shooterNPronto)
                && (!pAtivo || shooterPPronto);
        motor_tra.setPower(liberar ? 1 : 0);

        // Indexers:
        if (pAtivo && !nAtivo) {
            liberar_indexer = true;
            indexerP.setPosition(0);
            indexerN.setPosition(1);
        } else if (nAtivo){
            liberar_indexer = true;
            indexerP.setPosition(0);
            indexerN.setPosition(0);
        }else {
            liberar_indexer = false;
            indexerP.setPosition(1);
            indexerN.setPosition(1);
        }
    }

    public void pararShooters() {
        motor_shoN.setPower(0);
        motor_shoP.setPower(0);
        motor_tra.setPower(0);
        shooterNPronto = false;
        shooterPPronto = false;
    }

    public void atualizarServoPorCor(boolean ativo) {
        Sistema_visao.DetectedColor cor = vision_cor.getDetectedColor();
        boolean nectarDetectado = (cor == Sistema_visao.DetectedColor.BLUE || cor == Sistema_visao.DetectedColor.RED);
        boolean polenDetectado = (cor == Sistema_visao.DetectedColor.YELLOW);

        switch (estado) {
            case ARMADO:
                if (ativo && novoCiclo && (nectarDetectado || polenDetectado)) {
                    novoCiclo = false;

                    // Seleciona o servo e a amplitude de abertura desejada
                    if (nectarDetectado) {
                        servoAtivo = indexerN;
                        posAbertoAtual = POS_NECTAR_ABERTO; // 1.0
                    } else {
                        servoAtivo = indexerP;
                        posAbertoAtual = 1;
                    }

                    servoAtivo.setPosition(posAbertoAtual);
                    holdTimer.reset();
                    estado = Estado.SEGURANDO;
                }
                break;

            case SEGURANDO:
                if (holdTimer.seconds() >= TEMPO_MINIMO_SEG) {
                    if (servoAtivo != null) {
                        servoAtivo.setPosition(POS_FECHADO); // Retorna a 0.0
                        servoAtivo = null;
                    }
                    estado = Estado.TRAVADO;
                }
                break;

            case TRAVADO:
                // Re-arma quando o elemento sai do campo de visão da câmera
                if (novoCiclo) {
                    estado = Estado.ARMADO;
                }
                break;
        }
    }

    public Estado getEstadoAtual() {
        return estado;
    }

    public void stop() {
        vision_cor.close();
    }
}