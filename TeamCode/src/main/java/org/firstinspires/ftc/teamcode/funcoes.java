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
    private boolean forcadoP = false;
    private boolean forcadoN = false;
    private boolean nAtivoAtual = false;   // guarda o nAtivo do último shooters()
    private boolean shooterNPronto = false;
    public boolean shooterPPronto = false;
    private boolean shooterNOvershoot = false;   // true = passou do limite e está esperando voltar
    private boolean shooterPOvershoot = false;


    private static final double OVERSHOOT_MARGEM_RPM = 45;   // limite acima da meta
    private static final double PRONTO_ENTRA_RPM = 10;       // fica pronto a partir de meta - isso



    public boolean liberar_indexer = false;

    public boolean novoCiclo = true;
    private boolean atirando = false;
    private boolean atirandoAntes = false;
    private boolean intakeAuto = false;
    private Servo servoAtivo = null;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private static final double TEMPO_MINIMO_SEG = 1.0;

    // Configuração das posições dos servos
    private static final double POS_INDEXER_FECHADO = 1.0;
    private static final double POS_INDEXER_ABERTO  = 0.0;
    private static final double POS_INDEXER_N_ABERTO = 0.7;
    public static double POS_FINAL_RECOLHIDO = 0.0;
    public static double POS_FINAL_EMPURRAR = 1.0;
    public static double PRONTO_SEG = 0.5;            // soma de tempo na velocidade até empurrar (oscilar não zera)
    public static double FAIXA_EMPURRAR_RPM = 60;     // conta o tempo a partir de meta - isso, mesmo em overshoot
    public static double EMPURRAR_SEG = 0.5;          // duração do empurrão
    private Servo servoFinal;
    private boolean fecharNPorAmarelo = false;   // true = N fechado porque os 2 shooters estão ativos e viu amarelo
    private boolean empurrando = false;
    private boolean finalManual = false;
    private double tempoPronto = 0;
    private boolean velocidadeN = false;
    private boolean velocidadeP = false;
    public static double P_KI = 0.0002;                  // ganho integral do shooter P (0 = desligado)
    public static double P_I_MAX = 0.25;              // limite do termo integral, para não acumular demais
    private double pIntegral = 0;
    private final ElapsedTime integralTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    public boolean esvaziar = false;                  // true = liga tudo sem esperar o shooter ficar pronto
    private final ElapsedTime empurrarTimer = new ElapsedTime();

    // Sistema de Visão
    public Sistema_visao vision_cor = new Sistema_visao();

    // Hardware
    DcMotorEx motor_in;
    DcMotorEx motor_tra;
    DcMotorEx motor_shoP;
    DcMotorEx motor_shoN;
    Servo indexerN;
    Servo indexerP;

    Servo inFlower1;

    Servo inFlower2;

    public boolean in_state = false;
    public Telemetry telemetry;

    public funcoes(HardwareMap hardwareMap, Telemetry telemetry, Alianca alianca) {
        super(hardwareMap, new Pose(9, 122.5, 0), alianca);
        this.telemetry = telemetry;

        motor_shoP = hardwareMap.get(DcMotorEx.class, "motorShoP");
        motor_shoP.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor_shoP.setDirection(DcMotorSimple.Direction.REVERSE);
        motor_shoN = hardwareMap.get(DcMotorEx.class, "motorShoN");
        motor_shoN.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motor_tra = hardwareMap.get(DcMotorEx.class, "motorTra");
        motor_tra.setDirection(DcMotorSimple.Direction.FORWARD);
        motor_in = hardwareMap.get(DcMotorEx.class, "motorIn");

        indexerP = hardwareMap.get(Servo.class, "indexerP");
        indexerP.setPosition(POS_INDEXER_FECHADO);
        indexerN = hardwareMap.get(Servo.class, "indexerN");
        indexerN.setPosition(POS_INDEXER_FECHADO);
        inFlower1 = hardwareMap.get(Servo.class, "intakeFlower1");
        inFlower2 = hardwareMap.get(Servo.class, "intakeFlower2");

        // tryGet: sem o servo na configuração, o resto do robô continua funcionando
        servoFinal = hardwareMap.tryGet(Servo.class,"indexerF" );
        moverServoFinal();

        // Inicialização da visão com ID de tela padrão (0)
        vision_cor.init(hardwareMap, "CAMERA_COR", Sistema_visao.Mode.COLOR, 0);
    }

    public void intake(Gamepad g1, Gamepad g2) {
        intake(g1.left_bumper || g2.left_bumper, g1.right_bumper || g2.right_bumper);
    }

    public void intake(boolean puxar, boolean expelir) {
        double power = 0;
        if (puxar)  power = 1;
        else if (expelir) power = -1;
        else if (intakeAuto) power = -1;

        motor_in.setPower(power);
        in_state = puxar && !expelir;
    }

    public void intakeFlower(Gamepad gamepad) {
        if (gamepad.a) {
            inFlower1.setPosition(0);
            inFlower2.setPosition(1);
        } else {
            inFlower1.setPosition(1);
            inFlower2.setPosition(0);
        }
    }




    private void controlN(Telemetry telemetry) {
        double kS = 0.208, kV = 0.000265, kP = 0.00265;
        double goalRPM = 2100;
        double rpmLimiteMax = goalRPM + 50;

        double velocidade = motor_shoN.getVelocity();      // ticks/s
        double rpmAtual = (velocidade * 60) / 28;

        double power = kS + kV * goalRPM + kP * (goalRPM - rpmAtual);
        motor_shoN.setPower(Range.clip(power, 0, 1));

        // --- Proteção contra overshoot ---
        if (rpmAtual > rpmLimiteMax) {
            shooterNOvershoot = true;                      // passou de meta + 7: bloqueia
        } else if (rpmAtual <= goalRPM) {
            shooterNOvershoot = false;                     // voltou ao normal: libera
        }

        if (shooterNOvershoot) {
            shooterNPronto = false;                        // não atira enquanto estiver em overshoot
        } else if (rpmAtual >= goalRPM - PRONTO_ENTRA_RPM) {
            shooterNPronto = true;
        } else if (rpmAtual < goalRPM - 20) {
            shooterNPronto = false;
        }

        velocidadeN = rpmAtual >= goalRPM - FAIXA_EMPURRAR_RPM;
        telemetry.addData("RPM N", rpmAtual);
        telemetry.addData("Overshoot N?", shooterNOvershoot);
        telemetry.addData("N pronto?", shooterNPronto);
    }

    private void zerarIntegralP() {
        pIntegral = 0;
        integralTimer.reset();
    }

    private void controlP(Telemetry telemetry) {
        double kV = 0.000335, kS = 0.131, kP = 0.0070;
        double goalRPM = 1690;
        double velocidade = motor_shoP.getVelocity();      // ticks/s
        double rpmAtual = (velocidade * 60) / 28;

        double feedForward = (kV * goalRPM) + kS;
        double feedBack = (goalRPM - rpmAtual) * kP;
        double dt = Math.min(integralTimer.seconds(), 0.1);
        integralTimer.reset();
        pIntegral = Range.clip(pIntegral + (goalRPM - rpmAtual) * dt * P_KI, -P_I_MAX, P_I_MAX);
        motor_shoP.setPower(Range.clip(feedBack + feedForward + pIntegral, 0, 1));

        // Proteção contra overshoot (lançar mais alto do que o hive)
        if (rpmAtual > 1810) {
            shooterPOvershoot = true;
        } else if (rpmAtual <= goalRPM) {
            shooterPOvershoot = false;                     // voltou ao normal: libera
        }

        if (shooterPOvershoot) {
            shooterPPronto = false;                        // não atira enquanto estiver em overshoot
        } else if (rpmAtual >= goalRPM - 20) {
            
            shooterPPronto = true;                         // chegou perto da meta, atira
        } else if (rpmAtual < goalRPM - 60) {
            shooterPPronto = false;                        // caiu demais: volta a exigir a meta cheia
        }

        velocidadeP = rpmAtual >= goalRPM - FAIXA_EMPURRAR_RPM;
        telemetry.addData("RPM P", rpmAtual);
        telemetry.addData("Overshoot P?", shooterPOvershoot);
        telemetry.addData("P pronto?", shooterPPronto);
        telemetry.addData("I P", pIntegral);
    }

    private void moverServoFinal() {
        if (servoFinal == null) return;
        servoFinal.setPosition(empurrando || finalManual ? POS_FINAL_EMPURRAR : POS_FINAL_RECOLHIDO);
    }

    private void pararServoFinal() {
        empurrando = false;
        moverServoFinal();
    }

    /** Botão manual: empurra enquanto estiver apertado. Chamar em todo loop. */
    public void servoFinalManual(boolean botao) {
        finalManual = botao;
        moverServoFinal();
    }

    private void fecharEResetarIndexers() {
        indexerP.setPosition(POS_INDEXER_FECHADO);
        indexerN.setPosition(POS_INDEXER_FECHADO);
        servoAtivo = null;
        estado = Estado.ARMADO;
        novoCiclo = true;
        liberar_indexer = false;
    }

    public void shooters(boolean nAtivo, boolean pAtivo, Telemetry telemetry) {
        nAtivoAtual = nAtivo;
        atirando = nAtivo || pAtivo;

        if (nAtivo) controlN(telemetry);
        else {
            motor_shoN.setPower(0);
            shooterNPronto = false;
        }

        if (pAtivo) controlP(telemetry);
        else {
            motor_shoP.setPower(0);
            zerarIntegralP();
            shooterPPronto = false;
        }

        // Transfer só liga quando os shooters ativos estão prontos
        boolean liberar = atirando
                && (esvaziar || ((!nAtivo || shooterNPronto) && (!pAtivo || shooterPPronto)));
        motor_tra.setPower(liberar ? 0.7 : 0);
        intakeAuto = liberar;

        // Servo final: soma o tempo na velocidade; ao chegar em PRONTO_SEG dá um empurrão e recolhe
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (atirando) {
            if (esvaziar) {
                empurrando = true;
                empurrarTimer.reset();
            } else if (empurrando) {
                if (empurrarTimer.seconds() >= EMPURRAR_SEG) {
                    empurrando = false;
                    tempoPronto = 0;
                }
            } else if ((!nAtivo || velocidadeN) && (!pAtivo || velocidadeP)) {
                tempoPronto += dt;
                if (tempoPronto >= PRONTO_SEG) {
                    empurrando = true;
                    empurrarTimer.reset();
                }
            }
            moverServoFinal();
            telemetry.addData("Tempo servo final (s)", tempoPronto);
            telemetry.addData("Servo final", servoFinal == null ? "NÃO CONFIGURADO"
                    : empurrando || finalManual ? "empurrando" : "recolhido");
        } else {
            pararServoFinal();
        }

        // Indexers:
        if (atirando) {
            liberar_indexer = true;

            // Com os dois shooters ativos, ver amarelo fecha o servo do néctar
            boolean viuAmarelo = vision_cor.getDetectedColor() == Sistema_visao.DetectedColor.YELLOW;
            fecharNPorAmarelo = nAtivo && pAtivo && viuAmarelo;

            indexerP.setPosition(POS_INDEXER_ABERTO);
            indexerN.setPosition(nAtivo && !fecharNPorAmarelo ? POS_INDEXER_N_ABERTO : POS_INDEXER_FECHADO);
        } else {
            fecharNPorAmarelo = false;
            if (atirandoAntes) {
                fecharEResetarIndexers();
            }
        }

        atirandoAntes = atirando;
    }

    public void pararShooters() {
        zerarIntegralP();
        esvaziar = false;
        motor_shoN.setPower(0);
        motor_shoP.setPower(0);
        motor_tra.setPower(0);
        shooterNPronto = false;
        shooterPPronto = false;
        pararServoFinal();
        atirando = false;
        atirandoAntes = false;
        intakeAuto = false;
        fecharEResetarIndexers();
    }

    public static double REVERSO_POWER = 0.6;

    /** Gira intake, shooters e transfer no reverso. Chamar no lugar de shooters() e intake(). */
    public void reverterMotores() {
        motor_in.setPower(REVERSO_POWER);
        motor_shoP.setPower(-REVERSO_POWER);
        motor_shoN.setPower(-REVERSO_POWER);
        motor_tra.setPower(-REVERSO_POWER);
        indexerN.setPosition(0);
        indexerP.setPosition(0);
        pararServoFinal();
        shooterNPronto = false;
        shooterPPronto = false;
        intakeAuto = false;
    }

    public void atualizarServoPorCor(boolean ativo) {
        if (atirando) return;

        Sistema_visao.DetectedColor cor = vision_cor.getDetectedColor();
        boolean nectarDetectado = (cor == Sistema_visao.DetectedColor.BLUE || cor == Sistema_visao.DetectedColor.RED);
        boolean polenDetectado = (cor == Sistema_visao.DetectedColor.YELLOW);

        switch (estado) {
            case ARMADO:
                if (ativo && novoCiclo && (nectarDetectado || polenDetectado)) {
                    novoCiclo = false;

                    // Seleciona o servo e a amplitude de abertura desejada
                    servoAtivo = nectarDetectado ? indexerN : indexerP;
                    servoAtivo.setPosition(nectarDetectado ? POS_INDEXER_N_ABERTO : POS_INDEXER_ABERTO);
                    holdTimer.reset();
                    estado = Estado.SEGURANDO;
                }
                break;

            case SEGURANDO:
                if (holdTimer.seconds() >= 2) {
                    if (servoAtivo != null) {
                        servoAtivo.setPosition(POS_INDEXER_FECHADO);
                        servoAtivo = null;
                    }
                    estado = Estado.TRAVADO;
                }
                break;

            case TRAVADO:
                if (novoCiclo) {
                    estado = Estado.ARMADO;
                }
                break;
        }
    }

    public void indexersManual(boolean botaoP, boolean botaoN) {
        // O automático quer esse servo aberto agora?
        boolean autoP = atirando
                || (estado == Estado.SEGURANDO && servoAtivo == indexerP);
        boolean autoN = (atirando && nAtivoAtual && !fecharNPorAmarelo)
                || (estado == Estado.SEGURANDO && servoAtivo == indexerN);

        // Indexer P
        if (botaoP) {
            indexerP.setPosition(POS_INDEXER_ABERTO);
            forcadoP = true;
        } else if (forcadoP) {
            forcadoP = false;
            if (!autoP) indexerP.setPosition(POS_INDEXER_FECHADO);
        }

        // Indexer N
        if (botaoN) {
            indexerN.setPosition(POS_INDEXER_N_ABERTO);
            forcadoN = true;
        } else if (forcadoN) {
            forcadoN = false;
            if (!autoN) indexerN.setPosition(POS_INDEXER_FECHADO);
        }
    }

    public Estado getEstadoAtual() {
        return estado;
    }

    public void stop() {
        vision_cor.close();
    }
}