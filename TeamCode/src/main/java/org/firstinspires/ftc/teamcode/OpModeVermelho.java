package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "OPmodeAzul")
public class OpModeVermelho extends OpMode {

    funcoes robo;
    @Override
    public void init() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.VERMELHO);
    }

    @Override
    public void loop() {
        robo.Movimentacao(gamepad1);
        robo.telemetria(telemetry);
        robo.definirAlvo(gamepad2);
        robo.atualizarServoPorCor(robo.novoCiclo);
        robo.intakeFlower(gamepad2);
        robo.shooters(gamepad2.left_trigger >= 0.5, gamepad2.right_trigger >= 0.5, telemetry);
        robo.intake(gamepad1, gamepad2);
        telemetry.addData("bateria V", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.update();
    }

    @Override
    public void stop() {
        robo.parar();
    }
}