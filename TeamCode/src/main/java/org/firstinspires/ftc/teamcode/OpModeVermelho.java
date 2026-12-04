package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "OPmodeVermelho")
public class OpModeVermelho extends OpMode {

    funcoes robo;
    @Override
    public void init() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.VERMELHO);
    }

    @Override
    public void loop() {
        boolean atirando = gamepad2.right_trigger >= 0.5 || gamepad2.left_trigger >= 0.5;
        if (atirando) {
            robo.mirarNaTag(gamepad1);   // qualquer gatilho liga a mira
        } else {
            robo.atualizar(gamepad1);
        }
        robo.telemetria(telemetry);
        robo.atualizarServoPorCor(robo.novoCiclo);
        robo.indexersManual(gamepad2.dpad_down, gamepad2.dpad_up);
        robo.servoFinalManual(gamepad2.x);
        robo.intakeFlower(gamepad2);
        if (gamepad2.b) {
            robo.reverterMotores();
        } else {
            robo.shooters(gamepad2.left_trigger >= 0.5, gamepad2.right_trigger >= 0.5, telemetry);
            robo.intake(gamepad1, gamepad2);
        }
        telemetry.addData("bateria V", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.update();
    }

    @Override
    public void stop() {
        robo.parar();
    }
}