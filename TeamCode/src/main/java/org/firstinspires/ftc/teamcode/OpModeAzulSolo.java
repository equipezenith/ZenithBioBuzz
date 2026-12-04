package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "OPmodeAzulSolo")
public class OpModeAzulSolo extends OpMode {

    funcoes robo;
    @Override
    public void init() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.AZUL);
    }

    @Override
    public void loop() {
        boolean atirando = gamepad1.right_trigger >= 0.5 || gamepad1.left_trigger >= 0.5;
        if (atirando) {
            robo.mirarNaTag(gamepad1);   // qualquer gatilho liga a mira
        } else {
            robo.atualizar(gamepad1);
        }
        robo.telemetria(telemetry);
        robo.atualizarServoPorCor(robo.novoCiclo);
        robo.indexersManual(gamepad1.dpad_down, gamepad1.dpad_up);
        robo.servoFinalManual(gamepad1.x);
        robo.intakeFlower(gamepad1);
        if (gamepad1.b) {
            robo.reverterMotores();
        } else {
            robo.shooters(gamepad1.left_trigger >= 0.5, gamepad1.right_trigger >= 0.5, telemetry);
            robo.intake(gamepad1.left_bumper, gamepad1.right_bumper);
        }

    }

    @Override
    public void stop() {
        robo.parar();
    }
}