package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "quadrado")

public class quadrado extends OpMode {
    funcoes robo;
    @Override
    public void init() {
        robo = new funcoes(hardwareMap, telemetry, chassi.Alianca.AZUL);
        if (robo.vision_cor.getVisionPortal() != null) {
            FtcDashboard.getInstance().startCameraStream(robo.vision_cor.getVisionPortal(), 30);
        }
    }

    @Override
    public void loop() {
        robo.atualizarServoPorCor(robo.novoCiclo);
        robo.motor_in.setPower(1
        );
        if (gamepad1.right_bumper) {
            robo.novoCiclo = true;
        }
        telemetry.addData("Azul", robo.vision_cor.getBluePixels());
        telemetry.addData("Vermelho", robo.vision_cor.getRedPixels());
        telemetry.addData("Amarelo", robo.vision_cor.getYellowPixels());
        telemetry.addData("Estado", robo.getEstadoAtual());
        telemetry.addData("Cor", robo.vision_cor.getDetectedColor());
        telemetry.update();
    }
}
