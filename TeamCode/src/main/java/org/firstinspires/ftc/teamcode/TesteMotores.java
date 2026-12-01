package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "TesteMotores")
public class TesteMotores extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor m0 = hardwareMap.dcMotor.get("motordd"); // nomes da sua configuração
        DcMotor m1 = hardwareMap.dcMotor.get("motorde");
        DcMotor m2 = hardwareMap.dcMotor.get("motortd");
        DcMotor m3 = hardwareMap.dcMotor.get("motorte");

        waitForStart();
        while (opModeIsActive()) {
            m0.setPower(gamepad1.a ? 0.3 : 0);
            m1.setPower(gamepad1.b ? 0.3 : 0);
            m2.setPower(gamepad1.x ? 0.3 : 0);
            m3.setPower(gamepad1.y ? 0.3 : 0);
            telemetry.addLine("A=m0  B=m1  X=m2  Y=m3");
            telemetry.update();
        }
    }
}