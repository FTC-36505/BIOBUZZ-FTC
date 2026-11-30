package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "tt-full")
public class testeFull extends OpMode {

    cmShooter cms = new cmShooter();
    intake intkk = new intake();
    testeRodas rodas = new testeRodas();
    DcMotor torreta;
    double giroTorreta;

    @Override
    public void init() {
        torreta = hardwareMap.get(DcMotor.class, "torreta");
        cms.inin(hardwareMap);
        intkk.inin(hardwareMap);
        rodas.inin(hardwareMap);
    }

    @Override
    public void loop() {

        giroTorreta = gamepad1.left_stick_x;
        torreta.setPower(giroTorreta);

        cms.roda(gamepad1);
        intkk.roda(gamepad2);
        rodas.roda(gamepad2);
        cms.telemtria(telemetry);
    }
}
