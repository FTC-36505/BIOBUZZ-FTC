package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.GoiabaPreta;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.GoiabaPreta.subsystemsLascou.lascou_cmShooter;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.GoiabaPreta.subsystemsLascou.lascou_intake;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaTeleOp;

/*
 * VERSÃO RESERVA do FullBot.
 * A torreta, as rodas e a pose vêm da TorretaTeleOp (IGUAL ao FullBot normal).
 * Aqui só entram o shooter e o intake da versão reserva.
 */
@TeleOp(name = "FullBot_GOIABA-PRETA", group = "Reserva")
public class lascou_FullBot extends TorretaTeleOp {

    lascou_cmShooter shooter = new lascou_cmShooter();
    lascou_intake intake = new lascou_intake();

    @Override
    public void init() {
        super.init();                 // torreta, rodas e pose do auto
        shooter.iniciar(hardwareMap);
        intake.iniciar(hardwareMap);
    }

    @Override
    protected void subsistemas() {
        shooter.rodar(gamepad1, azul);
        intake.rodar(gamepad2, shooter.isEjetando());
    }

    @Override
    protected void telemetriaExtra() {
        shooter.telemetria(telemetry);
    }
}