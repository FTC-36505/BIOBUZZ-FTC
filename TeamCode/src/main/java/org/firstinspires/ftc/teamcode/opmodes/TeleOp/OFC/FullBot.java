package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.cmShooter;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.intake;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaTeleOp;

@TeleOp(name = "FullBot", group = "Tuning")
public class FullBot extends TorretaTeleOp {

    cmShooter cms = new cmShooter();
    intake intkk = new intake();

    @Override
    public void init() {
        super.init();
        cms.inin(hardwareMap);
        intkk.inin(hardwareMap);
    }

    @Override
    protected void subsistemas() {
        cms.roda(gamepad1);
        intkk.roda(gamepad2);
    }

    @Override
    protected void telemetriaExtra() {
        cms.telemtria(telemetry);
    }
}