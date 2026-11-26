package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "tt-intake")
public class intake extends OpMode {
    DcMotor intake;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake-externo");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {

        if (gamepad1.a) intake.setPower(1);
        else if (gamepad1.y) intake.setPower(-1);
        else if (gamepad1.b) intake.setPower(0);
    }
}
