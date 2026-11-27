package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {

    DcMotor intakeEx;

    public void intak(Gamepad gamepad1) {
        if (gamepad1.right_bumper) intakeEx.setPower(1);
        else if (gamepad1.a) intakeEx.setPower(-1);
        else if (gamepad1.b) intakeEx.setPower(0);
    }

    public void inin(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
    }

    public void roda(Gamepad gamepad1) {
        intak(gamepad1);
    }
}
