package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {

    DcMotor intakeEx;

    public void intak(Gamepad gamepad2) {
        if (gamepad2.right_bumper) intakeEx.setPower(1);
        else if (gamepad2.a) intakeEx.setPower(-1);
        else if (gamepad2.b) intakeEx.setPower(0);
    }

    public void inin(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void roda(Gamepad gamepad2) {

        intak(gamepad2);
    }
}
