package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
public class videoLara extends OpMode {

    DcMotor fd, fe, td, te, tr;


    public void rodar() {
        double cf = -gamepad1.left_stick_y;
        double cl = gamepad1.left_stick_x;
        double gr = gamepad1.right_stick_x;

        double pfe = cf + cl + gr;
        double pfd = cf - cl - gr;
        double pte = cf - cl + gr;
        double ptd = cf + cl - gr;

        fd.setPower(pfd);
        fe.setPower(pfe);
        td.setPower(ptd);
        te.setPower(pte);
    }

    @Override
    public void init() {
        fd = hardwareMap.get(DcMotor.class, "F-D");
        fe = hardwareMap.get(DcMotor.class, "F-E");
        td = hardwareMap.get(DcMotor.class, "T-D");
        te = hardwareMap.get(DcMotor.class, "T-E");
        tr = hardwareMap.get(DcMotor.class, "torreta");

        fd.setDirection(DcMotorSimple.Direction.REVERSE);
        td.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        double ptr = gamepad2.right_stick_x;
        tr.setPower(ptr);

        rodar();
    }


}
