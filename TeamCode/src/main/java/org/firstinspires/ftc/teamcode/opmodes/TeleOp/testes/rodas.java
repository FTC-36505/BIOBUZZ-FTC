package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Rodas-Reuniao")
public class rodas extends OpMode {
    DcMotor fd, fe, td, te;
    DcMotor torreta;

    public void rd() {
        double cmfrete = -gamepad1.left_stick_y;
        double cmlado = gamepad1.left_stick_x;
        double cmgiro = gamepad1.right_stick_x;
        double limite = .6;

        double pwFe = cmfrete + cmlado + cmgiro;
        double pwFd = cmfrete - cmlado - cmgiro;
        double pwTe = cmfrete - cmlado + cmgiro;
        double pwTd = cmfrete + cmlado - cmgiro;

        fd.setPower(pwFd * limite);
        fe.setPower(pwFe * limite);
        td.setPower(pwTd * limite);
        te.setPower(pwTe * limite);
    }

    public void tr() {
        double gr = gamepad2.left_stick_x;

        torreta.setPower(gr);
    }

    @Override
    public void init() {
        fd = hardwareMap.get(DcMotor.class, "F-D");
        fe = hardwareMap.get(DcMotor.class, "F-E");
        td = hardwareMap.get(DcMotor.class, "T-D");
        te = hardwareMap.get(DcMotor.class, "T-E");

        fd.setDirection(DcMotorSimple.Direction.REVERSE);
        fe.setDirection(DcMotorSimple.Direction.REVERSE);

        fd.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fe.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        td.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        te.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        torreta = hardwareMap.get(DcMotor.class, "torreta");
        torreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        rd();
        tr();
    }
}
