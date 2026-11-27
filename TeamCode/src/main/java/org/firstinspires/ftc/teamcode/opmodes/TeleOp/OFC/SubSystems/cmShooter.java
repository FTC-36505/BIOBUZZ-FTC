package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class cmShooter {

    DcMotor shoot, intakeInterno;
    CRServo servoInterno;
    Servo compressao;

    double pw = .75;
    boolean add = false, rmv = false;

    public void shooter(Gamepad gamepad2) {
        if (gamepad2.dpad_up && !add) pw += .05;
        else if (gamepad2.dpad_down && !rmv) pw -= .05;

        add = gamepad2.dpad_up;
        rmv = gamepad2.dpad_down;

        if (gamepad2.right_bumper) shoot.setPower(pw);
        else shoot.setPower(.3);
    }

    public void cmShoot(Gamepad gamepad2) {
        if (gamepad2.a) {
            intakeInterno.setPower(1);
            servoInterno.setPower(-1);
            compressao.setPosition(.45);
        } else if (gamepad2.b) {
            intakeInterno.setPower(-1);
            servoInterno.setPower(1);
        }
        else {
            intakeInterno.setPower(.2);
            servoInterno.setPower(-.2);
            compressao.setPosition(.2);
        }
    }

    public void telemtria(Telemetry telemetry) {
        telemetry.addData("Potencia", pw);
    }

    public void inin(HardwareMap hardwareMap) {

        shoot = hardwareMap.get(DcMotor.class, "shooter");

        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        servoInterno = hardwareMap.get(CRServo.class, "servo-intake-interno");

        compressao = hardwareMap.get(Servo.class, "compressao");
        compressao.setPosition(.2);
    }

    public void roda(Gamepad gamepad2) {
        shooter(gamepad2);
        cmShoot(gamepad2);
    }
}
