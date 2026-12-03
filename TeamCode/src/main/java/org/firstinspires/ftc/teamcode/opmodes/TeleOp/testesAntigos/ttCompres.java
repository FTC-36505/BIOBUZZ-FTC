package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testesAntigos;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "TT-COMP", group = "TESTE")
public class ttCompres extends OpMode {

    Servo servo;
    DcMotor shoot, intakeInterno;
    CRServo servoInterno;
    double comp;
    boolean add = false, rmv = false;
    boolean lg = false, dg = false;
    double pw = .75;


    @Override
    public void init() {

        servo = hardwareMap.get(Servo.class, "compressao");
        shoot = hardwareMap.get(DcMotor.class, "shooter");
        //intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        servoInterno = hardwareMap.get(CRServo.class, "servo-intake-interno");
        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");

        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);
        servoInterno.setDirection(DcMotorSimple.Direction.REVERSE);
        //intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !add) {
            comp += .05;
        } else if (gamepad1.dpad_down && !rmv) {
            comp -= .05;
        }
        add = gamepad1.dpad_up;
        rmv = gamepad1.dpad_down;

        if (gamepad1.a) {
            servo.setPosition(comp);
        }

        if (gamepad1.dpad_left && !lg) {
            pw += .01;
        } else if (gamepad1.dpad_right && !dg) {
            pw -= .01;
        }
        lg = gamepad1.dpad_left;
        dg = gamepad1.dpad_right;

        if (gamepad1.left_trigger >= .2) shoot.setPower(pw);
        else shoot.setPower(.3);

        if (gamepad1.y) {
            servoInterno.setPower(1);
            intakeInterno.setPower(1);
           // intakeEx.setPower(1);
        }
        else {
            servoInterno.setPower(0);
            intakeInterno.setPower(0);
            //intakeEx.setPower(0);
        }

        telemetry.addData("Comp", comp);
        telemetry.addData("Potencia", pw);
        telemetry.update();
    }
}