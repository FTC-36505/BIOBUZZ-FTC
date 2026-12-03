package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
public class intake extends LinearOpMode {

    DcMotor intake_externo;
    DcMotor intake_interno;

    DcMotor lancador;
    CRServo crServo_interno;

    @Override
    public void runOpMode() throws InterruptedException {
        intake_externo = hardwareMap.get(DcMotor.class, "intake_externo");
        intake_interno = hardwareMap.get(DcMotor.class, "intake_interno");
        lancador = hardwareMap.get(DcMotor.class, "lancador");
        crServo_interno = hardwareMap.get(CRServo.class, "crServo_interno");

        intake_interno.setDirection(DcMotorSimple.Direction.REVERSE);
        intake_externo.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        while(opModeIsActive()){
            if(gamepad1.b){
                intake_externo.setPower(1);
                intake_interno.setPower(1);
            } else{
                intake_externo.setPower(0);
                intake_interno.setPower(0);
            ;}

            if(gamepad1.right_trigger > 0.1){
                crServo_interno.setPower(1);
                lancador.setPower(gamepad1.right_trigger);
            } else {
                crServo_interno.setPower(0);
                lancador.setPower(0);
            }
        }
    }
}
