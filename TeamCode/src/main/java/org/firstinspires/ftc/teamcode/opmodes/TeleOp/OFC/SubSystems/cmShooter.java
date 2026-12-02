package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class cmShooter {

    DcMotor shoot, intakeInterno;
    CRServo servoInterno;
    Servo compressao;
    NormalizedColorSensor sensor;

    ElapsedTime time = new ElapsedTime();
    ElapsedTime timeEjetar = new ElapsedTime();

    double pw = .75;
    boolean lg = false;
    boolean ejetando = false;

    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;

    public void detectColor() {
        isVermelho = false;
        isAzul = false;
        isAmarelo = false;

        NormalizedRGBA colors = sensor.getNormalizedColors();
        float soma = colors.red + colors.green + colors.blue;

        if (soma > 0.04f) {
            float propR = colors.red / soma;
            float propG = colors.green / soma;
            float propB = colors.blue / soma;

            if (propB > propR && propB > propG && propB > 0.40f) {
                isAzul = true;
            } else if (propR > propB && propR > (propG * 1.45f)) {
                isVermelho = true;
            } else if (propR > propB && propG > propB && (propR + propG) > 0.72f) {
                isAmarelo = true;
            }
        }
    }

    // Recebe 'aliancaAzul' direto da chamada externa
    public void alterarComp(Gamepad gamepad1, boolean aliancaAzul) {
        if (gamepad1.right_bumper) {
            shoot.setPower(pw);
        } else {
            shoot.setPower(0);
        }

        boolean nectarAlianca = aliancaAzul ? isAzul : isVermelho;
        boolean nectarInimigo = aliancaAzul ? isVermelho : isAzul;

        if (nectarInimigo && !ejetando) {
            ejetando = true;
            timeEjetar.reset();
        }

        if (ejetando) {
            compressao.setPosition(.0);
            intakeInterno.setPower(-1);
            servoInterno.setPower(-1);

            if (timeEjetar.seconds() >= 1.5) {
                ejetando = false;
            }
        }
        else if (gamepad1.a) {
            if (!lg) {
                time.reset();
                lg = true;
            }

            if (nectarAlianca) {
                compressao.setPosition(.45);
            } else {
                compressao.setPosition(.15);
            }

            if (time.seconds() >= 1.0) {
                intakeInterno.setPower(1);
                servoInterno.setPower(1);
            } else {
                intakeInterno.setPower(.3);
                servoInterno.setPower(.3);
            }
        }
        else if (gamepad1.right_stick_button) {
            compressao.setPosition(.45);
        }
        else {
            lg = false;
            intakeInterno.setPower(.3);
            servoInterno.setPower(.3);
            compressao.setPosition(.0);
        }
    }

    public void telemtria(Telemetry telemetry) {
        telemetry.addData("Potencia", pw);
        telemetry.addData("NectarVermelho", isVermelho);
        telemetry.addData("NectarAzul", isAzul);
        telemetry.addData("Polem", isAmarelo);
        telemetry.addData("Ejetando", ejetando);
    }

    public void inin(HardwareMap hardwareMap) {
        shoot = hardwareMap.get(DcMotor.class, "shooter");

        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        servoInterno = hardwareMap.get(CRServo.class, "servo-intake-interno");
        servoInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        compressao = hardwareMap.get(Servo.class, "compressao");
        compressao.setPosition(.15);

        time.reset();
        timeEjetar.reset();

        sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }
        sensor.setGain(8.0f);
    }

    // No TeleOp, você chama passando a booleana da classe da torreta
    public void roda(Gamepad gamepad2, boolean aliancaAzul) {
        detectColor();
        alterarComp(gamepad2, aliancaAzul);
    }
}