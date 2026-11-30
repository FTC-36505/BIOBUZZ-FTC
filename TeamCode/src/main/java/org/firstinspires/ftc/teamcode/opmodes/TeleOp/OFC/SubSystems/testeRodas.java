package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class testeRodas {
    DcMotor rodaFrenteDireita, rodaFrenteEsquerda, rodaTrasDireita, rodaTrasEsquerda;
    Double limiteRodas = .8;

    public void inin(HardwareMap hardwareMap) {
        rodaFrenteDireita = hardwareMap.get(DcMotor.class, "F-D");
        rodaFrenteEsquerda = hardwareMap.get(DcMotor.class, "F-E");
        rodaTrasDireita = hardwareMap.get(DcMotor.class, "T-D");
        rodaTrasEsquerda = hardwareMap.get(DcMotor.class, "T-E");

        rodaFrenteEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaFrenteDireita.setDirection(DcMotorSimple.Direction.REVERSE);
        rodaTrasEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaTrasDireita.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void roda(Gamepad gamepad2) {
        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;

        if (gamepad2.left_bumper) {
            rodaFrenteEsquerda.setPower(comandoFrente + comandoLateral + comandoGiro * limiteRodas);
            rodaFrenteDireita.setPower(comandoFrente - comandoLateral - comandoGiro * limiteRodas);
            rodaTrasEsquerda.setPower(comandoFrente - comandoLateral + comandoGiro * limiteRodas);
            rodaTrasDireita.setPower(comandoFrente + comandoLateral - comandoGiro * limiteRodas);
        }

        else {
            rodaFrenteEsquerda.setPower(comandoFrente + comandoLateral + comandoGiro);
            rodaFrenteDireita.setPower(comandoFrente - comandoLateral - comandoGiro);
            rodaTrasEsquerda.setPower(comandoFrente - comandoLateral + comandoGiro);
            rodaTrasDireita.setPower(comandoFrente + comandoLateral - comandoGiro);
        }
    }
}
