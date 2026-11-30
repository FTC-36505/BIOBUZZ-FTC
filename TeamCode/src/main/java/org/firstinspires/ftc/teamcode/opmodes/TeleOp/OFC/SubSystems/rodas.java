package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class rodas {

    DcMotor rodaFrenteDireita, rodaFrenteEsquerda, rodaTrasDireita, rodaTrasEsquerda;
    Follower follower;
    Double limiteRodas = .8;
    double offsetHeading = 0;


    public void rod(Gamepad gamepad2) {

        if (gamepad2.y) {
            offsetHeading = follower.pose().heading();
        }

        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;

        double heading = follower.pose().heading();

        double frenteCampo  = comandoLateral * Math.sin(-heading) + comandoFrente * Math.cos(-heading);
        double lateralCampo = comandoLateral * Math.cos(-heading) - comandoFrente * Math.sin(-heading);
        lateralCampo *= 1.1;

        double maior = Math.max(1.0,
                Math.abs(frenteCampo) + Math.abs(lateralCampo) + Math.abs(comandoGiro));

        if (gamepad2.left_bumper) {
            rodaFrenteEsquerda.setPower((frenteCampo + lateralCampo + comandoGiro) / maior * limiteRodas);
            rodaFrenteDireita.setPower((frenteCampo - lateralCampo - comandoGiro) / maior * limiteRodas);
            rodaTrasEsquerda.setPower((frenteCampo - lateralCampo + comandoGiro) / maior * limiteRodas);
            rodaTrasDireita.setPower((frenteCampo + lateralCampo - comandoGiro) / maior * limiteRodas);
        }

        else {
            rodaFrenteEsquerda.setPower((frenteCampo + lateralCampo + comandoGiro) / maior);
            rodaFrenteDireita.setPower((frenteCampo - lateralCampo - comandoGiro) / maior);
            rodaTrasEsquerda.setPower((frenteCampo - lateralCampo + comandoGiro) / maior);
            rodaTrasDireita.setPower((frenteCampo + lateralCampo - comandoGiro) / maior);
        }

    }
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
        rod(gamepad2);
        follower.update();
    }
}
