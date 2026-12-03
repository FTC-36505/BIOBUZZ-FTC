package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {

    DcMotor intakeEx; // motor do intake externo;
    boolean ligado = false; // verifica se foi pressionado o A do controle;
    int lg = 1; // variavel que se for par ela liga o intake;

    /*
        Esse codigo verifica se o A do gamepad é pressionada, se for pressionada ela
        adiciona +1 na variavel LG, e se a variavel LG for PAR ela liga o intake,
        se for impar ela desliga o intake.
        Outra funcionalidade é que se o B do gamepad ele gira o intake ao contrario para
        tirar um elemento travado eu errado de dentro do intake;
        E quando o cmShooter estiver ejetando um nectar inimigo (ejetar = true), o intake
        também gira ao contrario, junto com o resto. Quando a ejeção acaba, ele volta
        a ficar como estava antes (ligado ou desligado).
         */

    public void intak(Gamepad gamepad2, boolean ejetar) {
        if (gamepad2.a && !ligado && !gamepad2.b) {
            lg++;
        }
        ligado = gamepad2.a;

        if (gamepad2.b || ejetar) {
            // Prioridade máxima: segurando B OU o shooter ejetando, gira ao contrário (mesmo se estava ligado)
            intakeEx.setPower(-1);
        }
        else if (lg % 2 == 0) {
            // Se não está ejetando e lg for par, puxa normal
            intakeEx.setPower(1);
        }
        else {
            // Caso contrário, desliga
            intakeEx.setPower(0);
        }
    }

    public void inin(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");   // hardwareMap para reconhecer ele no robo;
        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);  //gira o intake ao contrario normalmente para evitar usar setPower negativo toda hora;
    }

    // ejetar = true quando o cmShooter está ejetando (o FullBot passa cms.isEjetando())
    public void roda(Gamepad gamepad2, boolean ejetar) {
        intak(gamepad2, ejetar); // pega o metodo intak e coloca aqui para rodar no loop;
    }
}