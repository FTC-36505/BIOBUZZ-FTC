package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {

    DcMotor intakeEx; // motor do intake externo;
    boolean ligado = false; // verifica se foi pressionado o A do controle;
    int lg = 1; // variavel que se for par ela liga o intake;

    public void intak(Gamepad gamepad2) {
        if (gamepad2.a && !ligado && !gamepad2.b) lg++; // se for pressionado ele adiciona +1 a variável LG;

        ligado = gamepad2.a;

        if (gamepad2.b && lg %2 != 0) intakeEx.setPower(-1); // se o B do gamepad for pressionado ele gira ao contrario para tirar algum elemento preso

        if (lg %2 == 0) intakeEx.setPower(1); // verifica se a variavel LG é par, se for ela liga o Intake
        else intakeEx.setPower(0); // se não ela desliga o intake

        /*
        Esse codigo verifica se o A do gamepad é pressionada, se for pressionada ela
        adiciona +1 na variavel LG, e se a variavel LG for PAR ela liga o intake,
        se for impar ela desliga o intake.
        Outra funcionalidade é que se o B do gamepad ele gira o intake ao contrario para
        tirar um elemento travado eu errado de dentro do intake;
         */

    }

    public void inin(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");   // hardwareMap para reconhecer ele no robo;
        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);  //gira o intake ao contrario normalmente para evitar usar setPower negativo toda hora;
    }

    public void roda(Gamepad gamepad2) {
        intak(gamepad2); // pega o metodo intak e coloca aqui para rodar no loop;
    }
}
