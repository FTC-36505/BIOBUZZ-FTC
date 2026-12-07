package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.GoiabaPreta.subsystemsLascou;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
 * VERSÃO RESERVA do intake externo. GAMEPAD 2:
 *   B segurado (ou shooter ejetando) = ao contrário
 *   RB segurado                      = puxa (só enquanto segura)
 *   A                                = liga / desliga
 *   nada                             = parado
 */
public class lascou_intake {

    DcMotor intakeEx;
    boolean ligado = false;
    boolean aAntes = false;

    public void iniciar(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void rodar(Gamepad gamepad2, boolean ejetando) {
        if (gamepad2.a && !aAntes) ligado = !ligado;
        aAntes = gamepad2.a;

        if (gamepad2.b || ejetando) intakeEx.setPower(-1);
        else if (gamepad2.right_bumper || ligado) intakeEx.setPower(1);
        else intakeEx.setPower(0);
    }
}