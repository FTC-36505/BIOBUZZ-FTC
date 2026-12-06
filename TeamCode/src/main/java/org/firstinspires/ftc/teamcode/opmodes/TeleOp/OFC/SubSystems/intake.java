package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
 * INTAKE EXTERNO (intakeEx) - gamepad 2
 *
 * Ordem de prioridade (a primeira que valer manda):
 *   1. B segurado OU shooter ejetando nectar inimigo -> gira ao contrário (-1)
 *   2. RIGHT_BUMPER segurado                         -> velocidade máxima (só enquanto segura)
 *   3. A ligou o intake (aperta liga, aperta desliga) -> velocidade máxima
 *   4. nada disso                                     -> parado (0)
 */
public class intake {

    public static double VEL_LIGADO = 1.0;    // ligado (A ou RB)

    DcMotor intakeEx;
    boolean ligado = false;   // ligado pelo A (liga/desliga)
    boolean aAntes = false;   // A no ciclo anterior

    public void inin(HardwareMap hardwareMap) {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    // No FullBot: intkk.roda(gamepad2, cms);
    public void roda(Gamepad gamepad2, cmShooter cms) {
        if (gamepad2.a && !aAntes) ligado = !ligado;
        aAntes = gamepad2.a;

        if (gamepad2.b || cms.isEjetando()) intakeEx.setPower(-1);
        else if (gamepad2.right_bumper || ligado) intakeEx.setPower(VEL_LIGADO);
        else intakeEx.setPower(0);
    }
}