package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.opmodes.Configuracao;

/*
 * SERVOS DA FLOWER (direita e esquerda): pegam o que fica na flower.
 *
 *   ativar(true)  -> os dois vão para SERVO_FLOWER_ATIVO   (1)
 *   ativar(false) -> os dois voltam para SERVO_FLOWER_REPOUSO (0)
 *
 * Usado no TeleOp (enquanto segura o RB do gamepad 2) e nos autos red-2 / Blue-2
 * (do começo do pegaFlower até o fim do saiFlower).
 *
 * SEGURANÇA: se Configuracao.SERVOS_FLOWER = false, ou se os servos não estiverem na configuração
 * do robô (nomes errados ou ainda não montados), a classe simplesmente não faz nada (não trava o robô).
 */
public class ServosFlower {

    private Servo direita, esquerda;
    private Boolean ultimo = null;   // última posição mandada (só manda de novo quando muda)

    public ServosFlower(HardwareMap hardwareMap) {
        if (!Configuracao.SERVOS_FLOWER) return;
        try {
            direita = hardwareMap.get(Servo.class, Configuracao.NOME_SERVO_FLOWER_DIREITA);
            esquerda = hardwareMap.get(Servo.class, Configuracao.NOME_SERVO_FLOWER_ESQUERDA);
        } catch (Exception e) {
            direita = null;   // não achou os servos na configuração: fica desligado
            esquerda = null;
        }
    }

    /** true = posição de pegar (ATIVO) | false = posição de repouso. */
    public void ativar(boolean ativo) {
        if (direita == null || esquerda == null) return;
        if (ultimo != null && ultimo == ativo) return;
        ultimo = ativo;

        double p = ativo ? Configuracao.SERVO_FLOWER_ATIVO : Configuracao.SERVO_FLOWER_REPOUSO;
        direita.setPosition(p);
        // se o servo da esquerda estiver montado espelhado, ele precisa da posição invertida
        esquerda.setPosition(Configuracao.INVERTER_SERVO_FLOWER_ESQUERDA ? 1 - p : p);
    }
}