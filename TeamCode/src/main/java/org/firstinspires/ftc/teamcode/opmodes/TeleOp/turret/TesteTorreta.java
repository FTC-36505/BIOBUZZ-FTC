package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TesteTorreta
 *
 * Teste rápido para conferir se o MOTOR e o ENCODER da torreta concordam, ANTES de usar a mira.
 * Não usa odometria nem controle: só manda uma potência baixa enquanto você segura o D-pad.
 *
 * COMO FAZER:
 *   1. Vire a torreta para a FRENTE do robô e aperte Y (zero). O ângulo deve mostrar 0.
 *   2. Segure D-pad ← (esquerda) e olhe o robô DE CIMA:
 *        a torreta deve girar para a ESQUERDA (anti-horário) e o ângulo deve SUBIR (+).
 *   3. Segure D-pad → : deve girar para a DIREITA e o ângulo deve DESCER (-).
 *
 * O QUE FAZER COM O RESULTADO (D-pad ←):
 *   gira p/ ESQUERDA e ângulo SOBE   -> tudo certo, não mude nada
 *   gira p/ DIREITA  e ângulo DESCE  -> MOTOR_INVERTIDO = !MOTOR_INVERTIDO
 *   gira p/ ESQUERDA e ângulo DESCE  -> ENCODER_INVERTIDO = !ENCODER_INVERTIDO
 *   gira p/ DIREITA  e ângulo SOBE   -> troque os DOIS
 *   ângulo NÃO MUDA                  -> cabo do encoder solto ou na porta errada
 *                                       (precisa estar na MESMA porta do motor "torreta")
 *   (depois de mudar, mande o código de novo e repita o teste)
 *
 * Também dá para ver se a conta de graus bate: gire 90° e veja se mostra ~90.
 * Segurança: pelo encoder, não empurra além de 150° para nenhum lado. Se algo parecer errado, SOLTE o D-pad.
 */
@TeleOp(name = "Teste Torreta", group = "Torreta")
public class TesteTorreta extends OpMode {

    static final double POTENCIA_TESTE = 0.25;
    static final double LIMITE_TESTE_GRAUS = 150;

    TorretaMotor torreta;

    @Override
    public void init() {
        torreta = new TorretaMotor(hardwareMap);
    }

    @Override
    public void init_loop() {
        testar(false);   // no INIT a torreta não se mexe
    }

    @Override
    public void loop() {
        testar(true);
    }

    void testar(boolean podeMover) {
        if (gamepad1.y) torreta.zerarAqui();
        torreta.lerEncoder();

        // só mexe depois do PLAY
        double p = 0;
        if (podeMover && gamepad1.dpad_left) p = POTENCIA_TESTE;    // + = esquerda (anti-horário) se estiver tudo certo
        if (podeMover && gamepad1.dpad_right) p = -POTENCIA_TESTE;

        double graus = Math.toDegrees(torreta.getAngulo());
        if (torreta.isZeroValido()
                && ((graus > LIMITE_TESTE_GRAUS && p > 0) || (graus < -LIMITE_TESTE_GRAUS && p < 0))) {
            p = 0;
        }
        torreta.potenciaDireta(p);

        telemetry.addLine("Y = zero (torreta p/ frente) | segure D-pad ← ou →  (só depois do PLAY)");
        telemetry.addData("Zero", torreta.isZeroValido() ? "OK" : "FALTA: vire p/ frente e aperte Y");
        telemetry.addData("Ângulo", "%.1f°", graus);
        telemetry.addData("Ticks", "%.0f", torreta.getTicks());
        telemetry.addData("Potência", "%.2f", p);
        telemetry.addLine("Certo: ← gira p/ ESQUERDA e o ângulo SOBE");
        telemetry.update();
    }

    @Override
    public void stop() {
        torreta.parar();
    }
}