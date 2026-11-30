package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import static org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaConstantes.*;

import com.qualcomm.robotcore.util.Range;

/**
 * Controle da torreta: P + D + I (só perto do alvo) + kS (atrito) + kV (acompanha o alvo em movimento).
 * Todos os ângulos em RADIANOS.
 */
public class TorretaControlador {

    private double integral = 0;
    private double feedforward = 0;
    private double inicioTrava = Double.NaN;

    public void resetar() {
        integral = 0;
        inicioTrava = Double.NaN;
    }

    /**
     * @param angulo     ângulo atual (rad)
     * @param meta       ângulo desejado (rad)
     * @param velocidade velocidade atual da torreta (rad/s)
     * @param taxaMeta   velocidade com que a meta está se movendo (rad/s), 0 se for fixa
     * @param dt         tempo desde o último ciclo (s)
     */
    public double calcular(double angulo, double meta, double velocidade, double taxaMeta, double dt) {
        double erro = meta - angulo;

        // P + D (o D usa a velocidade do erro = velocidade da meta - velocidade da torreta)
        double saida = KP * erro + KD * (taxaMeta - velocidade);
        saida += potenciaIntegral(erro, dt);

        feedforward = KV * taxaMeta;
        saida += feedforward;

        if (Math.abs(erro) > Math.toRadians(ZONA_MORTA_GRAUS)) saida += KS * Math.signum(erro);
        saida = Range.clip(saida, -POTENCIA_MAX, POTENCIA_MAX);

        // nunca empurra contra o limite
        if ((angulo >= maximo() && saida > 0) || (angulo <= minimo() && saida < 0)) saida = 0;
        return saida;
    }

    private double potenciaIntegral(double erro, double dt) {
        if (Math.abs(erro) > Math.toRadians(I_ZONA_GRAUS)) {
            integral = 0;
        } else if (Math.abs(erro) > Math.toRadians(ZONA_MORTA_GRAUS) && KI > 0) {
            double limite = I_MAX_POTENCIA / KI;
            integral = Range.clip(integral + erro * dt, -limite, limite);
        }
        return KI * integral;
    }

    /** true se está empurrando sem se mover por tempo demais (torreta travada). */
    public boolean travada(double saida, double erro, double velocidade, double agora) {
        if (!empurrandoSemMover(saida, erro, velocidade)) {
            inicioTrava = Double.NaN;
            return false;
        }
        if (Double.isNaN(inicioTrava)) {
            inicioTrava = agora;
            return false;
        }
        return agora - inicioTrava >= TRAVA_TEMPO_S;
    }

    private static boolean empurrandoSemMover(double saida, double erro, double velocidade) {
        return Math.abs(saida) >= TRAVA_POTENCIA_MIN
                && Math.abs(erro) > Math.toRadians(TOLERANCIA_GRAUS)
                && Math.abs(velocidade) < Math.toRadians(TRAVA_VEL_GRAUS_S);
    }

    public static double minimo() {
        return Math.toRadians(LIMITE_MIN_GRAUS);
    }

    public static double maximo() {
        return Math.toRadians(LIMITE_MAX_GRAUS);
    }

    public static boolean dentroDosLimites(double angulo) {
        return angulo >= minimo() && angulo <= maximo();
    }

    public double getFeedforward() {
        return feedforward;
    }

    public double getPotenciaIntegral() {
        return KI * integral;
    }
}
