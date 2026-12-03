package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import static org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaConstantes.*;

import com.qualcomm.robotcore.util.Range;

/**
 * TorretaControlador
 *
 * É o "cérebro de controle" da torreta: recebe o ângulo atual e o ângulo desejado e calcula
 * QUANTA POTÊNCIA mandar para o motor. Não conhece hardware nenhum (só faz contas),
 * por isso é fácil de testar e de ajustar.
 *
 * A potência final é a soma de cinco termos:
 *
 *   saida = kP * erro                      -> P: quanto maior o erro, mais potência
 *         + kD * (taxaMeta - velocidade)   -> D: freia quando a torreta chega rápido demais (evita oscilar)
 *         + kI * integral do erro          -> I: elimina o erro que "sobra" perto do alvo (só perto dele)
 *         + kV * taxaMeta                  -> FF (feedforward): já empurra na velocidade do alvo em movimento
 *         + kS * sinal(erro)               -> atrito: um empurrãozinho fixo para a torreta sair do lugar
 *
 * Depois a saída é limitada à POTENCIA_MAX, reduzida perto dos limites de giro (freio) e zerada
 * se estiver empurrando contra o limite (cabos).
 * Esta classe também detecta se a torreta está travada (empurrando sem se mover).
 *
 * Todos os ângulos aqui estão em RADIANOS.
 */
public class TorretaControlador {

    // Soma do erro ao longo do tempo (usada pelo termo I)
    private double integral = 0;
    // Último valor calculado do feedforward (só para consulta/telemetria)
    private double feedforward = 0;
    // Instante em que a torreta começou a ficar "empurrando sem se mover" (NaN = não está travando)
    private double inicioTrava = Double.NaN;

    // Zera a memória do controle. É chamado quando o estado da torreta muda (ex.: de MIRA para MANUAL),
    // para o acumulado antigo não atrapalhar o novo movimento.
    public void resetar() {
        integral = 0;
        inicioTrava = Double.NaN;
    }

    /**
     * Calcula a potência do motor (de -POTENCIA_MAX a +POTENCIA_MAX).
     *
     * @param angulo     ângulo atual (rad)
     * @param meta       ângulo desejado (rad)
     * @param velocidade velocidade atual da torreta (rad/s)
     * @param taxaMeta   velocidade com que a meta está se movendo (rad/s), 0 se for fixa
     * @param dt         tempo desde o último ciclo (s)
     */
    public double calcular(double angulo, double meta, double velocidade, double taxaMeta, double dt) {
        // erro = o quanto falta para chegar (positivo = precisa girar no sentido anti-horário)
        double erro = meta - angulo;

        // P + D (o D usa a velocidade do erro = velocidade da meta - velocidade da torreta)
        double saida = KP * erro + KD * (taxaMeta - velocidade);
        // soma o termo I (só tem efeito perto do alvo)
        saida += potenciaIntegral(erro, dt);

        // feedforward: se o alvo se move a "taxaMeta", já empurra nessa direção sem esperar o erro aparecer
        feedforward = KV * taxaMeta;
        saida += feedforward;

        // atrito estático: empurrãozinho na direção do erro (só se o erro for maior que a zona morta)
        if (Math.abs(erro) > Math.toRadians(ZONA_MORTA_GRAUS)) saida += KS * Math.signum(erro);
        // limita a potência máxima
        saida = Range.clip(saida, -POTENCIA_MAX, POTENCIA_MAX);

        // freio: perto do limite, a potência PARA O LADO DO LIMITE vai diminuindo
        saida = freioPertoDoLimite(angulo, saida);

        // nunca empurra contra o limite
        if ((angulo >= maximo() && saida > 0) || (angulo <= minimo() && saida < 0)) saida = 0;
        return saida;
    }

    // Nos últimos ZONA_FREIO_LIMITE_GRAUS antes do limite, o teto da potência (só no sentido do limite)
    // cai em linha reta de POTENCIA_MAX até POTENCIA_PERTO_LIMITE. Para o outro lado não muda nada.
    private static double freioPertoDoLimite(double angulo, double saida) {
        double zona = Math.toRadians(ZONA_FREIO_LIMITE_GRAUS);
        if (zona <= 0 || saida == 0) return saida;

        // quanto falta até o limite para o lado em que a potência está empurrando
        double folga = saida > 0 ? maximo() - angulo : angulo - minimo();
        double fracao = Range.clip(folga / zona, 0, 1);
        double teto = POTENCIA_PERTO_LIMITE + (POTENCIA_MAX - POTENCIA_PERTO_LIMITE) * fracao;

        return saida > 0 ? Math.min(saida, teto) : Math.max(saida, -teto);
    }

    // Termo integral com proteções: só acumula perto do alvo e tem limite de potência (anti-windup)
    private double potenciaIntegral(double erro, double dt) {
        if (Math.abs(erro) > Math.toRadians(I_ZONA_GRAUS)) {
            // longe do alvo: zera o acumulado (senão ele cresceria sem necessidade)
            integral = 0;
        } else if (Math.abs(erro) > Math.toRadians(ZONA_MORTA_GRAUS) && KI > 0) {
            // perto do alvo: acumula o erro, limitando para a potência do I não passar de I_MAX_POTENCIA
            double limite = I_MAX_POTENCIA / KI;
            integral = Range.clip(integral + erro * dt, -limite, limite);
        }
        return KI * integral;
    }

    /** true se está empurrando sem se mover por tempo demais (torreta travada). */
    public boolean travada(double saida, double erro, double velocidade, double agora) {
        if (!empurrandoSemMover(saida, erro, velocidade)) {
            // está se movendo normalmente: cancela a contagem
            inicioTrava = Double.NaN;
            return false;
        }
        if (Double.isNaN(inicioTrava)) {
            // acabou de começar a ficar parada empurrando: marca o instante
            inicioTrava = agora;
            return false;
        }
        // só considera travada depois de ficar assim por TRAVA_TEMPO_S
        return agora - inicioTrava >= TRAVA_TEMPO_S;
    }

    // Condição de travamento: potência alta + ainda longe do alvo + quase sem velocidade
    private static boolean empurrandoSemMover(double saida, double erro, double velocidade) {
        return Math.abs(saida) >= TRAVA_POTENCIA_MIN
                && Math.abs(erro) > Math.toRadians(TOLERANCIA_GRAUS)
                && Math.abs(velocidade) < Math.toRadians(TRAVA_VEL_GRAUS_S);
    }

    // Limites de giro da torreta em radianos (vêm das constantes em graus)
    public static double minimo() {
        return Math.toRadians(LIMITE_MIN_GRAUS);
    }

    public static double maximo() {
        return Math.toRadians(LIMITE_MAX_GRAUS);
    }

    // true se o ângulo está dentro do alcance físico da torreta
    public static boolean dentroDosLimites(double angulo) {
        return angulo >= minimo() && angulo <= maximo();
    }

    // Consultas para telemetria/depuração
    public double getFeedforward() {
        return feedforward;
    }

    public double getPotenciaIntegral() {
        return KI * integral;
    }
}