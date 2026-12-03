package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

/**
 * TorretaAlvos
 *
 * Guarda as coordenadas dos pontos de mira no campo e decide qual deles a torreta deve mirar.
 *
 * Cada aliança tem dois alvos:
 *   ponto 0 = nectar
 *   ponto 1 = outro lado da hive
 *
 * As coordenadas estão no referencial do Pedro Pathing (polegadas, campo de 141.5 x 141.5):
 * x aumenta para a direita e y aumenta para cima. Foram medidas com os próprios pods de odometria,
 * para ficarem na mesma "régua" da pose do robô.
 */
public class TorretaAlvos {

    // Alvos da aliança AZUL (x, y)
    public static double AZUL_NECTAR_X = 84.55, AZUL_NECTAR_Y = 82.25;
    public static double AZUL_HIVE_X = 84.02, AZUL_HIVE_Y = 57.31;
    // Alvos da aliança VERMELHA (x, y)
    public static double VERM_NECTAR_X = 57.13, VERM_NECTAR_Y = 58.72;
    public static double VERM_HIVE_X = 57.48, VERM_HIVE_Y = 84.37;

    // Na escolha automática, só troca de alvo se o outro for pelo menos isso mais perto (evita ficar alternando)
    // Esse tipo de folga se chama "histerese".
    public static double HISTERESE_POL = 6;

    /** Retorna {x, y} do alvo. */
    public static double[] alvo(boolean azul, int ponto) {
        // aliança azul: devolve o nectar (ponto 0) ou a hive (ponto 1) do lado azul
        if (azul) {
            return ponto == 0 ? new double[]{AZUL_NECTAR_X, AZUL_NECTAR_Y}
                    : new double[]{AZUL_HIVE_X, AZUL_HIVE_Y};
        }
        // aliança vermelha: mesma lógica com os pontos vermelhos
        return ponto == 0 ? new double[]{VERM_NECTAR_X, VERM_NECTAR_Y}
                : new double[]{VERM_HIVE_X, VERM_HIVE_Y};
    }

    /**
     * Escolha automática: o alvo da aliança que está mais perto do robô.
     * Troca só quando o outro é mais perto por mais que HISTERESE_POL.
     * Passe atual = -1 na primeira vez: aí escolhe simplesmente o mais perto, sem histerese.
     */
    public static int maisProximo(boolean azul, double x, double y, int atual) {
        double[] a0 = alvo(azul, 0);
        double[] a1 = alvo(azul, 1);
        // distância em linha reta do robô até cada alvo (teorema de Pitágoras)
        double d0 = Math.hypot(a0[0] - x, a0[1] - y);
        double d1 = Math.hypot(a1[0] - x, a1[1] - y);

        // primeira escolha (ainda não tem alvo): pega o mais perto
        if (atual != 0 && atual != 1) return d0 <= d1 ? 0 : 1;

        // só troca se o outro alvo estiver mais perto do que o atual por mais de HISTERESE_POL
        if (atual == 0 && d1 + HISTERESE_POL < d0) return 1;
        if (atual == 1 && d0 + HISTERESE_POL < d1) return 0;
        // senão continua no mesmo
        return atual;
    }
}