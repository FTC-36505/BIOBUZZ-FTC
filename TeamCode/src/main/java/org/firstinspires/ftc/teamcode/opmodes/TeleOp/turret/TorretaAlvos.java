package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

/**
 * Pontos de mira (polegadas) e a escolha do alvo.
 * ponto 0 = nectar, ponto 1 = outro lado da hive.
 */
public class TorretaAlvos {

    public static double AZUL_NECTAR_X = 84.55, AZUL_NECTAR_Y = 82.25;
    public static double AZUL_HIVE_X = 84.02, AZUL_HIVE_Y = 57.31;
    public static double VERM_NECTAR_X = 57.13, VERM_NECTAR_Y = 58.72;
    public static double VERM_HIVE_X = 57.48, VERM_HIVE_Y = 84.37;

    // Na escolha automática, só troca de alvo se o outro for pelo menos isso mais perto (evita ficar alternando)
    public static double HISTERESE_POL = 6;

    /** Retorna {x, y} do alvo. */
    public static double[] alvo(boolean azul, int ponto) {
        if (azul) {
            return ponto == 0 ? new double[]{AZUL_NECTAR_X, AZUL_NECTAR_Y}
                    : new double[]{AZUL_HIVE_X, AZUL_HIVE_Y};
        }
        return ponto == 0 ? new double[]{VERM_NECTAR_X, VERM_NECTAR_Y}
                : new double[]{VERM_HIVE_X, VERM_HIVE_Y};
    }

    /**
     * Escolha automática: o alvo da aliança que está mais perto do robô.
     * Troca só quando o outro é mais perto por mais que HISTERESE_POL.
     * (Se a regra do jogo for diferente, é só mudar aqui.)
     */
    public static int maisProximo(boolean azul, double x, double y, int atual) {
        double[] a0 = alvo(azul, 0);
        double[] a1 = alvo(azul, 1);
        double d0 = Math.hypot(a0[0] - x, a0[1] - y);
        double d1 = Math.hypot(a1[0] - x, a1[1] - y);

        if (atual == 0 && d1 + HISTERESE_POL < d0) return 1;
        if (atual == 1 && d0 + HISTERESE_POL < d1) return 0;
        return atual;
    }
}