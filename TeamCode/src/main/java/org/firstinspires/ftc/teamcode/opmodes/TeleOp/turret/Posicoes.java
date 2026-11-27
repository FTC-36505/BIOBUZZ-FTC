package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.math.Pose;

/** Poses de partida do robô (mesmo referencial dos autônomos). Usada pelo auto e pelo TeleOp. */
public class Posicoes {

    // ---- Partidas dos autônomos (mantidas) ----
    // VERMELHA (heading 180)
    static final Pose VERM_LADO_NECTAR = new Pose(61.8, 8.4, Math.toRadians(180));
    static final Pose VERM_OUTRO_LADO  = new Pose(61.8, 133.1, Math.toRadians(180));

    // AZUL (heading 0)
    static final Pose AZUL_LADO_NECTAR = new Pose(79.2, 132.9, Math.toRadians(0));
    static final Pose AZUL_OUTRO_LADO  = new Pose(79.2, 8.4, Math.toRadians(0));

    // ---- Pontos de RESET do TeleOp (canto da arena) ----
    public static final Pose RESET_VERMELHO = new Pose(9.5, 9.0, Math.toRadians(90));
    public static final Pose RESET_AZUL     = new Pose(132.7, 132.7, Math.toRadians(270));

    /** lado: 0 = lado do nectar, 1 = outro lado */
    public static Pose partida(boolean azul, int lado) {
        if (azul) return lado == 0 ? AZUL_LADO_NECTAR : AZUL_OUTRO_LADO;
        return lado == 0 ? VERM_LADO_NECTAR : VERM_OUTRO_LADO;
    }

    /** Ponto de reset do TeleOp (canto da arena). */
    public static Pose reset(boolean azul) {
        return azul ? RESET_AZUL : RESET_VERMELHO;
    }

    /** Heading que conta como "frente do campo" no field centric: o mesmo do reset. */
    public static double frenteDoCampo(boolean azul) {
        return reset(azul).heading();
    }
}