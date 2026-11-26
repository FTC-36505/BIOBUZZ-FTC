package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.math.Pose;

/** Poses de partida do robô (mesmo referencial dos autônomos). Usada pelo auto e pelo TeleOp. */
public class Posicoes {

    // VERMELHA (heading 180)
    static final Pose VERM_LADO_NECTAR = new Pose(61.8, 8.4, Math.toRadians(180));   // lado da hive onde os nectars vermelhos começam
    static final Pose VERM_OUTRO_LADO  = new Pose(61.8, 133.1, Math.toRadians(180)); // outro lado da hive vermelha

    // AZUL (heading 0)
    static final Pose AZUL_LADO_NECTAR = new Pose(79.2, 132.9, Math.toRadians(0));   // lado da hive onde os nectars azuis começam
    static final Pose AZUL_OUTRO_LADO  = new Pose(79.2, 8.4, Math.toRadians(0));     // outro lado da hive azul

    /** lado: 0 = lado do nectar, 1 = outro lado */
    public static Pose partida(boolean azul, int lado) {
        if (azul) return lado == 0 ? AZUL_LADO_NECTAR : AZUL_OUTRO_LADO;
        return lado == 0 ? VERM_LADO_NECTAR : VERM_OUTRO_LADO;
    }

    /** Heading que conta como "frente do campo" no field centric: 0 para azul, 180 para vermelha. */
    public static double frenteDoCampo(boolean azul) {
        return azul ? 0 : Math.PI;
    }
}