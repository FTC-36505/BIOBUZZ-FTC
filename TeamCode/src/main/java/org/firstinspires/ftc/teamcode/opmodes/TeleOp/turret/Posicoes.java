package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.math.Pose;

/**
 * Posicoes
 *
 * Reúne as poses (posição + direção) importantes do robô no campo e a "frente" do field centric.
 *
 * Referencial do Pedro Pathing: polegadas, campo de 141.5 x 141.5.
 *   x aumenta para a direita, y aumenta para cima.
 *   heading 0 = direita, 90 = cima, 180 = esquerda, 270 = baixo (anti-horário é positivo).
 *
 * Usada pelo auto e pelo TeleOp, para os dois usarem exatamente os mesmos números.
 * A pose é sempre a do CENTRO DO CHASSI (o centro das 4 mecanum).
 */
public class Posicoes {

    // ---- Partidas dos autônomos (todas viradas para a hive) ----
    // Cada aliança tem duas posições de partida: o lado onde ficam os nectars e o outro lado.
    // VERMELHA
    static final Pose VERM_LADO_NECTAR = new Pose(57.58, 58.53, Math.toRadians(90));
    static final Pose VERM_OUTRO_LADO  = new Pose(58.0, 83.2, Math.toRadians(270));
    // AZUL
    static final Pose AZUL_LADO_NECTAR = new Pose(84.1, 83.0, Math.toRadians(270));
    static final Pose AZUL_OUTRO_LADO  = new Pose(84.1, 58.2, Math.toRadians(90));

    // ---- Reset do TeleOp: UM ponto por aliança (canto da arena) ----
    // Serve para a odometria "descobrir" onde o robô está: o robô encosta no canto, alinhado,
    // e a pose é definida como o ponto conhecido daquele canto.
    // Medidas do robô, do centro do chassi até a borda mais externa (mm):
    //   lateral: 198 (396 / 2) | traseira: 134.9 (rente ao chassi) | frente: 230.1 (com a rampa do intake)
    static final double CAMPO_POL = 141.5;
    static final double LATERAL_POL = 198.0 / 25.4;   // 25.4 mm = 1 polegada
    static final double TRASEIRA_POL = 134.9 / 25.4;

    // VERMELHA: canto superior esquerdo, virado para baixo (270°).
    //   Lado direito do robô na parede x = 0 e traseira na parede y = 141.5.
    public static final Pose RESET_VERMELHO =
            new Pose(LATERAL_POL, CAMPO_POL - TRASEIRA_POL, Math.toRadians(270));
    // AZUL: canto inferior direito, virado para cima (90°).
    //   Lado direito do robô na parede x = 141.5 e traseira na parede y = 0.
    public static final Pose RESET_AZUL =
            new Pose(CAMPO_POL - LATERAL_POL, TRASEIRA_POL, Math.toRadians(90));

    /** lado: 0 = lado do nectar, 1 = outro lado (partidas dos autônomos) */
    public static Pose partida(boolean azul, int lado) {
        if (azul) return lado == 0 ? AZUL_LADO_NECTAR : AZUL_OUTRO_LADO;
        return lado == 0 ? VERM_LADO_NECTAR : VERM_OUTRO_LADO;
    }

    /** Ponto de reset do TeleOp (canto da arena). Um por aliança. */
    public static Pose reset(boolean azul) {
        return azul ? RESET_AZUL : RESET_VERMELHO;
    }

    // ---- FRENTE DO FIELD CENTRIC ----
    // Para onde o analógico "para frente" leva o robô NO CAMPO, não importa para onde o robô esteja virado.
    //   0 graus = para a direita do desenho do Pedro (+x) | 90 = para cima (+y)
    //   180 = para a esquerda (-x)                         | 270 = para baixo (-y)
    public static double FRENTE_VERMELHA_GRAUS = 0;     // aliança vermelha: frente = 0°
    public static double FRENTE_AZUL_GRAUS = 180;       // aliança azul: frente = 180°

    /** Frente do field centric da aliança escolhida, em radianos. */
    public static double frenteDoCampo(boolean azul) {
        return Math.toRadians(azul ? FRENTE_AZUL_GRAUS : FRENTE_VERMELHA_GRAUS);
    }
}