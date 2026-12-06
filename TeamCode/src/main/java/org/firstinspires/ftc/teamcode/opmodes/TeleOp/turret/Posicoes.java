package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * Posicoes
 *
 * Reúne as poses (posição + direção) de PARTIDA dos autos (Red-1, red-2, Red-Park, Blue-1, Blue-2, Blue-Park), o RESET NO CANTO e a "frente" do field centric.
 * O TeleOp usa estas poses quando não existe pose salva pelo auto
 * (você escolhe no INIT do TeleOp em qual partida o robô está).
 * Também guarda o RESET NO CANTO de cada aliança (usado no TeleOp quando não tem pose do auto,
 * ou para corrigir a odometria no meio da partida).
 *
 * Referencial do Pedro Pathing: polegadas, campo de 141.5 x 141.5.
 *   x aumenta para a direita, y aumenta para cima.
 *   heading 0 = direita, 90 = cima, 180 = esquerda, 270 (ou -90) = baixo (anti-horário é positivo).
 * A pose é sempre a do CENTRO DO CHASSI (o centro das 4 mecanum).
 */
public class Posicoes {

    // Mesmo jeito de criar pose que os autos usam (x, y em polegadas e heading em GRAUS)
    private static final PoseFactory GRAUS = PoseFactory.degrees();

    // ---- PARTIDAS DOS AUTOS ----
    // São as mesmas poses do "start" de cada auto. O TeleOp usa quando você escolhe "partida 1, 2 ou 3"
    // no INIT (D-pad ←/→). Se mudar o start de um auto, mude aqui também.
    //   1 = Red-1 / Blue-1   |   2 = red-2 / Blue-2   |   3 = Red-Park / Blue-Park
    public static final Pose RED_1 = GRAUS.of(8.5218, 13.4207, 270);     // Red-1
    public static final Pose RED_2 = GRAUS.of(8.148, 132.3032, 0);       // red-2
    public static final Pose RED_3 = GRAUS.of(9.6588, 132.8738, 0);      // Red-Park

    public static final Pose BLUE_1 = GRAUS.of(133.1988, 125.7609, 90);  // Blue-1
    public static final Pose BLUE_2 = GRAUS.of(133.0119, 9.3085, 180);   // Blue-2
    public static final Pose BLUE_3 = GRAUS.of(133.0119, 9.3085, 180);   // Blue-Park

    /** Partida do auto n (1, 2 ou 3) da aliança escolhida. */
    public static Pose partida(boolean azul, int n) {
        switch (n) {
            case 1: return azul ? BLUE_1 : RED_1;
            case 2: return azul ? BLUE_2 : RED_2;
            default: return azul ? BLUE_3 : RED_3;
        }
    }

    /** Nome do auto dessa partida, para a telemetria. */
    public static String nomePartida(boolean azul, int n) {
        String[] vermelho = {"Red-1", "red-2", "Red-Park"};
        String[] azuis = {"Blue-1", "Blue-2", "Blue-Park"};
        int i = Math.max(1, Math.min(3, n)) - 1;
        return azul ? azuis[i] : vermelho[i];
    }

    // ---- RESET NO CANTO (quando não tem pose do auto) ----
    // O robô fica ENCOSTADO no canto da aliança. A pose é a do CENTRO do chassi, então ela fica
    // afastada das paredes pelas medidas do robô (do centro até a borda, em mm):
    //   lateral: 198 (396 / 2) | traseira: 134.9 (rente ao chassi)
    static final double CAMPO_POL = 141.5;
    static final double LATERAL_POL = 198.0 / 25.4;   // 25.4 mm = 1 polegada  (~7.80 pol)
    static final double TRASEIRA_POL = 134.9 / 25.4;  //                       (~5.31 pol)

    // VERMELHA: canto (0, 141.5), virado para a DIREITA (0°).
    //   traseira na parede x = 0 e lado esquerdo do robô na parede y = 141.5.
    public static final Pose RESET_VERMELHO =
            new Pose(TRASEIRA_POL, CAMPO_POL - LATERAL_POL, Math.toRadians(0));
    // AZUL: canto (141.5, 0), virado para a ESQUERDA (180°).
    //   traseira na parede x = 141.5 e lado esquerdo do robô na parede y = 0.
    public static final Pose RESET_AZUL =
            new Pose(CAMPO_POL - TRASEIRA_POL, LATERAL_POL, Math.toRadians(180));

    /** Ponto de reset no canto da aliança. */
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