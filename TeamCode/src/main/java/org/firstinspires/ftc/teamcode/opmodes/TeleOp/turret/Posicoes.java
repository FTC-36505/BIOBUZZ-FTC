package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * Posicoes
 *
 * Reúne as poses (posição + direção) de PARTIDA dos autos e a "frente" do field centric.
 * Os autos usam estas poses como ponto inicial e o TeleOp usa as mesmas quando não existe pose
 * salva pelo auto (você escolhe no INIT do TeleOp em qual partida o robô está). Assim os dois
 * usam exatamente os mesmos números e não existe mais o "reset no canto".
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
    // Se mudar a partida de um auto, mude AQUI (o auto lê daqui).
    public static final Pose BLUE_1 = GRAUS.of(85.75, 133.75, -90);
    public static final Pose BLUE_2 = GRAUS.of(133.75, 118.75, 270);
    public static final Pose BLUE_3 = GRAUS.of(79.75, 7.75, 90);

    public static final Pose RED_1 = GRAUS.of(56, 8, 90);
    public static final Pose RED_2 = GRAUS.of(7.9599, 20.01, -90);
    // ATENÇÃO: conferir no campo. Com o robô virado para cima (90°) a frente fica a ~9 pol do centro,
    // então o centro não consegue estar em y = 140.3 (a parede é 141.5). E o caminho do red_3 sai
    // indo para BAIXO, o que combina mais com heading 270 do que 90.
    public static final Pose RED_3 = GRAUS.of(59.2755, 140.3287, 90);

    /** Partida do auto n (1, 2 ou 3) da aliança escolhida. */
    public static Pose partida(boolean azul, int n) {
        switch (n) {
            case 1: return azul ? BLUE_1 : RED_1;
            case 2: return azul ? BLUE_2 : RED_2;
            default: return azul ? BLUE_3 : RED_3;
        }
    }

    /** Nome do auto dessa partida, para a telemetria ("blue_2", "red_1"...). */
    public static String nomePartida(boolean azul, int n) {
        return (azul ? "blue_" : "red_") + n;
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