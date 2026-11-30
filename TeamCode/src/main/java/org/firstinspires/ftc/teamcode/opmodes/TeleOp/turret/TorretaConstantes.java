package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

/**
 * Todos os números ajustáveis da torreta ficam aqui.
 * Mude só este arquivo para ajustar a torreta (não precisa mexer no resto).
 */
public class TorretaConstantes {

    // ===================== MOTOR =====================
    public static String NOME_MOTOR = "torreta";   // igual ao nome na configuração do Robot Controller
    public static boolean MOTOR_INVERTIDO = false; // se ela girar pro lado errado, troca para true
    public static double TICKS_POR_VOLTA = 288;    // Core Hex: ticks por volta do eixo de saída
    public static double RELACAO = 75.0 / 25.0;    // dentes da torreta / dentes do motor

    // ===================== GEOMETRIA =====================
    // Posição do eixo da torreta em relação ao CENTRO DO CHASSI (polegadas), medida no CAD:
    // 12.339 mm à frente do centro (0.486 pol) e centrada nas laterais.
    public static double EIXO_FRENTE = 0.486;
    public static double EIXO_ESQUERDA = 0;

    // Desvio fixo da mira (graus). Se ela sempre aponta uns graus pro lado, corrija aqui.
    public static double AJUSTE_MIRA_GRAUS = 0;

    // Ângulo onde ela descansa (0 = frente do robô, onde fica o intake)
    public static double ANGULO_DESCANSO_GRAUS = 0;

    // ===================== LIMITES DE GIRO (cabos) =====================
    // Com a torreta em 0 ela aponta para a FRENTE do robô (onde fica o intake).
    // O limite físico é 180 graus para cada lado. Deixei 175 de folga. Se quiser, suba para 178.
    public static double LIMITE_MIN_GRAUS = -175;
    public static double LIMITE_MAX_GRAUS = 175;

    // Se o ângulo passar do limite por mais que isso, considera que o zero está errado (falha de encoder)
    public static double MARGEM_FALHA_GRAUS = 10;

    // ===================== CONTROLE =====================
    // Para ajustar: comece só com KP e KD (KI = 0, KS = 0, KV = 0).
    public static double KP = 1.5;   // força para chegar no alvo
    public static double KD = 0.05;  // freio contra tremer
    public static double KS = 0.03;  // empurrãozinho para vencer o atrito (suba se ela parar antes de chegar)
    public static double KV = 0.03;  // acompanha o alvo quando ele se move (robô girando/andando)
    public static double KI = 0;     // só use se ela parar sempre um pouco antes do alvo

    public static double I_ZONA_GRAUS = 5;       // o I só age quando o erro é menor que isso
    public static double I_MAX_POTENCIA = 0.15;  // limite da potência do I

    public static double ZONA_MORTA_GRAUS = 0.1;
    public static double POTENCIA_MAX = 1;       // você usa 1. No PRIMEIRO teste com a torreta nova, use 0.4

    public static double FILTRO_VELOCIDADE_ALFA = 0.5;
    public static double FF_FILTRO_ALFA = 0.5;
    public static double FF_TAXA_MAX_GRAUS_S = 720;

    // Considera "apontada" quando o erro for menor que isso e ela estiver quase parada
    public static double TOLERANCIA_GRAUS = 2;
    public static double ESTABILIZADA_VEL_GRAUS_S = 15;

    // ===================== PROTEÇÃO CONTRA TRAVAMENTO =====================
    public static double TRAVA_POTENCIA_MIN = 0.3;  // empurrando com pelo menos isso...
    public static double TRAVA_VEL_GRAUS_S = 5;     // ...e quase sem se mover...
    public static double TRAVA_TEMPO_S = 0.5;       // ...por este tempo = travada
    public static double TRAVA_ESPERA_S = 1.0;      // espera isso antes de tentar de novo

    // ===================== POSE ENTRE AUTO E TELEOP =====================
    // A pose salva pelo auto só vale se for mais recente que isso (segundos).
    // Evita usar uma pose velha de um teste anterior.
    public static double POSE_SALVA_VALIDADE_S = 120;

    // ===================== MANUAL =====================
    public static double MANUAL_VEL_GRAUS_S = 90;   // velocidade do ângulo manual com o analógico (graus por segundo)

    // ===================== ATIRAR ANDANDO =====================
    public static boolean ATIRAR_ANDANDO = false;   // liga/desliga no TeleOp com o RIGHT_BUMPER (gamepad 1)
    public static double ATRASO_TRANSFERENCIA_S = 0.3;  // tempo entre "mandar atirar" e a bola sair
    // Tempo de voo da bola por distância. ESTES VALORES SÃO DE EXEMPLO: PRECISAM SER MEDIDOS NO SEU ROBÔ.
    // As distâncias precisam estar em ordem crescente.
    public static double[] TOF_DIST_POL = {24, 48, 72, 96, 120};
    public static double[] TOF_S = {0.35, 0.45, 0.65, 0.65, 0.75};

    public static double VEL_POSE_ALFA = 0.3;          // filtro da velocidade do robô
    public static double VEL_ROBO_MAX_POL_S = 120;     // ignora leituras de velocidade acima disso (saltos de pose)
    public static double VEL_MAX_TIRO_POL_S = 30;      // acima disso não é "boa para atirar"
    public static double DIST_MAX_TIRO_POL = 120;      // além disso não é "boa para atirar"
}
