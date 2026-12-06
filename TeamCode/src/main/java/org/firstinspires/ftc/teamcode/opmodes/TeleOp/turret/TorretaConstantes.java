package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

/**
 * TorretaConstantes
 *
 * Guarda TODOS os números ajustáveis da torreta em um único lugar.
 * Para calibrar a torreta (motor, geometria, PID, limites...) só é preciso mexer neste arquivo,
 * sem tocar na lógica das outras classes (TorretaMotor, TorretaControlador, TorretaAlvos...).
 *
 * Todas as variáveis são "public static": qualquer classe do pacote lê o valor direto
 * (por exemplo TorretaConstantes.KP, ou com import static, como a TorretaMotor faz).
 *
 * Unidades usadas no projeto:
 *   - distâncias em POLEGADAS (a mesma unidade do Pedro Pathing);
 *   - ângulos AQUI em GRAUS (nas outras classes eles são convertidos para RADIANOS);
 *   - tempos em SEGUNDOS.
 */
public class TorretaConstantes {

    // ===================== MOTOR =====================

    // Nome do motor da torreta. Precisa ser igual ao nome configurado no Robot Controller (Configure Robot).
    public static String NOME_MOTOR = "torreta";

    // Se a torreta girar para o lado contrário ao esperado, basta trocar para true.
    // Isso inverte a direção do motor E a leitura do encoder ao mesmo tempo,
    // então o controle continua estável (só muda para qual lado é o ângulo positivo).
    public static boolean MOTOR_INVERTIDO = false;

    // Só use se o "Teste Torreta" mostrar que o MOTOR e o ENCODER discordam
    // (D-pad ← gira a torreta para um lado, mas o ângulo anda para o lado contrário do esperado).
    // Isso inverte SÓ a leitura do encoder.
    public static boolean ENCODER_INVERTIDO = false;

    // Ticks (pulsos do encoder) por volta completa do eixo de saída do motor REV Core Hex.
    public static double TICKS_POR_VOLTA = 288;

    // Relação de engrenagens = dentes da engrenagem da torreta / dentes da engrenagem do motor.
    // Aqui 75/25 = 3: o motor dá 3 voltas para a torreta dar 1 volta.
    public static double RELACAO = 75.0 / 25.0;

    // ===================== GEOMETRIA =====================

    // Posição do eixo da torreta em relação ao CENTRO DO CHASSI (em polegadas), medida no CAD:
    // 12.339 mm à frente do centro (0.486 pol) e centrada nas laterais.
    // A odometria rastreia o centro do chassi, então é preciso somar esse deslocamento
    // para saber onde a torreta realmente está no campo.
    public static double EIXO_FRENTE = 0.486;
    public static double EIXO_ESQUERDA = 0;

    // Desvio fixo da mira (graus). Se a torreta sempre aponta uns graus para um lado, corrija aqui.
    public static double AJUSTE_MIRA_GRAUS = 0;

    // Ângulo onde a torreta descansa quando não está mirando (0 = frente do robô, onde fica o intake).
    public static double ANGULO_DESCANSO_GRAUS = 0;

    // ===================== LIMITES DE GIRO (cabos) =====================

    // Com a torreta em 0 ela aponta para a FRENTE do robô (onde fica o intake).
    // O limite físico é 180 graus para cada lado. O código não passa de 170 (10° de folga para
    // a torreta frear sem bater). Depois de testar, dá para subir para 173~175.
    public static double LIMITE_MIN_GRAUS = -170;
    public static double LIMITE_MAX_GRAUS = 170;

    // Se o ângulo passar do limite por mais que essa margem (aqui: 177°), o código considera que o ZERO
    // está errado e desliga o motor (proteção chamada de "falha de encoder").
    public static double MARGEM_FALHA_GRAUS = 7;

    // FREIO PERTO DO LIMITE: nos últimos ZONA_FREIO_LIMITE_GRAUS antes do limite, a potência para
    // o lado do limite vai caindo até POTENCIA_PERTO_LIMITE. Assim a torreta chega devagar e não passa.
    public static double ZONA_FREIO_LIMITE_GRAUS = 30;
    public static double POTENCIA_PERTO_LIMITE = 0.15;

    // PROTEÇÃO DE SENTIDO ERRADO: se a torreta girar mais que SENTIDO_GIRO_MAX_GRAUS para o lado
    // CONTRÁRIO da potência mandada (motor e encoder discordando), o motor é desligado até o fim do OpMode.
    public static double SENTIDO_POTENCIA_MIN = 0.3;
    public static double SENTIDO_GIRO_MAX_GRAUS = 30;

    // ===================== ZERO DA TORRETA =====================
    // A torreta NÃO se zera sozinha. Sem zero ela fica DESLIGADA (não se mexe), com aviso na telemetria.
    // Como zerar: com o robô ligado, deixe a torreta virada para a FRENTE e aperte Y no INIT
    // (do auto ou do TeleOp). O zero vale até o app reiniciar (desligar o robô, trocar bateria,
    // mandar código novo): depois disso, precisa apertar Y de novo.

    // ===================== CONTROLE =====================
    // O controle da torreta combina P, D, I, kS e kV (veja a classe TorretaControlador).
    // Para ajustar: comece só com KP e KD (KI = 0, KS = 0, KV = 0) e vá ligando os outros termos depois.

    public static double KP = 1.5;   // proporcional: força para chegar no alvo (quanto maior o erro, mais potência)
    public static double KD = 0.05;  // derivativo: freio contra tremer/oscilar perto do alvo
    public static double KS = 0.03;  // estático: empurrãozinho para vencer o atrito (suba se ela parar antes de chegar)
    public static double KV = 0.03;  // velocidade: faz a torreta acompanhar o alvo quando ele se move (robô girando/andando)
    public static double KI = 0;     // integral: só use se ela parar sempre um pouco antes do alvo

    public static double I_ZONA_GRAUS = 5;       // o termo I só age quando o erro é menor que isso (evita acumular à toa)
    public static double I_MAX_POTENCIA = 0.15;  // limite da potência que o termo I pode gerar

    // Erros menores que isso (graus) são ignorados pelo kS, para a torreta não ficar "tremendo" parada.
    public static double ZONA_MORTA_GRAUS = 0.1;

    // Potência máxima do motor da torreta (1 = 100%). Funciona como limitador de velocidade de giro.
    public static double POTENCIA_MAX = 1;

    // Filtros (0 a 1): quanto maior o valor, mais rápido o filtro segue a medida e menos ele suaviza.
    public static double FILTRO_VELOCIDADE_ALFA = 0.5;  // suaviza a velocidade lida do motor
    public static double FF_FILTRO_ALFA = 0.5;          // suaviza a velocidade com que o alvo se move
    public static double FF_TAXA_MAX_GRAUS_S = 720;     // limite dessa velocidade do alvo (graus por segundo)

    // A torreta é considerada "apontada" quando o erro for menor que isso e ela estiver quase parada.
    public static double TOLERANCIA_GRAUS = 2;
    public static double ESTABILIZADA_VEL_GRAUS_S = 15;

    // ===================== PROTEÇÃO CONTRA TRAVAMENTO =====================
    // Se o motor empurra forte mas a torreta não anda (cabo preso, estrutura batendo...), o código corta a potência.

    public static double TRAVA_POTENCIA_MIN = 0.3;  // empurrando com pelo menos essa potência...
    public static double TRAVA_VEL_GRAUS_S = 5;     // ...e quase sem se mover (graus por segundo)...
    public static double TRAVA_TEMPO_S = 0.5;       // ...por este tempo = torreta travada
    public static double TRAVA_ESPERA_S = 1.0;      // espera isso antes de tentar de novo

    // ===================== POSE ENTRE AUTO E TELEOP =====================

    // A pose salva pelo auto só vale se for mais recente que isso (segundos) no momento do INIT do TeleOp.
    // Evita usar uma pose velha de um teste anterior.
    public static double POSE_SALVA_VALIDADE_S = 120;

    // ===================== MANUAL =====================

    // Velocidade com que o ângulo manual muda quando se mexe o analógico (graus por segundo).
    public static double MANUAL_VEL_GRAUS_S = 90;

    // ===================== ATIRAR ANDANDO =====================
    // Com o robô em movimento, a bola sai com a velocidade do robô somada. Por isso a torreta mira
    // onde o robô vai estar quando a bola sair, e não onde ele está agora.

    public static boolean ATIRAR_ANDANDO = false;   // no TeleOp: liga enquanto segura o LEFT_BUMPER (gamepad 2)
    public static double ATRASO_TRANSFERENCIA_S = 0.3;  // tempo entre "mandar atirar" e a bola sair

    // Tempo de voo da bola por distância (interpolado entre os pontos da tabela).
    // ESTES VALORES SÃO DE EXEMPLO: PRECISAM SER MEDIDOS NO ROBÔ.
    // As distâncias precisam estar em ordem crescente.
    public static double[] TOF_DIST_POL = {24, 48, 72, 96, 120};
    public static double[] TOF_S = {0.35, 0.45, 0.65, 0.65, 0.75};

    public static double VEL_POSE_ALFA = 0.3;          // filtro da velocidade do robô (calculada pela variação da pose)
    public static double VEL_ROBO_MAX_POL_S = 120;     // ignora leituras de velocidade acima disso (saltos de pose)
    public static double VEL_MAX_TIRO_POL_S = 30;      // acima dessa velocidade do robô não é "boa para atirar"
    public static double DIST_MAX_TIRO_POL = 120;      // além dessa distância não é "boa para atirar"
}