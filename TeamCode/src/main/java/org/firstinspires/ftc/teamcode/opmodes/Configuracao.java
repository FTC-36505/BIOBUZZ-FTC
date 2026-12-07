package org.firstinspires.ftc.teamcode.opmodes;

// =====================================================================================
//  CONFIGURAÇÃO DO ROBÔ: o que mais se muda fica TUDO AQUI
// =====================================================================================
//  Mude o valor e mande o código de novo para o robô.
//  Cada opção: o comentário fica EM CIMA da variável que ele explica.
//  (ajustes mais raros continuam no topo de cada classe)
// =====================================================================================

public class Configuracao {

    // #####################################################################################
    //                                    LIGA / DESLIGA
    // #####################################################################################

    // ============================== TORRETA ==============================

    // Mira automática da torreta (auto e TeleOp).
    // false = torreta parada para a frente no auto e na mão (analógico direito do gamepad 1) no TeleOp.
    // Use se a torreta der problema.
    public static boolean TORRETA_MIRA = true;

    // ============================== TELEOP (FullBot e FullBot RESERVA) ==============================

    // Não deixa o robô bater nas laterais da hive. (BACK no gamepad 2 desliga enquanto segura)
    public static boolean PROTECAO_HIVE = true;
    // -----------------------------------------------------------------
    // Perto da flower, com o RB do gamepad 2 segurado, o robô anda devagar (VEL_FLOWER_TELEOP).
    public static boolean USAR_FLOWER = true;
    // -----------------------------------------------------------------
    // Os dois controles vibram faltando 10 s para acabar o TeleOp.
    public static boolean VIBRAR_FIM = true;

    // ============================== SERVOS DA FLOWER (TeleOp e autos red-2 / Blue-2) ==============================

    // Liga os 2 servos da flower. false = não usa (se ainda não estiverem montados).
    // TeleOp: vão para a posição ATIVO enquanto segura o RB do gamepad 2.
    // Autos: ATIVO do começo do pegaFlower até o fim do saiFlower.
    public static boolean SERVOS_FLOWER = true;
    // -----------------------------------------------------------------
    // Nomes dos servos na configuração do robô (Configure Robot). Precisam ser IGUAIS.
    public static String NOME_SERVO_FLOWER_DIREITA = "servo-flower-dir";
    public static String NOME_SERVO_FLOWER_ESQUERDA = "servo-flower-esq";
    // -----------------------------------------------------------------
    // Posição de pegar (segurando o RB) e de repouso (solto).
    public static double SERVO_FLOWER_ATIVO = 1;
    public static double SERVO_FLOWER_REPOUSO = 0;
    // -----------------------------------------------------------------
    // Se o servo da esquerda girar para o lado errado (montado espelhado), coloque true.
    public static boolean INVERTER_SERVO_FLOWER_ESQUERDA = false;

    // ============================== SHOOTER (FullBot, autos e reserva) ==============================

    // Corrige a potência do shooter pela bateria. false = setPower puro (como era antes).
    public static boolean COMPENSAR_BATERIA = true;
    // -----------------------------------------------------------------
    // Shooter por velocidade (encoder). DEIXEM false: não tem o cabo do encoder.
    public static boolean USAR_VELOCIDADE = false;
    // -----------------------------------------------------------------
    // Mostra velocidade / bateria do shooter na telemetria (só para testar).
    public static boolean MOSTRAR_TESTE_SHOOTER = false;

    // ============================== FULLBOT RESERVA ==============================

    // Sensor de cor no reserva. false = ignora o sensor (se ele der problema).
    public static boolean RESERVA_USAR_SENSOR = true;
    // -----------------------------------------------------------------
    // Shooter do reserva: true = com compensação de bateria | false = setPower simples.
    public static boolean RESERVA_USAR_LANCADOR = true;

    // ============================== LIMELIGHT (correção da odometria no TeleOp) ==============================

    // Corrige a odometria pelas AprilTags. SÓ LIGUEM DEPOIS DE TESTAR.
    public static boolean LIMELIGHT_CORRIGIR = false;
    // -----------------------------------------------------------------
    // Mostra a posição da câmera na telemetria (para o teste da limelight).
    public static boolean MOSTRAR_TESTE_LIMELIGHT = false;

    // ============================== AUTOS ==============================

    // Park garantido: se o auto não terminou até TEMPO_PARK_S, larga tudo e vai estacionar.
    public static boolean PARK_GARANTIDO = true;
    // -----------------------------------------------------------------
    // red-2 e Blue-2 vão pegar na flower. false = atiram e vão direto estacionar.
    public static boolean AUTO_PEGAR_FLOWER = true;


    // #####################################################################################
    //                                  NÚMEROS PRINCIPAIS
    // #####################################################################################

    // ============================== TORRETA ==============================

    // Mira sempre um pouco para o lado? Corrija aqui (graus). + = mais para a ESQUERDA, - = DIREITA.
    public static double AJUSTE_MIRA_GRAUS = 0;
    // -----------------------------------------------------------------
    // TeleOp: quanto cada aperto no L3 / R3 (apertar os analógicos do gamepad 1) muda a mira (graus).
    public static double PASSO_AJUSTE_MIRA = 0.5;

    // ============================== SHOOTER ==============================

    // Potência do lançador no começo do TeleOp (depois muda no D-pad ↑/↓).
    public static double POT_INICIAL = 0.72;
    // -----------------------------------------------------------------
    // Somado à potência quando o sensor vê nectar da aliança (0 = não muda).
    public static double AUMENTO_NECTAR = -0.3;
    // -----------------------------------------------------------------
    // Voltagem da bateria quando a potência "certa" foi achada (compensação de bateria).
    public static double V_REFERENCIA = 13.0;

    // ============================== COMPRESSÃO (FullBot e reserva) ==============================

    // LB segurado: padrão (pólen)
    public static double COMP_POLEN = 0.4;
    // -----------------------------------------------------------------
    // LB segurado: quando o sensor detecta nectar da aliança
    public static double COMP_NECTAR = 0.6;
    // -----------------------------------------------------------------
    // Sem LB e sem Y (limita)
    public static double COMP_ESPERA = 0.25;
    // -----------------------------------------------------------------
    // LT (gatilho esquerdo do gamepad 1) segurado: compressão manual
    public static double COMP_Y = 0.6;

    // ============================== RODAS (TeleOp) ==============================

    // Suavidade: quanto a potência das rodas pode AUMENTAR por segundo. Menor = mais suave.
    public static double ACELERACAO = 3.0;
    // -----------------------------------------------------------------
    // Suavidade: quanto a potência das rodas pode DIMINUIR por segundo (frear). Menor = mais suave.
    public static double DESACELERACAO = 4.5;
    // -----------------------------------------------------------------
    // Distância do centro do robô até o ponto mais longe dele (pol). Usado na proteção da hive.
    // Medido: 325.8 mm do centro das rodas até a quina = 12.83 pol.
    public static double RAIO_ROBO = 12.83;
    // -----------------------------------------------------------------
    // Velocidade máxima perto da flower com o RB do gamepad 2 (0.3 = 30%).
    public static double VEL_FLOWER_TELEOP = 0.3;
    // -----------------------------------------------------------------
    // Distância do CENTRO do robô até a flower em que ele fica devagar (pol).
    public static double DIST_FLOWER = 13;

    // ============================== AUTOS (valem para os 6 autos) ==============================

    // Tempo da partida em que o park garantido começa (s).
    public static double TEMPO_PARK_S = 25;
    // -----------------------------------------------------------------
    // Espera NO MÁXIMO isso o shooter acelerar antes de atirar (s).
    public static double AUTO_ESPERA_SHOOTER_S = 2.5;
    // -----------------------------------------------------------------
    // Posição da compressão na hora do tiro nos autos (entra DEPOIS do shooter acelerar).
    public static double AUTO_COMP_TIRO = 0.5;
    // -----------------------------------------------------------------
    // Espera depois de colocar a compressão, antes de começar os pulsos (ms). Tempo do servo chegar.
    public static double AUTO_ESPERA_COMPRESSAO_MS = 300;
    // -----------------------------------------------------------------
    // Cada pulso do intake ao atirar: tempo LIGADO (ms).
    public static double AUTO_PULSO_LIGADO_MS = 350;
    // -----------------------------------------------------------------
    // Cada pulso do intake ao atirar: tempo DESLIGADO (ms).
    public static double AUTO_PULSO_DESLIGADO_MS = 250;
    // -----------------------------------------------------------------
    // Tempo que a limelight tem para ver o alvo no começo: red-2 / Blue-2 (s).
    public static double AUTO_PROCURA_2_S = 5;
    // -----------------------------------------------------------------
    // Tempo que a limelight tem para ver o alvo no começo: Red-Park / Blue-Park (s).
    public static double AUTO_PROCURA_PARK_S = 10;
    // -----------------------------------------------------------------
    // Tempo que a limelight tem para ver o alvo em cada ponto: Red-1 / Blue-1 (s).
    public static double AUTO_TEMPO_LIME_S = 0.5;
    // -----------------------------------------------------------------
    // Tempo parado no flower coletando: red-2 / Blue-2 (ms).
    public static double AUTO_COLETA_MS = 2000;
    // -----------------------------------------------------------------
    // Velocidade no pegaFlower e no saiFlower: red-2 / Blue-2 (0.35 = 35%).
    public static double AUTO_VEL_FLOWER = 0.35;
    // -----------------------------------------------------------------
    // Red-1: ajuste da mira SÓ no 1º tiro (graus, somado ao AJUSTE_MIRA_GRAUS). Depois volta ao normal.
    // - = mais para a DIREITA, + = mais para a ESQUERDA. 0 = sem ajuste.
    public static double RED1_AJUSTE_PRIMEIRO_TIRO = -1;
    // -----------------------------------------------------------------
    // Blue-1: ajuste da mira SÓ no 1º tiro (graus, somado ao AJUSTE_MIRA_GRAUS). Depois volta ao normal.
    // - = mais para a DIREITA, + = mais para a ESQUERDA. 0 = sem ajuste.
    public static double BLUE1_AJUSTE_PRIMEIRO_TIRO = 1;
}