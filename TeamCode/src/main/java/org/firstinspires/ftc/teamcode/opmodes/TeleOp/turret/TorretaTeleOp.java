package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import org.firstinspires.ftc.teamcode.opmodes.Configuracao;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.ServosFlower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TorretaTeleOp
 *
 * TeleOp base do robô: junta a TORRETA (mira por odometria) com o FIELD CENTRIC.
 * Outras classes (como o FullBot) herdam desta e acrescentam os demais subsistemas.
 *
 * COMO O PROGRAMA FUNCIONA
 *   init()       -> cria o follower (odometria), a torreta e os motores das rodas,
 *                   e pega a pose + a aliança que o auto deixou (PoseSalva);
 *   init_loop()  -> antes do play: mostra a aliança, de onde vem a pose e o ângulo da torreta;
 *   start()      -> no play: coloca a pose escolhida no follower;
 *   loop()       -> a cada ciclo: atualiza a odometria, a torreta e as rodas.
 *
 * DE ONDE VEM A POSE DO ROBÔ (escolha no INIT com D-pad ←/→):
 *   1. Pose do auto: se um auto rodou há pouco, o TeleOp continua da pose FINAL dele.
 *      Se você só deu INIT no auto (sem rodar), fica a pose INICIAL dele.
 *   2. Canto (padrão quando NÃO tem pose do auto): robô encostado no canto da aliança
 *      (vermelha: canto (0, 141.5) virado para 0° | azul: canto (141.5, 0) virado para 180°).
 *   3. Partida _1, _2 ou _3: robô na partida de um dos autos.
 *   4. "Nenhuma": a torreta fica em MANUAL e as rodas ficam robô-cêntricas.
 *   Na partida, dá para RESETAR NO CANTO a qualquer hora: encoste no canto da aliança e aperte
 *   o X do gamepad 2 (serve também para corrigir a odometria).
 *
 * ALIANÇA: vem automaticamente do auto que rodou (blue_x = azul, red_x = vermelha).
 *          Só precisa apertar X/B se não rodou auto (ou para corrigir).
 *
 * ===================== CONTROLES =====================
 * GAMEPAD 1 (operador: torreta + shooter)
 *   SÓ NO INIT:
 *     Y            = zero da torreta (alinhe para a FRENTE do robô antes)
 *     X / B        = aliança AZUL / VERMELHA (normalmente já vem do auto)
 *     D-pad ← / →  = de onde vem a pose (auto / canto / partida _1, _2, _3 / nenhuma)
 *   NA PARTIDA:
 *     (FullBot) RIGHT_BUMPER segurar = acelera o shooter
 *     (FullBot) LEFT_BUMPER segurar  = compressão (pólen ou nectar, pelo sensor)
 *     (FullBot) A segurar            = intake interno (alimenta o shooter)
 *     (FullBot) B segurar            = intake interno ao contrário
 *     (FullBot) LT (gatilho esq.) segurar = compressão em 0.6
 *     L3 (apertar o analógico ESQUERDO) = ajuste da mira +0.5° (mais para a ESQUERDA), a mira continua automática
 *     R3 (apertar o analógico DIREITO)  = ajuste da mira -0.5° (mais para a DIREITA)
 *     L3 + R3 JUNTOS     = liga/desliga a mira automática (torreta manual)
 *     analógico dir. X   = gira a torreta na mão (quando a mira está desligada ou sem pose)
 *     (FullBot) D-pad ↑ / ↓ = potência do lançador +0.02 / -0.02
 *     D-pad ←            = alvo MANUAL: alterna nectar <-> outro lado da hive
 *     D-pad →            = volta para o alvo AUTOMÁTICO (mais próximo)
 *
 * GAMEPAD 2 (piloto)
 *     analógico esq.     = anda (field centric quando a pose é conhecida)
 *     analógico dir. X   = gira
 *     LEFT_BUMPER segurar = modo lento (rodas mais devagar, para mirar com calma)
 *     BACK segurar       = desliga a PROTEÇÃO DA HIVE enquanto segura (se a odometria errar)
 *     Y                  = redefine a "frente" para onde o robô está virado agora
 *     X                  = RESET DA POSE no canto da aliança (robô encostado no canto)
 *     (FullBot) A        = liga/desliga o intake externo
 *     (FullBot) RIGHT_BUMPER segurar = intake externo (só enquanto segura)
 *                        + quase encostando numa FLOWER, o robô anda a 30%
 *                        + os 2 servos da flower vão para a posição de pegar (soltou: voltam)
 *     (FullBot) B segurar = intake externo ao contrário
 */
@TeleOp(name = "Torreta Motor TeleOp", group = "Torreta")
public class TorretaTeleOp extends OpMode {

    protected Follower follower;      // odometria + seguidor de caminhos do Pedro Pathing (aqui só usamos a pose)
    protected TorretaMotor torreta;   // a torreta (mira, controle e proteções)
    LimelightPose limelightPose;      // corrige a odometria com as AprilTags (veja a classe LimelightPose)
    ServosFlower servosFlower;        // os 2 servos da flower (RB do gamepad 2)

    DcMotor rodaFrenteEsquerda, rodaFrenteDireita, rodaTrasEsquerda, rodaTrasDireita;

    // escolhas
    protected boolean azul = true;   // aliança (true = azul, false = vermelha)
    String origemAlianca = "padrão"; // de onde veio a aliança (só para a telemetria)
    int ponto = 0;                   // alvo: 0 = nectar, 1 = outro lado da hive
    boolean alvoAutomatico = true;   // true = alvo mais próximo; false = escolhido no D-pad
    boolean mirarLigado = true;      // mira automática ligada?

    // pose escolhida no init
    Pose poseDoAuto = null;          // pose deixada pelo auto (null = não tem)
    String origemPoseDoAuto = "-";   // nome de quem deixou ("blue_1", "TeleOp"...)
    // de onde vem a pose: -1 = pose do auto | 0 = canto | 1, 2, 3 = partida do auto _1, _2, _3 | 4 = nenhuma
    static final int OP_AUTO = -1, OP_CANTO = 0, OP_NENHUMA = 4;
    int opcaoPose = OP_CANTO;        // sem pose do auto, o padrão é o canto

    // estado
    protected boolean poseConhecida = false; // true quando o robô sabe onde está
    String origemPose = "-";         // texto para a telemetria: de onde veio a pose
    double offsetHeading = 0;        // "frente" do field centric
    double anguloManual = 0;         // radianos
    boolean automaticoAntes = false; // modo do ciclo anterior (para detectar a troca automático -> manual)

    // para detectar o momento exato do aperto (o botão só conta na hora em que passa de solto para apertado)
    boolean miraAntes, dEsqAntes, dDirAntes, xAntes;

    // ajuste da mira durante a partida (L3 / R3 do gamepad 1), em graus. Começa em 0 a cada TeleOp.
    double ajusteMira = 0;
    boolean l3Antes, r3Antes;      // L3 / R3 no ciclo anterior
    boolean usouCombo = false;     // L3 + R3 foram apertados juntos (liga/desliga mira): não conta como ajuste

    final ElapsedTime relogio = new ElapsedTime();   // zerado no PLAY: conta o tempo do TeleOp
    double tempoAnterior = 0;

    // ---- AVISO DE FIM DE PARTIDA: os dois controles vibram faltando AVISO_FIM_S segundos ----
    public static double DURACAO_TELEOP_S = 120;  // TeleOp do BIOBUZZ: 2:00
    public static double AVISO_FIM_S = 10;        // vibra faltando isso para acabar
    boolean jaVibrou = false;

    // ===================== INIT =====================

    @Override
    public void init() {
        // cria a odometria e a torreta
        follower = Constants.create(hardwareMap);
        torreta = new TorretaMotor(hardwareMap);
        limelightPose = new LimelightPose(hardwareMap);
        servosFlower = new ServosFlower(hardwareMap);

        // motores das rodas (mecanum): os nomes precisam ser iguais aos da configuração do robô
        rodaFrenteEsquerda = hardwareMap.get(DcMotor.class, "F-E");
        rodaFrenteDireita = hardwareMap.get(DcMotor.class, "F-D");
        rodaTrasEsquerda = hardwareMap.get(DcMotor.class, "T-E");
        rodaTrasDireita = hardwareMap.get(DcMotor.class, "T-D");
        // os motores do lado direito ficam invertidos porque estão montados espelhados
        rodaFrenteEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaFrenteDireita.setDirection(DcMotorSimple.Direction.REVERSE);
        rodaTrasEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaTrasDireita.setDirection(DcMotorSimple.Direction.REVERSE);

        // pega a pose e a ALIANÇA que o auto deixou (se forem recentes).
        // É lido aqui no INIT, então não importa quanto tempo vocês esperem até dar play.
        if (PoseSalva.valida(TorretaConstantes.POSE_SALVA_VALIDADE_S)) {
            poseDoAuto = PoseSalva.pose;
            origemPoseDoAuto = PoseSalva.origem;
            azul = PoseSalva.azul;
            origemAlianca = "do " + origemPoseDoAuto;
            opcaoPose = OP_AUTO;
        }
    }

    @Override
    public void init_loop() {
        // enquanto Y estiver apertado, a posição atual da torreta passa a ser o "zero" (frente do robô)
        if (gamepad1.y) torreta.zerarAqui();
        torreta.lerEncoder();

        // aliança (normalmente já veio do auto)
        if (gamepad1.x) { azul = true; origemAlianca = "X/B"; }
        if (gamepad1.b) { azul = false; origemAlianca = "X/B"; }

        // D-pad ←/→: escolhe de onde vem a pose (dá a volta na lista)
        // ordem: auto (se tiver) -> canto -> partida _1 -> _2 -> _3 -> nenhuma -> volta
        int primeiraOpcao = poseDoAuto != null ? OP_AUTO : OP_CANTO;
        if (gamepad1.dpad_right && !dDirAntes) opcaoPose = opcaoPose >= OP_NENHUMA ? primeiraOpcao : opcaoPose + 1;
        if (gamepad1.dpad_left && !dEsqAntes) opcaoPose = opcaoPose <= primeiraOpcao ? OP_NENHUMA : opcaoPose - 1;
        dDirAntes = gamepad1.dpad_right;
        dEsqAntes = gamepad1.dpad_left;

        telemetry.addData("Aliança", "%s (%s)  [X/B]", azul ? "AZUL" : "VERMELHA", origemAlianca);
        Bateria.telemetria(hardwareMap, telemetry);
        telemetry.addData("Pose", "%s  [D-pad ←/→]", textoOpcaoPose());
        telemetry.addData("Torreta", "%.0f° (alinhada p/ frente = 0)  [Y zera]",
                Math.toDegrees(torreta.getAngulo()));
        if (torreta.isFalhaEncoder()) telemetry.addLine("FALHA DE ENCODER: alinhe a torreta para a frente e aperte Y");
        telemetry.update();
    }

    String textoOpcaoPose() {
        if (opcaoPose == OP_AUTO) {
            return String.format("do %s (%.0f, %.0f, %.0f°)", origemPoseDoAuto,
                    poseDoAuto.x(), poseDoAuto.y(), Math.toDegrees(poseDoAuto.heading()));
        }
        if (opcaoPose == OP_CANTO) return "robô ENCOSTADO NO CANTO " + (azul ? "azul (141.5, 0) virado 180°" : "vermelho (0, 141.5) virado 0°");
        if (opcaoPose == OP_NENHUMA) return "NENHUMA: torreta manual (na partida, X do gamepad 2 no canto reseta)";
        return "robô na partida do " + Posicoes.nomePartida(azul, opcaoPose);
    }

    @Override
    public void start() {
        torreta.lerEncoder();
        anguloManual = torreta.getAngulo();   // o manual começa de onde a torreta está

        // pose inicial conforme a escolha do init
        Pose inicial = null;
        if (opcaoPose == OP_AUTO) {
            inicial = poseDoAuto;
            origemPose = "do " + origemPoseDoAuto;
        } else if (opcaoPose == OP_CANTO) {
            inicial = Posicoes.reset(azul);
            origemPose = "canto";
        } else if (opcaoPose >= 1 && opcaoPose <= 3) {
            inicial = Posicoes.partida(azul, opcaoPose);
            origemPose = "partida " + Posicoes.nomePartida(azul, opcaoPose);
        }

        if (inicial != null) {
            follower.setPose(new Pose(inicial.x(), inicial.y(), inicial.heading()));
            poseConhecida = true;
            ponto = TorretaAlvos.maisProximo(azul, inicial.x(), inicial.y(), -1);
        } else {
            poseConhecida = false;
            origemPose = "-";
        }
        // frente do field centric = a da aliança
        offsetHeading = Posicoes.frenteDoCampo(azul);
        torreta.resetarHistorico();

        // evita que um botão ainda apertado do init dispare algo no começo
        miraAntes = gamepad1.left_stick_button && gamepad1.right_stick_button;
        l3Antes = gamepad1.left_stick_button;
        r3Antes = gamepad1.right_stick_button;
        usouCombo = l3Antes || r3Antes;   // botão ainda apertado do INIT: não conta
        ajusteMira = 0;
        dEsqAntes = gamepad1.dpad_left;
        xAntes = gamepad2.x;

        relogio.reset();
        tempoAnterior = 0;
        jaVibrou = false;
    }

    // ===================== LOOP =====================

    @Override
    public void loop() {
        // dt = tempo do ciclo anterior (usado no ângulo manual)
        double agora = relogio.seconds();
        double dt = agora - tempoAnterior;
        tempoAnterior = agora;

        escolhas();

        // faltando AVISO_FIM_S segundos: vibra os dois controles (uma vez, por 1 segundo)
        if (Configuracao.VIBRAR_FIM && !jaVibrou && agora >= DURACAO_TELEOP_S - AVISO_FIM_S) {
            gamepad1.rumble(1000);
            gamepad2.rumble(1000);
            jaVibrou = true;
        }

        // reset da pose no canto: X do gamepad 2, com o robô encostado no canto
        if (gamepad2.x && !xAntes) resetarNoCanto();
        xAntes = gamepad2.x;

        follower.update();   // uma vez só, antes de tudo
        Pose pose = follower.pose();

        // corrige a odometria com as AprilTags (só se Configuracao.LIMELIGHT_CORRIGIR = true e com as travas de segurança)
        if (poseConhecida) {
            Pose corrigida = limelightPose.corrigir(pose, torreta.getVelocidadeRobo(), torreta.estaEstabilizada());
            if (corrigida != null) {
                follower.setPose(corrigida);
                pose = corrigida;
            }
        }

        // guarda a pose (se o TeleOp reiniciar no meio da partida, ele continua daqui)
        if (poseConhecida) PoseSalva.salvar(pose, azul, "TeleOp");

        // alvo
        if (alvoAutomatico && poseConhecida) ponto = TorretaAlvos.maisProximo(azul, pose.x(), pose.y(), ponto);
        double[] alvo = TorretaAlvos.alvo(azul, ponto);
        torreta.setAlvo(alvo[0], alvo[1]);

        // modo da torreta: automático só com pose conhecida E mira ligada. Senão, manual.
        boolean automatico = Configuracao.TORRETA_MIRA && poseConhecida && mirarLigado;
        if (automatico) {
            torreta.setEstado(TorretaMotor.Estado.MIRA);
        } else {
            if (automaticoAntes) anguloManual = torreta.getAngulo();  // voltou do automático: segura onde está
            // analógico para a direita = horário = ângulo negativo
            anguloManual -= Math.toRadians(TorretaConstantes.MANUAL_VEL_GRAUS_S) * gamepad1.right_stick_x * dt;
            anguloManual = Range.clip(anguloManual, TorretaControlador.minimo(), TorretaControlador.maximo());
            torreta.setAnguloManual(anguloManual);
        }
        automaticoAntes = automatico;

        // atualiza a torreta (calcula a mira e manda a potência), roda as rodas e os outros subsistemas
        torreta.setAjusteExtra(ajusteMira);   // ajuste dos gatilhos (somado ao AJUSTE_MIRA_GRAUS)
        torreta.atualizar(pose);
        rodar(dt);
        // servos da flower: posição de pegar enquanto segura o RB do gamepad 2, repouso quando solta
        servosFlower.ativar(gamepad2.right_bumper);
        subsistemas();   // gancho para classes filhas (ex.: FullBot com shooter e intake)

        // ===== TELEMETRIA DA PARTIDA: só o essencial =====
        // Sempre: a torreta (pronta para atirar?) e a potência do lançador (FullBot).
        // Só quando acontece: sem pose, alvo manual, mira desligada.
        torreta.adicionarTelemetria(telemetry);
        telemetriaExtra();   // gancho para classes filhas (FullBot: potência do lançador)

        if (!poseConhecida) telemetry.addLine("SEM POSE: encoste no canto e aperte X (gamepad 2)");
        if (!alvoAutomatico) telemetry.addData("Alvo MANUAL", ponto == 0 ? "nectar" : "outro lado da hive");
        if (!mirarLigado) telemetry.addLine("MIRA DESLIGADA (L3 + R3 liga)");
        if (ajusteMira != 0) telemetry.addData("Ajuste mira", "%+.1f°  [L3 / R3]", ajusteMira);
        limelightPose.telemetria(telemetry);   // só aparece com LimelightPose.MOSTRAR_TESTE/CORRIGIR
        telemetry.update();
    }

    // ===================== GANCHOS PARA CLASSES FILHAS =====================
    // Métodos vazios de propósito: quem herda desta classe (FullBot) sobrescreve para
    // acrescentar o que quiser sem precisar mexer neste arquivo.

    /** Sobrescreva na classe filha para rodar outros subsistemas a cada ciclo. */
    protected void subsistemas() {
    }

    /** Sobrescreva na classe filha para acrescentar telemetria (não chame telemetry.update()). */
    protected void telemetriaExtra() {
    }

    @Override
    public void stop() {
        // ao terminar o programa, desliga a torreta
        torreta.parar();
    }

    // ===================== ESCOLHAS NA PARTIDA =====================

    void escolhas() {
        // L3 / R3 (apertar os analógicos do gamepad 1):
        //   só L3 = mira +PASSO (esquerda) | só R3 = mira -PASSO (direita) | L3 + R3 juntos = liga/desliga a mira
        // O ajuste conta quando SOLTA o botão: assim, apertar os dois juntos (liga/desliga a mira)
        // não mexe no ajuste sem querer.
        boolean l3 = gamepad1.left_stick_button;
        boolean r3 = gamepad1.right_stick_button;
        if (l3 && r3) usouCombo = true;
        if (!l3 && l3Antes && !usouCombo) ajusteMira += Configuracao.PASSO_AJUSTE_MIRA;   // soltou o L3
        if (!r3 && r3Antes && !usouCombo) ajusteMira -= Configuracao.PASSO_AJUSTE_MIRA;   // soltou o R3
        if (!l3 && !r3) usouCombo = false;   // soltou os dois: pronto para o próximo aperto
        l3Antes = l3;
        r3Antes = r3;

        // D-pad esquerda: alvo manual, alterna nectar <-> outro lado da hive
        // (D-pad cima/baixo agora é a potência do lançador, no cmShooter)
        if (gamepad1.dpad_left && !dEsqAntes) {
            ponto = (alvoAutomatico || ponto != 0) ? 0 : 1;
            alvoAutomatico = false;
        }
        dEsqAntes = gamepad1.dpad_left;

        // D-pad direita volta para o alvo automático (mais próximo)
        if (gamepad1.dpad_right) alvoAutomatico = true;

        // os DOIS analógicos apertados juntos (L3 + R3) liga/desliga a mira automática
        // (difícil de apertar sem querer)
        boolean mira = gamepad1.left_stick_button && gamepad1.right_stick_button;
        if (mira && !miraAntes) mirarLigado = !mirarLigado;
        miraAntes = mira;
    }

    // ===================== RESET NO CANTO =====================

    // Robô encostado no canto da aliança: a pose vira o ponto conhecido do canto (Posicoes.reset)
    void resetarNoCanto() {
        Pose canto = Posicoes.reset(azul);
        follower.setPose(new Pose(canto.x(), canto.y(), canto.heading()));
        offsetHeading = Posicoes.frenteDoCampo(azul);
        poseConhecida = true;
        origemPose = "reset no canto";
        if (alvoAutomatico) ponto = TorretaAlvos.maisProximo(azul, canto.x(), canto.y(), -1);
        torreta.resetarHistorico();
    }

    // ===================== RODAS (GAMEPAD 2, FIELD CENTRIC) =====================

    // ---- SUAVIDADE: quanto a potência de cada roda pode mudar por segundo ----
    // 3.0 = vai de 0 até 1 em ~0,33 s. Menor = mais suave (e mais "lento" para responder).
    double pFE = 0, pFD = 0, pTE = 0, pTD = 0; // potência atual de cada roda (já suavizada)

    // ---- PROTEÇÃO DA HIVE: não deixa o robô bater nas laterais da hive (precisa da pose) ----
    // O meio fica LIVRE: o robô pode passar por baixo da hive, entre as duas laterais.
    // Obstáculos (retângulos no campo, em polegadas, do Pedro Pathing Visualizer): {xMin, xMax, yMin, yMax}
    // (retângulo em volta dos pontos marcados no Visualizer, arredondado para FORA = um pouco mais seguro)
    public static double[][] OBSTACULOS = {
            {43.94, 49.17, 46.44, 96.83},   // lateral da hive VERMELHA
            {92.59, 98.00, 46.26, 95.14},   // lateral da hive AZUL
    };
    // o robô é tratado como um círculo: distância do centro do chassi até o ponto MAIS LONGE do robô
    // (canto do chassi, ou intake/torreta se sobrarem para fora). Meçam e ajustem.
    public static double MARGEM_HIVE = 1.5;    // para a essa distância antes de encostar (erro da odometria)
    public static double ZONA_FREIO_HIVE = 10; // começa a frear essa distância antes da margem
    boolean freandoHive = false;               // só para a telemetria

    // ---- FLOWERS: perto delas o robô NÃO freia. Só com o RB do gamepad 2 segurado (pegando algo)
    //      e quase encostando, ele anda a Configuracao.VEL_FLOWER_TELEOP (30%) para chegar devagar. ----
    // Retângulos {xMin, xMax, yMin, yMax} em volta de cada flower (do Pedro Pathing Visualizer)
    public static double[][] FLOWERS = {
            {43.4, 50.1, 137.7, 141.5},    // Scoring-Side FLOWER (parede de cima)
            {0.0, 3.8, 43.65, 50.35},      // Red Alliance FLOWER (parede da esquerda)
            {137.7, 141.5, 91.4, 98.1},    // Blue Alliance FLOWER (parede da direita)
            {91.15, 97.8, 0.0, 3.8},       // Audience-Side FLOWER (parede de baixo)
    };
    // distância do CENTRO do robô até a flower em que começa a ir devagar.
    // A frente do robô fica a ~9 pol do centro, então 13 = a frente a uns 4 pol da flower. Ajustem no teste.
    boolean devagarFlower = false;             // só para a telemetria

    public void rodar(double dt) {
        // leitura dos analógicos (o Y do analógico vem invertido: para frente é negativo)
        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;
        double limiteRodas = .9;   // potência máxima normal das rodas
        double limiteLento = .4;   // potência máxima no modo lento (LB do gamepad 2 segurado)

        // redefine a "frente" para onde o robô está virado agora
        if (poseConhecida && gamepad2.y) offsetHeading = follower.pose().heading();

        // PROTEÇÃO DA HIVE: corta a parte do comando que leva o robô para dentro de cada obstáculo
        freandoHive = false;
        if (Configuracao.PROTECAO_HIVE && poseConhecida && !gamepad2.back) {
            for (double[] ob : OBSTACULOS) {
                double[] c = protegerObstaculo(comandoFrente, comandoLateral, ob);
                comandoFrente = c[0];
                comandoLateral = c[1];
            }
        }

        // Sem pose conhecida: robô-cêntrico (heading 0). Com pose: field centric.
        double heading = poseConhecida ? follower.pose().heading() - offsetHeading : 0;

        // FIELD CENTRIC: gira o comando do analógico pelo ângulo contrário ao do robô.
        // Assim, "para frente" no analógico é sempre o mesmo lado do campo, não importa para onde o robô esteja virado.
        double frenteCampo  = comandoLateral * Math.sin(-heading) + comandoFrente * Math.cos(-heading);
        double lateralCampo = comandoLateral * Math.cos(-heading) - comandoFrente * Math.sin(-heading);

        lateralCampo *= 1.1; // compensa o strafe mais fraco do mecanum

        // normalização: se a soma dos comandos passar de 1, divide tudo pelo maior valor,
        // mantendo a proporção entre as rodas (senão o robô andaria torto)
        double maior = Math.max(1.0,
                Math.abs(frenteCampo) + Math.abs(lateralCampo) + Math.abs(comandoGiro));

        // LEFT_BUMPER do gamepad 2 segurado: potência do modo lento; senão a normal
        double limite = gamepad2.left_bumper ? limiteLento : limiteRodas;

        // RB do gamepad 2 segurado (pegando algo) e quase encostando numa flower: anda devagar
        devagarFlower = Configuracao.USAR_FLOWER && poseConhecida && gamepad2.right_bumper && pertoDeFlower();
        if (devagarFlower) limite = Math.min(limite, Configuracao.VEL_FLOWER_TELEOP);

        // fórmula do mecanum: cada roda soma ou subtrai frente, lateral e giro de um jeito diferente
        double alvoFE = (frenteCampo + lateralCampo + comandoGiro) / maior * limite;
        double alvoFD = (frenteCampo - lateralCampo - comandoGiro) / maior * limite;
        double alvoTE = (frenteCampo - lateralCampo + comandoGiro) / maior * limite;
        double alvoTD = (frenteCampo + lateralCampo - comandoGiro) / maior * limite;

        // SUAVIDADE: cada roda vai chegando no valor pedido aos poucos (sem trancos)
        pFE = rampa(pFE, alvoFE, dt);
        pFD = rampa(pFD, alvoFD, dt);
        pTE = rampa(pTE, alvoTE, dt);
        pTD = rampa(pTD, alvoTD, dt);

        rodaFrenteEsquerda.setPower(pFE);
        rodaFrenteDireita.setPower(pFD);
        rodaTrasEsquerda.setPower(pTE);
        rodaTrasDireita.setPower(pTD);
    }

    // true se o centro do robô está a menos de Configuracao.DIST_FLOWER de alguma flower
    boolean pertoDeFlower() {
        Pose p = follower.pose();
        for (double[] f : FLOWERS) {
            double px = Range.clip(p.x(), f[0], f[1]);
            double py = Range.clip(p.y(), f[2], f[3]);
            if (Math.hypot(p.x() - px, p.y() - py) <= Configuracao.DIST_FLOWER) return true;
        }
        return false;
    }

    // Leva "atual" em direção a "alvo", mudando no máximo Configuracao.ACELERACAO (ou Configuracao.DESACELERACAO) por segundo
    double rampa(double atual, double alvo, double dt) {
        if (dt <= 0 || dt > 0.2) dt = 0.02;   // primeiro ciclo / travada: usa um ciclo normal
        // está aumentando a força no mesmo sentido? acelera. Senão (diminuindo ou invertendo)? desacelera
        boolean aumentando = Math.abs(alvo) > Math.abs(atual) && alvo * atual >= 0;
        double passo = (aumentando ? Configuracao.ACELERACAO : Configuracao.DESACELERACAO) * dt;
        if (alvo > atual) return Math.min(alvo, atual + passo);
        return Math.max(alvo, atual - passo);
    }

    // Recebe o comando do analógico (frente, lateral) e devolve o comando "seguro" para UM obstáculo.
    // Ideia: acha o ponto do obstáculo mais perto do robô. Se o robô está perto e o comando aponta PARA ele,
    // essa parte do comando é reduzida (até zero na margem). Andar de lado e se afastar continuam livres.
    double[] protegerObstaculo(double frente, double lateral, double[] ob) {
        Pose p = follower.pose();

        // ponto do obstáculo mais perto do centro do robô
        double px = Range.clip(p.x(), ob[0], ob[1]);
        double py = Range.clip(p.y(), ob[2], ob[3]);
        double dx = p.x() - px, dy = p.y() - py;
        double dist = Math.hypot(dx, dy);
        if (dist < 1e-6) return new double[]{frente, lateral};   // "dentro" do obstáculo (odometria errada): não mexe

        // direção que AFASTA do obstáculo (vetor unitário, no campo)
        double nx = dx / dist, ny = dy / dist;

        // quanto falta para a borda do robô chegar na margem
        double folga = dist - Configuracao.RAIO_ROBO - MARGEM_HIVE;
        double k = Range.clip(folga / ZONA_FREIO_HIVE, 0, 1);   // 1 = longe (livre) ... 0 = na margem (bloqueia)
        if (k >= 1) return new double[]{frente, lateral};

        // comando do analógico em coordenadas do CAMPO
        // (a "frente" do analógico aponta para offsetHeading; a "direita" aponta para offsetHeading - 90°)
        double c = Math.cos(offsetHeading), s = Math.sin(offsetHeading);
        double vx = frente * c + lateral * s;
        double vy = frente * s - lateral * c;

        // parte do comando que vai PARA o obstáculo (negativa = indo para ele)
        double vn = vx * nx + vy * ny;
        if (vn >= 0) return new double[]{frente, lateral};   // se afastando ou de lado: livre

        // reduz só essa parte: na margem ela some, longe ela fica inteira
        vx -= vn * nx * (1 - k);
        vy -= vn * ny * (1 - k);
        freandoHive = true;

        // volta para frente/lateral do analógico
        return new double[]{vx * c + vy * s, vx * s - vy * c};
    }
}