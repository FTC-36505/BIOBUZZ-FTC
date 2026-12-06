package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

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
 *     (FullBot) Y segurar            = compressão em 0.6
 *     APERTAR OS DOIS ANALÓGICOS JUNTOS (L3 + R3) = liga/desliga a mira automática (torreta manual)
 *     analógico dir. X   = gira a torreta na mão (quando a mira está desligada ou sem pose)
 *     (FullBot) D-pad ↑ / ↓ = potência do lançador +0.02 / -0.02
 *     D-pad ←            = alvo MANUAL: alterna nectar <-> outro lado da hive
 *     D-pad →            = volta para o alvo AUTOMÁTICO (mais próximo)
 *
 * GAMEPAD 2 (piloto)
 *     analógico esq.     = anda (field centric quando a pose é conhecida)
 *     analógico dir. X   = gira
 *     LEFT_BUMPER segurar = ATIRAR ANDANDO + modo lento (soltou, desliga os dois)
 *     Y                  = redefine a "frente" para onde o robô está virado agora
 *     X                  = RESET DA POSE no canto da aliança (robô encostado no canto)
 *     (FullBot) A        = liga/desliga o intake externo
 *     (FullBot) RIGHT_BUMPER segurar = intake externo (só enquanto segura)
 *     (FullBot) B segurar = intake externo ao contrário
 */
@TeleOp(name = "Torreta Motor TeleOp", group = "Torreta")
public class TorretaTeleOp extends OpMode {

    protected Follower follower;      // odometria + seguidor de caminhos do Pedro Pathing (aqui só usamos a pose)
    protected TorretaMotor torreta;   // a torreta (mira, controle e proteções)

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

    final ElapsedTime relogio = new ElapsedTime();
    double tempoAnterior = 0;

    // ===================== INIT =====================

    @Override
    public void init() {
        // cria a odometria e a torreta
        follower = Constants.create(hardwareMap);
        torreta = new TorretaMotor(hardwareMap);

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
        dEsqAntes = gamepad1.dpad_left;
        xAntes = gamepad2.x;

        // atirar andando começa desligado (só liga segurando o LB do gamepad 2)
        TorretaConstantes.ATIRAR_ANDANDO = false;

        relogio.reset();
        tempoAnterior = 0;
    }

    // ===================== LOOP =====================

    @Override
    public void loop() {
        // dt = tempo do ciclo anterior (usado no ângulo manual)
        double agora = relogio.seconds();
        double dt = agora - tempoAnterior;
        tempoAnterior = agora;

        escolhas();

        // reset da pose no canto: X do gamepad 2, com o robô encostado no canto
        if (gamepad2.x && !xAntes) resetarNoCanto();
        xAntes = gamepad2.x;

        follower.update();   // uma vez só, antes de tudo
        Pose pose = follower.pose();

        // guarda a pose (se o TeleOp reiniciar no meio da partida, ele continua daqui)
        if (poseConhecida) PoseSalva.salvar(pose, azul, "TeleOp");

        // alvo
        if (alvoAutomatico && poseConhecida) ponto = TorretaAlvos.maisProximo(azul, pose.x(), pose.y(), ponto);
        double[] alvo = TorretaAlvos.alvo(azul, ponto);
        torreta.setAlvo(alvo[0], alvo[1]);

        // modo da torreta: automático só com pose conhecida E mira ligada. Senão, manual.
        boolean automatico = poseConhecida && mirarLigado;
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
        torreta.atualizar(pose);
        rodar();
        subsistemas();   // gancho para classes filhas (ex.: FullBot com shooter e intake)

        // telemetria: só o essencial
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
        if (poseConhecida) {
            telemetry.addData("Pose", "%.0f, %.0f, %.0f°  (%s)",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()), origemPose);
        } else {
            telemetry.addLine("SEM POSE: encoste no canto e aperte X (gamepad 2)");
        }
        torreta.adicionarTelemetria(telemetry);
        telemetry.addData("Alvo", "%s (%s)", ponto == 0 ? "nectar" : "outro lado da hive",
                alvoAutomatico ? "auto" : "manual");
        if (TorretaConstantes.ATIRAR_ANDANDO) telemetry.addLine("ATIRAR ANDANDO (robô lento)");
        telemetriaExtra();   // gancho para classes filhas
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
        // ao terminar o programa, desliga a torreta e o atirar andando
        torreta.parar();
        TorretaConstantes.ATIRAR_ANDANDO = false;
    }

    // ===================== ESCOLHAS NA PARTIDA =====================

    void escolhas() {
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

        // GAMEPAD 2, LEFT_BUMPER segurado = ATIRAR ANDANDO ligado (e as rodas ficam lentas, em rodar())
        // (o RIGHT_BUMPER do gamepad 2 agora é o intake externo)
        TorretaConstantes.ATIRAR_ANDANDO = gamepad2.left_bumper;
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

    public void rodar() {
        // leitura dos analógicos (o Y do analógico vem invertido: para frente é negativo)
        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;
        double limiteRodas = .9;   // potência máxima normal das rodas
        double trAnda = .4;        // potência máxima no modo lento (enquanto atira andando)

        // redefine a "frente" para onde o robô está virado agora
        if (poseConhecida && gamepad2.y) offsetHeading = follower.pose().heading();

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

        // fórmula do mecanum: cada roda soma ou subtrai frente, lateral e giro de um jeito diferente
        double potenciaFrenteEsquerda = (frenteCampo + lateralCampo + comandoGiro) / maior;
        double potenciaFrenteDireita  = (frenteCampo - lateralCampo - comandoGiro) / maior;
        double potenciaTrasEsquerda   = (frenteCampo - lateralCampo + comandoGiro) / maior;
        double potenciaTrasDireita    = (frenteCampo + lateralCampo - comandoGiro) / maior;

        // atirando andando (LEFT_BUMPER do gamepad 2 segurado): potência do modo lento; senão a normal
        double limite = TorretaConstantes.ATIRAR_ANDANDO ? trAnda : limiteRodas;
        rodaFrenteDireita.setPower(potenciaFrenteDireita * limite);
        rodaFrenteEsquerda.setPower(potenciaFrenteEsquerda * limite);
        rodaTrasEsquerda.setPower(potenciaTrasEsquerda * limite);
        rodaTrasDireita.setPower(potenciaTrasDireita * limite);
    }
}