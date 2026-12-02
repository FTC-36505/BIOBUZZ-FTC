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
 *   init()       -> cria o follower (odometria), a torreta e os motores das rodas;
 *   init_loop()  -> antes do play: zera a torreta, escolhe a aliança e mostra a telemetria;
 *   start()      -> no play: decide de onde vem a pose do robô;
 *   loop()       -> a cada ciclo: atualiza a odometria, a torreta e as rodas.
 *
 * DE ONDE VEM A POSE DO ROBÔ:
 *   1. Se o auto salvou a pose (PoseSalva) há pouco tempo, o TeleOp CONTINUA DELA. Não precisa resetar.
 *   2. Senão, a torreta fica em MANUAL até você resetar no canto (clique do analógico esquerdo).
 *   O reset usa UM ponto por aliança (Posicoes.RESET_VERMELHO / RESET_AZUL).
 *
 * GAMEPAD 2 = PILOTO DAS RODAS
 *   analógico esquerdo = anda | analógico direito X = gira
 *   FIELD CENTRIC: a frente depende da aliança escolhida no init (vermelha = 0°, azul = 180°),
 *                  definida em Posicoes.FRENTE_VERMELHA_GRAUS / FRENTE_AZUL_GRAUS.
 *                  Empurrar o analógico para frente leva o robô sempre para esse lado do campo.
 *                  Só vale com a pose conhecida; antes disso o drive é robô-cêntrico.
 *   Y                  = (opcional) redefine a "frente" para onde o robô está virado agora
 *   RIGHT_BUMPER       = modo lento (as rodas usam menos potência, para movimentos precisos)
 *
 * GAMEPAD 1 = TORRETA E CONFIGURAÇÕES
 *   SÓ NO INIT:
 *     Y             = define o zero da torreta (alinhe para a FRENTE do robô antes)
 *     X / B         = aliança AZUL / VERMELHA
 *     A             = usar / não usar a pose salva pelo auto (se existir)
 *   INIT e RUN:
 *     BACK          = alvo AUTOMÁTICO (mais próximo) <-> alvo MANUAL (D-pad cima/baixo)
 *     D-pad cima    = (alvo manual) nectar | D-pad baixo = (alvo manual) outro lado da hive
 *     RIGHT_BUMPER  = liga/desliga ATIRAR ANDANDO
 *   SÓ NA PARTIDA:
 *     LEFT_STICK_BUTTON (clique do analógico esquerdo) = RESET DA POSE no canto da sua aliança
 *     LEFT_BUMPER   = mira automática ligada/desligada
 *     analógico direito X = ângulo manual da torreta (quando não está no automático)
 *
 * A torreta fica em MANUAL quando a pose não é conhecida e quando você desliga a mira (LEFT_BUMPER).
 */
@TeleOp(name = "Torreta Motor TeleOp", group = "Torreta")
public class TorretaTeleOp extends OpMode {

    Follower follower;      // odometria + seguidor de caminhos do Pedro Pathing (aqui só usamos a pose)
    TorretaMotor torreta;   // a torreta (mira, controle e proteções)

    DcMotor rodaFrenteEsquerda, rodaFrenteDireita, rodaTrasEsquerda, rodaTrasDireita;

    // escolhas
    protected boolean azul = true;          // aliança escolhida (true = azul, false = vermelha)
    int ponto = 0;                 // alvo manual: 0 = nectar, 1 = outro lado da hive
    boolean alvoAutomatico = true; // true = alvo mais próximo; false = escolhido no D-pad
    boolean mirarLigado = true;    // mira automática ligada?
    boolean usarPoseSalva = true;  // usar a pose do auto, se existir

    // estado
    boolean poseConhecida = false; // true quando o robô sabe onde está (pose do auto ou reset no canto)
    String origemPose = "-";       // texto para a telemetria: de onde veio a pose
    double offsetHeading = 0;      // "frente" do field centric
    double anguloManual = 0;       // radianos
    boolean automaticoAntes = false; // modo do ciclo anterior (para detectar a troca automático -> manual)

    // para detectar o momento exato do aperto (o botão só conta na hora em que passa de solto para apertado)
    boolean aAntes, lbAntes, rbAntes, backAntes, lsbAntes;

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
    }

    @Override
    public void init_loop() {
        // enquanto Y estiver apertado, a posição atual da torreta passa a ser o "zero" (frente do robô)
        if (gamepad1.y) torreta.zerarAqui();
        torreta.lerEncoder();

        // aliança: só no init
        if (gamepad1.x) azul = true;
        if (gamepad1.b) azul = false;

        // usar ou não a pose do auto
        if (gamepad1.a && !aAntes) usarPoseSalva = !usarPoseSalva;
        aAntes = gamepad1.a;

        escolhas();

        telemetry.addLine("Y = zero da torreta | X/B = aliança | A = usar pose do auto | BACK = alvo auto/manual");
        telemetry.addLine("RIGHT_BUMPER = atirar andando | (na partida) clique analógico esq = reset no canto");
        mostrarEscolhas();

        // mostra se existe uma pose salva pelo auto e se ela será usada
        if (PoseSalva.valida(TorretaConstantes.POSE_SALVA_VALIDADE_S)) {
            Pose s = PoseSalva.pose;
            telemetry.addData("Pose do auto", "DISPONÍVEL: %.1f, %.1f, %.1f deg (há %.0f s)",
                    s.x(), s.y(), Math.toDegrees(s.heading()), PoseSalva.idadeSegundos());
            telemetry.addData("Vai usar a pose do auto?",
                    usarPoseSalva ? "SIM (A = não usar)" : "NÃO: vai resetar no canto (A = usar)");
        } else {
            telemetry.addData("Pose do auto", "não disponível: a torreta fica em MANUAL até resetar no canto");
        }

        telemetry.addData("Ângulo da torreta (~0 alinhada)", Math.toDegrees(torreta.getAngulo()));
        telemetry.addData("Falha de encoder", torreta.isFalhaEncoder());
        telemetry.update();
    }

    @Override
    public void start() {
        torreta.lerEncoder();
        anguloManual = torreta.getAngulo();   // o manual começa de onde a torreta está

        // pose inicial: a do auto, se existir; senão desconhecida até resetar no canto
        if (usarPoseSalva && PoseSalva.valida(TorretaConstantes.POSE_SALVA_VALIDADE_S)) {
            follower.setPose(PoseSalva.pose);
            poseConhecida = true;
            origemPose = "pose do auto";
        } else {
            poseConhecida = false;
            origemPose = "-";
        }
        // frente do field centric = a da aliança escolhida
        offsetHeading = Posicoes.frenteDoCampo(azul);
        torreta.resetarHistorico();

        // evita que um botão ainda apertado do init dispare algo no começo
        lbAntes = gamepad1.left_bumper;
        rbAntes = gamepad1.right_bumper;
        backAntes = gamepad1.back;
        lsbAntes = gamepad1.left_stick_button;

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

        // liga/desliga a mira automática
        if (gamepad1.left_bumper && !lbAntes) mirarLigado = !mirarLigado;
        lbAntes = gamepad1.left_bumper;

        // reset da pose no canto: clique do analógico esquerdo
        if (gamepad1.left_stick_button && !lsbAntes) resetarPose();
        lsbAntes = gamepad1.left_stick_button;

        follower.update();   // uma vez só, antes de tudo
        Pose pose = follower.pose();

        // guarda a pose (se o TeleOp reiniciar no meio da partida, ele continua daqui)
        if (poseConhecida) PoseSalva.salvar(pose);

        // alvo
        if (alvoAutomatico) ponto = TorretaAlvos.maisProximo(azul, pose.x(), pose.y(), ponto);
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

        // telemetria no Driver Station
        telemetry.addData("POSE", poseConhecida ? "OK (" + origemPose + ")"
                : "NÃO DEFINIDA - vá ao canto e clique no analógico esquerdo");
        telemetry.addData("Modo da torreta", automatico ? "AUTOMÁTICO" : "MANUAL");
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        mostrarEscolhas();
        telemetry.addData("Alvo em uso", ponto == 0 ? "0 - nectar" : "1 - outro lado da hive");
        telemetry.addData("Alvo (x, y)", "%.1f, %.1f", alvo[0], alvo[1]);
        torreta.adicionarTelemetria(telemetry);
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
        // ao terminar o programa, desliga a torreta
        torreta.parar();
    }

    // ===================== ESCOLHAS (INIT E RUN) =====================

    void escolhas() {
        if (gamepad1.dpad_up) ponto = 0;      // só vale com o alvo em manual
        if (gamepad1.dpad_down) ponto = 1;

        // alterna entre alvo automático e manual
        if (gamepad1.back && !backAntes) alvoAutomatico = !alvoAutomatico;
        backAntes = gamepad1.back;

        // atirar andando
        if (gamepad1.right_bumper && !rbAntes) {
            TorretaConstantes.ATIRAR_ANDANDO = !TorretaConstantes.ATIRAR_ANDANDO;
        }
        rbAntes = gamepad1.right_bumper;
    }

    void mostrarEscolhas() {
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
        telemetry.addData("Frente do field centric (deg)", "%.0f",
                Math.toDegrees(poseConhecida ? offsetHeading : Posicoes.frenteDoCampo(azul)));
        telemetry.addData("Escolha do alvo", alvoAutomatico ? "AUTOMÁTICA (mais próximo)" : "MANUAL (D-pad cima/baixo)");
        telemetry.addData("Atirar andando", TorretaConstantes.ATIRAR_ANDANDO ? "LIGADO" : "desligado");
    }

    // ===================== RESET DA POSE (UM PONTO POR ALIANÇA) =====================

    void resetarPose() {
        follower.setPose(Posicoes.reset(azul));          // canto da arena, com o heading certo
        offsetHeading = Posicoes.frenteDoCampo(azul);
        poseConhecida = true;
        origemPose = "reset no canto";
        torreta.resetarHistorico();
    }

    // ===================== RODAS (GAMEPAD 2, FIELD CENTRIC) =====================

    public void rodar() {
        // leitura dos analógicos (o Y do analógico vem invertido: para frente é negativo)
        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;
        double limiteRodas = .9;   // potência máxima normal das rodas
        double trAnda = .4;        // potência máxima no modo lento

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

        // com o RIGHT_BUMPER apertado usa a potência do modo lento; senão a potência normal
        if (gamepad2.right_bumper) {
            rodaFrenteDireita.setPower(potenciaFrenteDireita * trAnda);
            rodaFrenteEsquerda.setPower(potenciaFrenteEsquerda * trAnda);
            rodaTrasEsquerda.setPower(potenciaTrasEsquerda * trAnda);
            rodaTrasDireita.setPower(potenciaTrasDireita * trAnda);
        }

        else {
            rodaFrenteDireita.setPower(potenciaFrenteDireita * limiteRodas);
            rodaFrenteEsquerda.setPower(potenciaFrenteEsquerda * limiteRodas);
            rodaTrasEsquerda.setPower(potenciaTrasEsquerda * limiteRodas);
            rodaTrasDireita.setPower(potenciaTrasDireita * limiteRodas);
        }
    }
}