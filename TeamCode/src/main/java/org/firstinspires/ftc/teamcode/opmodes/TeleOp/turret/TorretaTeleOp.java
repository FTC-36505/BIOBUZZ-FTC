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
 * TORRETA (mira por odometria) + FIELD CENTRIC
 *
 * GAMEPAD 2 = PILOTO DAS RODAS
 *   analógico esquerdo = anda | analógico direito X = gira
 *   OPTIONS            = redefine a "frente" do field centric para onde o robô está virado
 *
 * GAMEPAD 1 = TORRETA E CONFIGURAÇÕES
 *   SÓ NO INIT:
 *     Y             = define o zero da torreta (alinhe para a FRENTE do robô antes)
 *     X / B         = aliança AZUL / VERMELHA
 *   INIT e RUN:
 *     D-pad esq/dir = canto do reset: lado do nectar / outro lado
 *     BACK          = alvo AUTOMÁTICO (mais próximo) <-> alvo MANUAL (D-pad cima/baixo)
 *     D-pad cima    = (alvo manual) nectar | D-pad baixo = (alvo manual) outro lado da hive
 *     RIGHT_BUMPER  = liga/desliga ATIRAR ANDANDO
 *   SÓ NA PARTIDA:
 *     LEFT_STICK_BUTTON (clique do analógico esquerdo) = RESET DA POSE: encoste o robô no canto, alinhado, e aperte
 *     LEFT_BUMPER   = mira automática ligada/desligada
 *     analógico direito X = ângulo manual da torreta (quando não está no automático)
 *
 * O heading do reset é a variável HEADING_RESET_GRAUS na TorretaConstantes.
 * A torreta fica em MANUAL até você resetar a pose no canto, e também quando você desliga a mira (LEFT_BUMPER).
 */
@TeleOp(name = "Torreta Motor TeleOp", group = "Torreta")
public class TorretaTeleOp extends OpMode {

    Follower follower;
    TorretaMotor torreta;

    DcMotor rodaFrenteEsquerda, rodaFrenteDireita, rodaTrasEsquerda, rodaTrasDireita;

    // escolhas
    boolean azul = true;
    int lado = 0;                  // canto do reset: 0 = lado do nectar, 1 = outro lado
    int ponto = 0;                 // alvo manual: 0 = nectar, 1 = outro lado da hive
    boolean alvoAutomatico = true; // true = alvo mais próximo; false = escolhido no D-pad
    boolean mirarLigado = true;    // mira automática ligada?

    // estado
    boolean poseConhecida = false; // vira true quando você aperta Y no canto
    double offsetHeading = 0;      // "frente" do field centric
    double anguloManual = 0;       // radianos
    boolean automaticoAntes = false;

    // para detectar o momento exato do aperto
    boolean lbAntes, rbAntes, backAntes, lsbAntes;

    final ElapsedTime relogio = new ElapsedTime();
    double tempoAnterior = 0;

    // ===================== INIT =====================

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        torreta = new TorretaMotor(hardwareMap);

        rodaFrenteEsquerda = hardwareMap.get(DcMotor.class, "F-E");
        rodaFrenteDireita = hardwareMap.get(DcMotor.class, "F-D");
        rodaTrasEsquerda = hardwareMap.get(DcMotor.class, "T-E");
        rodaTrasDireita = hardwareMap.get(DcMotor.class, "T-D");
        rodaFrenteEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaFrenteDireita.setDirection(DcMotorSimple.Direction.REVERSE);
        rodaTrasEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaTrasDireita.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void init_loop() {
        if (gamepad1.y) torreta.zerarAqui();
        torreta.lerEncoder();

        // aliança: só no init
        if (gamepad1.x) azul = true;
        if (gamepad1.b) azul = false;

        escolhas();

        telemetry.addLine("Y = zero da torreta | X/B = aliança | D-pad esq/dir = canto | BACK = alvo auto/manual");
        telemetry.addLine("RIGHT_BUMPER = atirar andando | (na partida) clique analógico esq = reset da pose");
        mostrarEscolhas();
        telemetry.addData("Ângulo da torreta (~0 alinhada)", Math.toDegrees(torreta.getAngulo()));
        telemetry.addData("Falha de encoder", torreta.isFalhaEncoder());
        telemetry.update();
    }

    @Override
    public void start() {
        torreta.lerEncoder();
        anguloManual = torreta.getAngulo();   // o manual começa de onde a torreta está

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
        double agora = relogio.seconds();
        double dt = agora - tempoAnterior;
        tempoAnterior = agora;

        escolhas();

        if (gamepad1.left_bumper && !lbAntes) mirarLigado = !mirarLigado;
        lbAntes = gamepad1.left_bumper;

        // reset da pose no canto: clique do analógico esquerdo
        if (gamepad1.left_stick_button && !lsbAntes) resetarPose();
        lsbAntes = gamepad1.left_stick_button;

        follower.update();   // uma vez só, antes de tudo
        Pose pose = follower.pose();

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

        torreta.atualizar(pose);
        rodar();
        subsistemas();   // gancho para classes filhas (ex.: FullBot com shooter e intake)

        telemetry.addData("POSE", poseConhecida ? "OK" : "NÃO DEFINIDA - vá ao canto e aperte Y");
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

    /** Sobrescreva na classe filha para rodar outros subsistemas a cada ciclo. */
    protected void subsistemas() {
    }

    /** Sobrescreva na classe filha para acrescentar telemetria (não chame telemetry.update()). */
    protected void telemetriaExtra() {
    }

    @Override
    public void stop() {
        torreta.parar();
    }

    // ===================== ESCOLHAS (INIT E RUN) =====================

    void escolhas() {
        if (gamepad1.dpad_left) lado = 0;
        if (gamepad1.dpad_right) lado = 1;

        if (gamepad1.dpad_up) ponto = 0;      // só vale com o alvo em manual
        if (gamepad1.dpad_down) ponto = 1;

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
        telemetry.addData("Canto do reset", lado == 0 ? "lado do nectar" : "outro lado");
        telemetry.addData("Heading do reset (deg)", TorretaConstantes.HEADING_RESET_GRAUS);
        telemetry.addData("Escolha do alvo", alvoAutomatico ? "AUTOMÁTICA (mais próximo)" : "MANUAL (D-pad cima/baixo)");
        telemetry.addData("Atirar andando", TorretaConstantes.ATIRAR_ANDANDO ? "LIGADO" : "desligado");
    }

    // ===================== RESET DA POSE =====================

    void resetarPose() {
        Pose base = Posicoes.partida(azul, lado);   // posição X, Y do canto
        follower.setPose(new Pose(base.x(), base.y(), Math.toRadians(TorretaConstantes.HEADING_RESET_GRAUS)));
        offsetHeading = Posicoes.frenteDoCampo(azul);
        poseConhecida = true;
        torreta.resetarHistorico();
    }

    // ===================== RODAS (GAMEPAD 2, FIELD CENTRIC) =====================

    public void rodar() {
        double comandoFrente = -gamepad2.left_stick_y;
        double comandoLateral = gamepad2.left_stick_x;
        double comandoGiro = gamepad2.right_stick_x;
        double limiteRodas = .6;

        // redefine a "frente" para onde o robô está virado agora
        if (poseConhecida && gamepad2.options) offsetHeading = follower.pose().heading();

        // Sem pose conhecida: robô-cêntrico (heading 0). Com pose: field centric.
        double heading = poseConhecida ? follower.pose().heading() - offsetHeading : 0;

        double frenteCampo  = comandoLateral * Math.sin(-heading) + comandoFrente * Math.cos(-heading);
        double lateralCampo = comandoLateral * Math.cos(-heading) - comandoFrente * Math.sin(-heading);

        lateralCampo *= 1.1; // compensa o strafe mais fraco do mecanum

        double maior = Math.max(1.0,
                Math.abs(frenteCampo) + Math.abs(lateralCampo) + Math.abs(comandoGiro));

        double potenciaFrenteEsquerda = (frenteCampo + lateralCampo + comandoGiro) / maior;
        double potenciaFrenteDireita  = (frenteCampo - lateralCampo - comandoGiro) / maior;
        double potenciaTrasEsquerda   = (frenteCampo - lateralCampo + comandoGiro) / maior;
        double potenciaTrasDireita    = (frenteCampo + lateralCampo - comandoGiro) / maior;

        rodaFrenteDireita.setPower(potenciaFrenteDireita * limiteRodas);
        rodaFrenteEsquerda.setPower(potenciaFrenteEsquerda * limiteRodas);
        rodaTrasEsquerda.setPower(potenciaTrasEsquerda * limiteRodas);
        rodaTrasDireita.setPower(potenciaTrasDireita * limiteRodas);
    }
}