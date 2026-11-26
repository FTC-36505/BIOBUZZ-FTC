package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TORRETA + FIELD CENTRIC (a pose só é conhecida depois de apertar Y no canto)
 *
 * INIT:
 *   Y            = define o zero da torreta (alinhe para a FRENTE do robô antes)
 *   X / B        = aliança AZUL / VERMELHA
 *   D-pad esq.   = canto/lado: lado do nectar
 *   D-pad dir.   = canto/lado: outro lado
 *   D-pad cima   = alvo 0 (nectar)   |  D-pad baixo = alvo 1 (outro lado da hive)
 *   RIGHT_BUMPER = heading do robô no reset: 0 -> 90 -> 180 -> 270 (padrão: 0 azul, 180 vermelha)
 *   A            = volta o heading do reset para o padrão da aliança
 *
 * RUN:
 *   Y            = RESET DA POSE: encoste o robô no canto (alinhado, como na partida) e aperte.
 *                  Enquanto não apertar, a torreta fica em MANUAL e o drive é robô-cêntrico.
 *   LEFT_BUMPER  = liga/desliga o modo automático (desligado = MANUAL)
 *   MANUAL       = gamepad2 RIGHT_STICK_X (esquerda = anti-horário, direita = horário)
 *   OPTIONS      = redefine a "frente" do field centric para o heading atual do robô
 *   RIGHT_BUMPER / A = escolhem o heading do reset (igual ao init)
 */
@TeleOp(name = "Torreta + Field Centric", group = "Tuning")
public class turretCadu extends OpMode {

    Follower follower;
    Torreta torreta;

    DcMotor rodaFrenteEsquerda, rodaFrenteDireita, rodaTrasEsquerda, rodaTrasDireita;

    boolean azul = true;
    int lado = 0;          // 0 = lado do nectar, 1 = outro lado
    int ponto = 0;         // alvo: 0 = nectar, 1 = outro lado da hive

    boolean poseConhecida = false;  // vira true quando você aperta Y no canto
    boolean yAntes = false;
    boolean bumperAntes = false;
    double offsetHeading = 0;

    double headingGraus = 0;        // heading usado no reset: 0, 90, 180 ou 270
    boolean headingManual = false;  // true se você escolheu com o RIGHT_BUMPER
    boolean rbAntes = false;

    // ===================== INIT =====================

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        torreta = new Torreta(hardwareMap, follower);

        rodaFrenteEsquerda = hardwareMap.get(DcMotor.class, "F-E");
        rodaFrenteDireita = hardwareMap.get(DcMotor.class, "F-D");
        rodaTrasEsquerda = hardwareMap.get(DcMotor.class, "T-E");
        rodaTrasDireita = hardwareMap.get(DcMotor.class, "T-D");
        rodaFrenteEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaFrenteDireita.setDirection(DcMotorSimple.Direction.REVERSE);
        rodaTrasEsquerda.setDirection(DcMotorSimple.Direction.FORWARD);
        rodaTrasDireita.setDirection(DcMotorSimple.Direction.REVERSE);

        torreta.escolherAlvo(azul, ponto);
    }

    @Override
    public void init_loop() {
        if (gamepad1.y) torreta.zerar();

        if (gamepad1.x) azul = true;
        if (gamepad1.b) azul = false;
        if (gamepad1.dpad_left) lado = 0;
        if (gamepad1.dpad_right) lado = 1;
        if (gamepad1.dpad_up) ponto = 0;
        if (gamepad1.dpad_down) ponto = 1;
        torreta.escolherAlvo(azul, ponto);
        escolherHeading();

        telemetry.addLine("Y = zero da torreta | X/B = aliança | D-pad esq/dir = canto | cima/baixo = alvo");
        telemetry.addLine("RIGHT_BUMPER = heading do reset (0/90/180/270) | A = padrão");
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
        telemetry.addData("Canto do reset", lado == 0 ? "lado do nectar" : "outro lado");
        telemetry.addData("Heading do reset (deg)", headingGraus);
        telemetry.addData("Ângulo da torreta (~0 alinhada)", Math.toDegrees(torreta.anguloDaTorreta()));
        telemetry.update();
    }

    @Override
    public void start() {
        yAntes = gamepad1.y;                 // evita reset sem querer se o Y ainda estiver apertado
        bumperAntes = gamepad1.left_bumper;
        rbAntes = gamepad1.right_bumper;
    }

    // ===================== LOOP =====================

    @Override
    public void loop() {
        // escolhas durante a partida
        if (gamepad1.x) azul = true;
        if (gamepad1.b) azul = false;
        if (gamepad1.dpad_left) lado = 0;
        if (gamepad1.dpad_right) lado = 1;
        if (gamepad1.dpad_up) ponto = 0;
        if (gamepad1.dpad_down) ponto = 1;
        torreta.escolherAlvo(azul, ponto);
        escolherHeading();

        // liga/desliga a torreta (só na hora que aperta)
        if (gamepad1.left_bumper && !bumperAntes) torreta.ligada = !torreta.ligada;
        bumperAntes = gamepad1.left_bumper;

        // Y = reset da pose no canto (só na hora que aperta)
        if (gamepad1.y && !yAntes) resetarPose();
        yAntes = gamepad1.y;

        follower.update();   // uma vez só, antes de tudo

        // Automático só com pose conhecida E torreta ligada. Senão, manual.
        boolean automatico = poseConhecida && torreta.ligada;
        if (automatico) {
            torreta.update();
        } else {
            torreta.manual(-gamepad2.right_stick_x);   // stick p/ direita = horário (ângulo negativo)
        }

        rodar();

        Pose p = follower.pose();
        telemetry.addData("POSE", poseConhecida ? "OK" : "NÃO DEFINIDA - vá ao canto e aperte Y");
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
        telemetry.addData("Canto do reset", lado == 0 ? "lado do nectar" : "outro lado");
        telemetry.addData("Heading do reset (deg)", headingGraus);
        telemetry.addData("Alvo", ponto == 0 ? "0 - nectar" : "1 - outro lado da hive");
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Distância até o alvo (in)", torreta.distancia);
        telemetry.addData("Modo da torreta", automatico ? "AUTOMÁTICO" : "MANUAL");
        telemetry.addData("Automático ligado (bumper)", torreta.ligada);
        telemetry.addData("Ângulo desejado (deg)", Math.toDegrees(torreta.anguloAlvo));
        telemetry.addData("Ângulo atual (deg)", Math.toDegrees(torreta.angulo));
        telemetry.addData("Erro (deg)", Math.toDegrees(torreta.erro));
        telemetry.addData("Alcançável", torreta.alcancavel);
        telemetry.addData("Apontada", torreta.apontada);
        telemetry.addData("FALHA DE ENCODER", torreta.falhaEncoder);
        telemetry.update();
    }

    @Override
    public void stop() {
        torreta.parar();
    }

    // ===================== RESET DA POSE =====================

    void resetarPose() {
        Pose base = Posicoes.partida(azul, lado);   // posição X, Y do canto
        follower.setPose(new Pose(base.x(), base.y(), Math.toRadians(headingGraus)));
        offsetHeading = Posicoes.frenteDoCampo(azul);
        poseConhecida = true;
    }

    // Escolhe o heading do reset entre 0, 90, 180 e 270 graus
    void escolherHeading() {
        if (gamepad1.a) headingManual = false;
        if (gamepad1.right_bumper && !rbAntes) {
            headingGraus = (headingGraus + 90) % 360;
            headingManual = true;
        }
        rbAntes = gamepad1.right_bumper;
        if (!headingManual) headingGraus = azul ? 0 : 180;   // padrão segue a aliança
    }

    // ===================== RODAS =====================

    public void rodar() {
        double comandoFrente = -gamepad1.left_stick_y;
        double comandoLateral = gamepad1.left_stick_x;
        double comandoGiro = gamepad1.right_stick_x;
        double limiteRodas = .6;

        // redefine a "frente" para onde o robô está virado agora
        if (poseConhecida && gamepad1.options) offsetHeading = follower.pose().heading();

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