package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.testes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.Posicoes;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TORRETA + FIELD CENTRIC
 *
 * INIT:
 *   Y            = zera a torreta (alinhe para a FRENTE do robô antes)
 *   X / B        = aliança AZUL / VERMELHA
 *   D-pad cima   = alvo 0 (nectar)   |  D-pad baixo = alvo 1 (outro lado da hive)
 *   RIGHT_BUMPER = heading do reset: 0 -> 90 -> 180 -> 270
 *   A            = volta o heading para o padrão (vermelha 90, azul 270)
 *
 * RUN:
 *   Y            = RESET DA POSE no canto da arena
 *                  (vermelha: 9.5, 9.0, 90° | azul: 132.7, 132.7, 270°).
 *                  Enquanto não apertar, torreta MANUAL e drive robô-cêntrico.
 *   LEFT_BUMPER  = liga/desliga o modo automático
 *   MANUAL       = gamepad2 RIGHT_STICK_X
 *   OPTIONS      = redefine a "frente" do field centric para o heading atual
 */
@TeleOp(name = "Torreta + Field Centric", group = "Tuning")
public class turretCadu extends OpMode {

    protected Follower follower;
    protected Torreta torreta;

    DcMotor rodaFrenteEsquerda, rodaFrenteDireita, rodaTrasEsquerda, rodaTrasDireita;

    boolean azul = true;
    int ponto = 0;         // alvo: 0 = nectar, 1 = outro lado da hive

    boolean poseConhecida = false;
    boolean yAntes = false;
    boolean bumperAntes = false;
    double offsetHeading = 0;

    double headingGraus = 270;      // heading usado no reset
    boolean headingManual = false;
    boolean rbAntes = false;

    // ===================== GANCHOS PARA CLASSES FILHAS (ex.: FullBot) =====================

    protected void subsistemas() {}
    protected void telemetriaExtra() {}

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

        escolhasDePartida();
        escolherHeading();

        telemetry.addLine("Y = zero da torreta | X/B = aliança | D-pad cima/baixo = alvo");
        telemetry.addLine("RIGHT_BUMPER = heading do reset (0/90/180/270) | A = padrão");
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
        telemetry.addData("Ponto de reset", "%.1f, %.1f", Posicoes.reset(azul).x(), Posicoes.reset(azul).y());
        telemetry.addData("Heading do reset (deg)", headingGraus);
        telemetry.addData("Ângulo da torreta (~0 alinhada)", Math.toDegrees(torreta.anguloDaTorreta()));
        telemetry.update();
    }

    @Override
    public void start() {
        yAntes = gamepad1.y;
        bumperAntes = gamepad1.left_bumper;
        rbAntes = gamepad1.right_bumper;

        // Se veio do autônomo, continua da pose dele
        if (PoseSalva.pose != null) {
            follower.setPose(PoseSalva.pose);
            offsetHeading = Posicoes.frenteDoCampo(azul);
            poseConhecida = true;
        }
    }

    // ===================== LOOP =====================

    @Override
    public void loop() {
        escolhasDePartida();

        if (gamepad1.left_bumper && !bumperAntes) torreta.ligada = !torreta.ligada;
        bumperAntes = gamepad1.left_bumper;

        if (gamepad1.y && !yAntes) resetarPose();
        yAntes = gamepad1.y;

        follower.update();   // uma vez só, antes de tudo

        boolean automatico = poseConhecida && torreta.ligada;
        if (automatico) {
            torreta.update();
        } else {
            torreta.manual(-gamepad2.right_stick_x);
        }

        rodar();
        subsistemas();

        Pose p = follower.pose();
        telemetry.addData("POSE", poseConhecida ? "OK" : "NÃO DEFINIDA - vá ao canto e aperte Y");
        telemetry.addData("Aliança", azul ? "AZUL" : "VERMELHA");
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
        telemetriaExtra();
        telemetry.update();
    }

    @Override
    public void stop() {
        torreta.parar();
    }

    // ===================== AUXILIARES =====================

    void escolhasDePartida() {
        if (gamepad1.x) azul = true;
        if (gamepad1.b) azul = false;
        if (gamepad1.dpad_up) ponto = 0;
        if (gamepad1.dpad_down) ponto = 1;
        torreta.escolherAlvo(azul, ponto);
    }

    void resetarPose() {
        Pose base = Posicoes.reset(azul);   // canto da arena
        follower.setPose(new Pose(base.x(), base.y(), Math.toRadians(headingGraus)));
        offsetHeading = Posicoes.frenteDoCampo(azul);
        poseConhecida = true;
    }

    // Escolhe o heading do reset (usar só no init)
    void escolherHeading() {
        if (gamepad1.a) headingManual = false;
        if (gamepad1.right_bumper && !rbAntes) {
            headingGraus = (headingGraus + 90) % 360;
            headingManual = true;
        }
        rbAntes = gamepad1.right_bumper;
        if (!headingManual) headingGraus = azul ? 270 : 90;   // padrão segue a aliança
    }

    // ===================== RODAS =====================

    public void rodar() {
        double comandoFrente = -gamepad1.left_stick_y;
        double comandoLateral = gamepad1.left_stick_x;
        double comandoGiro = gamepad1.right_stick_x;
        double limiteRodas = .8;

        if (poseConhecida && gamepad1.options) offsetHeading = follower.pose().heading();

        double heading = poseConhecida ? follower.pose().heading() - offsetHeading : 0;

        double frenteCampo  = comandoLateral * Math.sin(-heading) + comandoFrente * Math.cos(-heading);
        double lateralCampo = comandoLateral * Math.cos(-heading) - comandoFrente * Math.sin(-heading);
        lateralCampo *= 1.1;

        double maior = Math.max(1.0,
                Math.abs(frenteCampo) + Math.abs(lateralCampo) + Math.abs(comandoGiro));

        rodaFrenteEsquerda.setPower((frenteCampo + lateralCampo + comandoGiro) / maior * limiteRodas);
        rodaFrenteDireita.setPower((frenteCampo - lateralCampo - comandoGiro) / maior * limiteRodas);
        rodaTrasEsquerda.setPower((frenteCampo - lateralCampo + comandoGiro) / maior * limiteRodas);
        rodaTrasDireita.setPower((frenteCampo + lateralCampo - comandoGiro) / maior * limiteRodas);
    }
}