package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TESTE DOS PODS usando o FIELD CENTRIC DO PRÓPRIO PEDRO (ManualDrive.fieldCentric).
 * Neste modo o follower é quem manda nas rodas. Não use motor.setPower() junto.
 *
 * GAMEPAD 1:
 *   analógico esquerdo = anda | analógico direito X = gira
 *   Y                  = reset (pose = 0, 0, 0)
 *   D-pad cima/baixo   = potência das rodas +/- 0.01
 *   X                  = inicia o TESTE DE SINAL da FRENTE (depois empurre o robô ~20 pol para a frente)
 *   B                  = inicia o TESTE DE SINAL da ESQUERDA (depois empurre o robô ~20 pol para a esquerda)
 *
 * TESTE DOS SINAIS DO DRIVE (aperte Y com o robô reto antes):
 *   1. Analógico esquerdo para FRENTE  -> o robô deve ir para a frente.   Se for para trás: SINAL_FRENTE = -1
 *   2. Analógico esquerdo para a DIREITA -> o robô deve ir para a direita. Se for para a esquerda: SINAL_LATERAL = -1
 *   3. Analógico direito para a DIREITA -> o robô deve girar no sentido horário. Se for anti-horário: SINAL_GIRO = -1
 *   4. Gire o robô uns 90° e empurre o analógico para frente: ele deve continuar indo para o MESMO lado do campo.
 *      Se sair do lado errado ou fizer curva: SINAL_HEADING = -1
 *
 * A POSE RELATIVA zera sempre que você aperta Y (reset por software), mesmo que o setPose não funcione.
 */
@Disabled
public class TestePods extends OpMode {

    // ===== SINAIS DO DRIVE (troque 1 por -1 se algum teste acima falhar) =====
    static final double SINAL_FRENTE = 1;
    static final double SINAL_LATERAL = 1;
    static final double SINAL_GIRO = 1;
    static final double SINAL_HEADING = 1;

    Follower follower;
    boolean yAntes = false;
    boolean xAntes = false, bAntes = false;
    boolean add = false, rmv = false;
    double limiteRodas = .6;

    // reset por software
    double offX = 0, offY = 0, offH = 0;
    int resets = 0;
    String setPoseAplicou = "(ainda não apertou Y)";

    // teste de sinal dos pods
    int tipoTeste = 0;          // 0 = nenhum, 1 = frente, 2 = esquerda
    double baseX = 0, baseY = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void init_loop() {
        follower.update();
        mostrar();
        telemetry.update();
    }

    @Override
    public void start() {
        yAntes = gamepad1.y;
        xAntes = gamepad1.x;
        bAntes = gamepad1.b;
    }

    @Override
    public void loop() {
        if (gamepad1.y && !yAntes) resetar();
        yAntes = gamepad1.y;
        if (gamepad1.x && !xAntes) iniciarTeste(1);
        xAntes = gamepad1.x;
        if (gamepad1.b && !bAntes) iniciarTeste(2);
        bAntes = gamepad1.b;

        if (gamepad1.dpad_up && !add) limiteRodas += .01;
        else if (gamepad1.dpad_down && !rmv) limiteRodas -= .01;
        add = gamepad1.dpad_up;
        rmv = gamepad1.dpad_down;

        // drive do Pedro: field centric usando o heading RELATIVO (zera no reset)
        DrivePowers powers = ManualDrive.fieldCentric(
                SINAL_FRENTE * -gamepad1.left_stick_y * limiteRodas,
                SINAL_LATERAL * gamepad1.left_stick_x * limiteRodas,
                SINAL_GIRO * gamepad1.right_stick_x * limiteRodas,
                SINAL_HEADING * headingRelativo()
        );
        follower.manual(powers);
        follower.update();   // uma vez por ciclo

        mostrar();
        telemetry.update();
    }

    void resetar() {
        resets++;
        follower.setPose(new Pose(0, 0, 0));
        follower.update();                 // aplica logo, igual no seu auto
        Pose bruta = follower.pose();

        // guarda a pose bruta de agora: a "relativa" parte daqui
        offX = bruta.x();
        offY = bruta.y();
        offH = bruta.heading();

        boolean aplicou = Math.abs(bruta.x()) < 0.5 && Math.abs(bruta.y()) < 0.5
                && Math.abs(Math.toDegrees(wrap(bruta.heading()))) < 2;
        setPoseAplicou = aplicou ? "SIM (pose bruta foi para ~0)"
                : "NÃO (pose bruta continuou em " + String.format("%.1f, %.1f, %.1f deg",
                bruta.x(), bruta.y(), Math.toDegrees(bruta.heading())) + ")";

        // reiniciar o teste de sinal, porque a pose mudou
        tipoTeste = 0;
    }

    double relX() {
        return follower.pose().x() - offX;
    }

    double relY() {
        return follower.pose().y() - offY;
    }

    void iniciarTeste(int tipo) {
        tipoTeste = tipo;
        baseX = relX();
        baseY = relY();
    }

    /** Diz se a direção dos pods está certa, a partir do quanto o robô andou desde que o teste começou. */
    String veredito() {
        if (tipoTeste == 0) return "aperte X (testar FRENTE) ou B (testar ESQUERDA)";
        double dx = relX() - baseX;
        double dy = relY() - baseY;
        if (Math.hypot(dx, dy) < 8) return "empurre mais (pelo menos 8 pol, sem girar o robô)";

        if (tipoTeste == 1) {   // empurrou para a FRENTE: o x deve aumentar
            if (Math.abs(dy) > Math.abs(dx)) return "PODS TROCADOS? andou para a frente e o y mexeu mais que o x";
            return dx > 0 ? "x aumentou: X_POD_DIRECAO está CERTA"
                    : "x DIMINUIU: INVERTA X_POD_DIRECAO (FORWARD <-> REVERSED)";
        } else {                // empurrou para a ESQUERDA: o y deve aumentar
            if (Math.abs(dx) > Math.abs(dy)) return "PODS TROCADOS? andou para o lado e o x mexeu mais que o y";
            return dy > 0 ? "y aumentou: Y_POD_DIRECAO está CERTA"
                    : "y DIMINUIU: INVERTA Y_POD_DIRECAO (FORWARD <-> REVERSED)";
        }
    }

    double headingRelativo() {
        return wrap(follower.pose().heading() - offH);
    }

    static double wrap(double r) {
        return Math.atan2(Math.sin(r), Math.cos(r));
    }

    void mostrar() {
        Pose p = follower.pose();
        telemetry.addLine("Y = reset | X/B = teste de sinal dos pods | D-pad cima/baixo = potência");
        telemetry.addData("Y detectado (vezes)", resets);
        telemetry.addData("setPose aplicou?", setPoseAplicou);
        telemetry.addData("Limite Rodas", "%.2f", limiteRodas);
        telemetry.addLine("--- TESTE DE SINAL DOS PODS (X = frente, B = esquerda) ---");
        telemetry.addData("Veredito", veredito());
        telemetry.addLine("--- POSE RELATIVA (zera no Y, sempre) ---");
        telemetry.addData("x rel (in)", "%.2f", p.x() - offX);
        telemetry.addData("y rel (in)", "%.2f", p.y() - offY);
        telemetry.addData("heading rel (deg)", "%.1f", Math.toDegrees(headingRelativo()));
        telemetry.addLine("--- POSE BRUTA (do follower) ---");
        telemetry.addData("x (in)", "%.2f", p.x());
        telemetry.addData("y (in)", "%.2f", p.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
    }
}