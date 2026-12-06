package org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.PoseSalva;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaAlvos;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * AutoBase
 *
 * Tudo que é IGUAL nos 6 autos fica aqui, para cada auto só dizer:
 *   - a aliança (azul() = true/false),
 *   - a pose de partida (inicio()),
 *   - o nome (nome()),
 *   - a sequência de caminhos (rotina()).
 *
 * O que a base faz:
 *   INIT:
 *     - cria o follower e coloca a pose de partida (calibra a odometria);
 *     - cria a torreta. Se ainda não tem zero (robô acabou de ligar), mostra o aviso:
 *       vire a torreta para a FRENTE do robô e aperte Y no gamepad 1.
 *       Sem zero a torreta fica DESLIGADA (segurança: não gira sem saber onde está);
 *     - salva a pose de partida + aliança (PoseSalva) para o TeleOp.
 *   PARTIDA:
 *     - segue os caminhos (Scheduler);
 *     - a torreta MIRA o alvo mais próximo da aliança o tempo todo;
 *     - salva a pose a cada ciclo: quando o auto termina, o TeleOp continua da pose FINAL,
 *       já sabendo a aliança.
 */
public abstract class AutoBase extends LinearOpMode {

    protected Follower follower;
    protected TorretaMotor torreta;
    private int ponto = -1;   // alvo da torreta (-1 = ainda não escolhido)

    /** true = aliança azul, false = vermelha. */
    protected abstract boolean azul();

    /** Pose de partida do auto. */
    protected abstract Pose inicio();

    /** Nome do auto (aparece na telemetria e no TeleOp). */
    protected abstract String nome();

    /** Sequência de caminhos do auto. */
    protected abstract Command rotina();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(inicio());
        follower.update();

        torreta = new TorretaMotor(hardwareMap);

        // ===================== INIT =====================
        // (a torreta NÃO se mexe aqui; só depois do play)
        while (opModeInInit()) {
            if (gamepad1.y) torreta.zerarAqui();
            torreta.lerEncoder();

            // mantém a pose de partida salva: se vocês só derem INIT e depois abrirem o TeleOp,
            // ele já começa sabendo onde o robô está e qual é a aliança
            PoseSalva.salvar(inicio(), azul(), nome());

            telemetry.addData(nome(), azul() ? "AZUL" : "VERMELHA");
            if (!torreta.isZeroValido()) {
                telemetry.addLine(">>> TORRETA SEM ZERO: vire para a FRENTE e aperte Y <<<");
                telemetry.addLine("(sem zero a torreta fica DESLIGADA no auto)");
            } else {
                telemetry.addData("Torreta", "%.0f° (virada p/ frente = 0)  [Y zera de novo]",
                        Math.toDegrees(torreta.getAngulo()));
                if (torreta.isFalhaEncoder()) telemetry.addLine("FALHA DE ENCODER: vire para a frente e aperte Y");
            }
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ===================== PARTIDA =====================
        torreta.resetarHistorico();
        Scheduler.schedule(rotina());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            Pose pose = follower.pose();
            PoseSalva.salvar(pose, azul(), nome());   // a última fica sendo a pose FINAL do auto
            mirar(pose);

            telemetry.addData("Pose", "%.0f, %.0f, %.0f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            torreta.adicionarTelemetria(telemetry);
            telemetry.update();
        }

        torreta.parar();
    }

    // A torreta mira o alvo mais próximo da aliança (mesma lógica do TeleOp)
    private void mirar(Pose pose) {
        ponto = TorretaAlvos.maisProximo(azul(), pose.x(), pose.y(), ponto);
        double[] alvo = TorretaAlvos.alvo(azul(), ponto);
        torreta.setAlvo(alvo[0], alvo[1]);
        torreta.setEstado(TorretaMotor.Estado.MIRA);
        torreta.atualizar(pose);
    }
}