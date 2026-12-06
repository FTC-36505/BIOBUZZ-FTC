package org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC;

import org.firstinspires.ftc.teamcode.opmodes.Configuracao;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.Bateria;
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
 *       já sabendo a aliança;
 *     - PARK GARANTIDO: se a rotina ainda não terminou aos Configuracao.TEMPO_PARK_S segundos, ela é cancelada,
 *       os mecanismos param e o robô vai em linha reta da posição atual até poseDoPark().
 */
public abstract class AutoBase extends LinearOpMode {

    protected Follower follower;
    protected TorretaMotor torreta;
    private int ponto = -1;   // alvo da torreta (-1 = ainda não escolhido)

    // ---- PARK GARANTIDO ----
    private final ElapsedTime tempoAuto = new ElapsedTime();
    private boolean rotinaTerminou = false;
    private boolean indoEstacionar = false;

    /** true = aliança azul, false = vermelha. */
    protected abstract boolean azul();

    /** Pose de partida do auto. */
    protected abstract Pose inicio();

    /** Nome do auto (aparece na telemetria e no TeleOp). */
    protected abstract String nome();

    /** Sequência de caminhos do auto. */
    protected abstract Command rotina();

    /** Onde o robô estaciona no PARK GARANTIDO (null = sem park garantido). */
    protected Pose poseDoPark() { return null; }

    /** Chamado quando o park garantido começa: pare shooter, intakes, limelight... */
    protected void pararMecanismos() { }

    /** Chamado a cada ciclo da partida (ex.: atualizar o shooter). */
    protected void aCadaCiclo() { }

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
            Bateria.telemetria(hardwareMap, telemetry);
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
        // a rotina + um aviso no fim (para saber se ela terminou antes do park garantido)
        Command rotinaCompleta = sequential(rotina(), instant(() -> rotinaTerminou = true));
        Scheduler.schedule(rotinaCompleta);
        tempoAuto.reset();

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            aCadaCiclo();

            // PARK GARANTIDO: o tempo acabando e a rotina não terminou -> cancela e vai estacionar
            Pose park = poseDoPark();
            if (Configuracao.PARK_GARANTIDO && park != null && !rotinaTerminou && !indoEstacionar && tempoAuto.seconds() >= Configuracao.TEMPO_PARK_S) {
                indoEstacionar = true;
                Scheduler.cancel(rotinaCompleta);
                pararMecanismos();
                Pose aqui = follower.pose();
                Scheduler.schedule(follow(follower, Paths.line(aqui, park).linear(aqui, park)));
            }
            if (indoEstacionar) telemetry.addLine("PARK GARANTIDO: indo estacionar");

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
        // Configuracao.TORRETA_MIRA = false: a torreta fica parada para a frente (descanso)
        torreta.setEstado(Configuracao.TORRETA_MIRA ? TorretaMotor.Estado.MIRA : TorretaMotor.Estado.DESCANSO);
        torreta.atualizar(pose);
    }
}