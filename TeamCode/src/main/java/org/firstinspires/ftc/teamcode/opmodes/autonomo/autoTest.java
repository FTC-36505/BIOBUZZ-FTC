package org.firstinspires.ftc.teamcode.opmodes.autonomo;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.PoseSalva;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.Posicoes;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.Torreta;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath222222222222222222")
public class autoTest extends LinearOpMode {

    private Follower follower;
    private Torreta torreta;

    // Este auto é da VERMELHA, lado do nectar. Mude aqui se criar outros autos.
    private static final boolean AZUL = false;
    private static final int LADO = 0;   // 0 = lado do nectar, 1 = outro lado
    private static final int ALVO = 0;   // alvo da torreta: 0 = nectar, 1 = outro lado da hive

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // A pose de partida vem da classe Posicoes (a mesma do TeleOp)
    private final Pose start = Posicoes.partida(AZUL, LADO);
    private final Pose coleta = poseFactory.of(8.8556, 8, 180);
    private final Pose lancarStart = poseFactory.of(8.8556, 8, 180);
    private final Pose lancar = poseFactory.of(60.6851, 121.003, 270);
    private final Pose lancarControl1 = poseFactory.of(42.4111, 141.5, 0);
    private final Pose estacionarStart = poseFactory.of(60.6851, 121.003, 270);
    private final Pose estacionar = poseFactory.of(10.3809, 120.889, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, coleta()),
                follow(follower, lancar()),
                follow(follower, estacionar())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        torreta = new Torreta(hardwareMap, follower);
        torreta.escolherAlvo(AZUL, ALVO);

        // INIT: alinhe a torreta para a FRENTE do robô e aperte Y
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.y) torreta.zerar();
            telemetry.addLine("Alinhe a torreta para a FRENTE e aperte Y");
            telemetry.addData("Ângulo da torreta (~0 alinhada)", Math.toDegrees(torreta.anguloDaTorreta()));
            telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                    follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            torreta.update();
            Scheduler.execute();

            // Salva a pose a cada ciclo, para o TeleOp continuar dela
            PoseSalva.pose = follower.pose();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Torreta: erro (deg)", Math.toDegrees(torreta.erro));
            telemetry.addData("Torreta apontada", torreta.apontada);
            telemetry.addData("FALHA DE ENCODER", torreta.falhaEncoder);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        torreta.parar();
    }

    public Path coleta() {
        return Paths.line(start, coleta).linear(start, coleta);
    }

    public Path lancar() {
        return Paths.curve(lancarStart, lancarControl1, lancar).linear(lancarStart, lancar);
    }

    public Path estacionar() {
        return Paths.line(estacionarStart, estacionar).linear(estacionarStart, estacionar);
    }
}