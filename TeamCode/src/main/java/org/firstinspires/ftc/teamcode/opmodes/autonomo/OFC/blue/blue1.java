package org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC.blue;

import org.firstinspires.ftc.teamcode.opmodes.Configuracao;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.Lancador;
import org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC.AutoBase;

// 1) atira do lugar de partida
// 2) vai para o garden; se a limelight vir o alvo (em até Configuracao.AUTO_TEMPO_LIME_S), atira
// 3) vai para o atira2; se a limelight vir o alvo, atira
// 4) estaciona
// O shooter fica LIGADO do começo até antes do park: assim não precisa acelerar de novo em cada tiro.
// A AutoBase cuida da torreta (mira desde o play, o tempo todo), da pose salva para o TeleOp,
// da telemetria e do PARK GARANTIDO (aos 25 s larga tudo e vai para poseDoPark()).
// No INIT: torreta virada para a FRENTE do robô e aperte Y (gamepad 1).
@Autonomous(name = "Blue-1", group = "AutonomousBLUE")
public class blue1 extends AutoBase {

    DcMotor intakeEx, intakeIn;
    Lancador shooter;            // shooter por velocidade (veja a classe Lancador)
    Servo compres;
    Limelight3A limelight;

    // (os tempos de tiro, pulsos e procura da limelight ficam na classe Configuracao)
    static final double MIRA_MAX_MS = 1500;       // espera NO MÁXIMO isso a torreta apontar

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133.1988, 125.7609, 90);
    private final Pose garden = poseFactory.of(133.3857, 130.5826, 90);
    private final Pose atira2Start = poseFactory.of(133.3857, 130.5826, 90);
    private final Pose atira2 = poseFactory.of(132.3962, 8.5556, 90);
    private final Pose atira2Control1 = poseFactory.of(87.113, 7.8098, 0);
    private final Pose parkStart = poseFactory.of(132.3962, 8.5556, 90);
    private final Pose park = poseFactory.of(131.5467, 51.0695, 180);
    private final Pose parkControl1 = poseFactory.of(72.2909, 24.6808, 0);

    @Override protected boolean azul() { return true; }       // AZUL
    @Override protected Pose inicio() { return start; }         // pose de partida (calibra a torreta)
    @Override protected String nome() { return "Blue-1"; }

    // ===================== PARK GARANTIDO (usado pela AutoBase) =====================
    @Override protected Pose poseDoPark() { return park; }

    @Override protected void pararMecanismos() {
        if (shooter == null) return;
        shooter.set(0);
        intakeIn.setPower(0);
        intakeEx.setPower(0);
        limelight.stop();
    }

    @Override protected void aCadaCiclo() {
        if (shooter != null) shooter.atualizar();   // confere o encoder do shooter
    }

    // ===================== LIMELIGHT =====================

    boolean viuAlvo = false;

    private boolean limelightVeAlvo() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    // Espera até a limelight ver um alvo OU passar "segundos" (o que vier primeiro). Se viu, viuAlvo = true.
    private Command procurarAlvo(double segundos) {
        ElapsedTime tempo = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    tempo.reset();
                    viuAlvo = false;
                })
                .setExecute(() -> {
                    if (limelightVeAlvo()) viuAlvo = true;
                    telemetry.addData("Limelight", "procurando... %.1f s", tempo.seconds());
                })
                .setDone(() -> viuAlvo || tempo.seconds() >= segundos);
    }

    private Command lgLime() {
        return instant(() -> limelight.start());
    }

    private Command desLime() {
        return instant(() -> limelight.stop());
    }

    // ===================== SHOOTER =====================

    ElapsedTime tempoShooter = new ElapsedTime();   // há quanto tempo o shooter está ligado
    boolean shooterLigado = false;

    private Command lgShooter() {
        return instant(() -> {
            if (!shooterLigado) tempoShooter.reset();   // começa a contar a aceleração
            shooterLigado = true;
            shooter.set(.72);   // a compressão NÃO vem junto: ela só entra na hora do tiro (comprimir)
        });
    }

    // Compressão de tiro: entra DEPOIS do shooter acelerar e um pouco ANTES dos pulsos
    private Command comprimir() {
        return sequential(
                instant(() -> compres.setPosition(Configuracao.AUTO_COMP_TIRO)),
                waitMs(Configuracao.AUTO_ESPERA_COMPRESSAO_MS)   // tempo do servo chegar antes de pulsar
        );
    }

    private Command desShooter() {
        return instant(() -> {
            shooterLigado = false;
            shooter.set(.3);
            compres.setPosition(.25);
        });
    }

    // Espera o shooter chegar na velocidade (pelo encoder).
    // Se ele já acelerou no caminho/na procura, passa direto. No máximo Configuracao.AUTO_ESPERA_SHOOTER_S.
    private Command esperarShooter() {
        return waitUntil(() -> shooter.naVelocidade() || tempoShooter.seconds() >= Configuracao.AUTO_ESPERA_SHOOTER_S);
    }

    // Espera a torreta apontar para o alvo, no máximo MIRA_MAX_MS
    private Command esperarMira() {
        return race(waitUntil(() -> torreta.isApontada()), waitMs(MIRA_MAX_MS));
    }

    // Pulsa o intakeIn e o intakeEx no máximo. No fim eles ficam desligados.
    private Command pulsar(int vezes) {
        Command[] passos = new Command[vezes * 4];
        for (int i = 0; i < vezes; i++) {
            passos[i * 4]     = instant(() -> { intakeIn.setPower(1); intakeEx.setPower(1); });
            passos[i * 4 + 1] = waitMs(Configuracao.AUTO_PULSO_LIGADO_MS);
            passos[i * 4 + 2] = instant(() -> { intakeIn.setPower(0); intakeEx.setPower(0); });
            passos[i * 4 + 3] = waitMs(Configuracao.AUTO_PULSO_DESLIGADO_MS);
        }
        return sequential(passos);
    }

    // ATIRA: liga o shooter (se estiver desligado), espera acelerar, espera a mira,
    //        coloca a compressão e só então pulsa
    private Command atirar(int pulsos) {
        return sequential(
                lgShooter(),
                esperarShooter(),
                esperarMira(),
                comprimir(),
                pulsar(pulsos)
        );
    }

    // Dá Configuracao.AUTO_TEMPO_LIME_S para a limelight ver o alvo; viu = atira, não viu = segue
    private Command lime() {
        return sequential(
                procurarAlvo(Configuracao.AUTO_TEMPO_LIME_S),
                conditional(() -> viuAlvo, atirar(4), instant(() -> { }))
        );
    }

    // ===================== ROTINA =====================
    @Override
    protected Command rotina() {
        pegarHardware();

        return sequential(
                lgLime(),
                // 1º tiro, do lugar de partida, com o ajuste de mira só dele
                instant(() -> torreta.setAjusteExtra(Configuracao.BLUE1_AJUSTE_PRIMEIRO_TIRO)),
                atirar(5),
                instant(() -> torreta.setAjusteExtra(0)),   // volta a mira ao normal
                follow(follower, garden()),       // (o shooter continua ligado)
                lime(),
                follow(follower, atira2()),
                lime(),
                desShooter(),
                desLime(),
                follow(follower, park())
        );
    }

    private void pegarHardware() {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        intakeIn = hardwareMap.get(DcMotor.class, "intake-interno");
        shooter = new Lancador(hardwareMap);
        compres = hardwareMap.get(Servo.class, "compressao");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        compres.setPosition(.25);

        intakeEx.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeIn.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    // ===================== CAMINHOS =====================

    public Path garden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    public Path atira2() {
        return Paths.curve(atira2Start, atira2Control1, atira2).linear(atira2Start, atira2);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
}