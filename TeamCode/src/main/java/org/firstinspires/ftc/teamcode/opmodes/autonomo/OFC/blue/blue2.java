package org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC.blue;

import org.firstinspires.ftc.teamcode.opmodes.Configuracao;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.algorithm.Foresight;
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
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.ServosFlower;
import org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC.AutoBase;

// A limelight procura um alvo por até Configuracao.AUTO_PROCURA_2_S (o shooter já vai acelerando enquanto isso):
//   VIU     -> atira e faz o caminho completo (flower, pega, sai, atira de novo, park)
//   NÃO VIU -> desliga o shooter e vai para o park sem alvo (parkSemAlvo)
// A AutoBase cuida da torreta (mira desde o play, o tempo todo), da pose salva para o TeleOp,
// da telemetria e do PARK GARANTIDO (aos 25 s larga tudo e vai para poseDoPark()).
// No INIT: torreta virada para a FRENTE do robô e aperte Y (gamepad 1).
@Autonomous(name = "Blue-2", group = "AutonomousBLUE")
public class blue2 extends AutoBase {

    DcMotor intakeEx, intakeIn;
    Lancador shooter;            // shooter por velocidade (veja a classe Lancador)
    ServosFlower servosFlower;   // os 2 servos que pegam na flower
    Servo compres;
    Limelight3A limelight;

    // (os tempos de tiro, pulsos e procura da limelight ficam na classe Configuracao)
    static final double MIRA_MAX_MS = 1500;       // espera NO MÁXIMO isso a torreta apontar

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133.0119, 9.3085, 180);
    private final Pose flower = poseFactory.of(94.319, 22.1678, 270);
    private final Pose pegaFlowerStart = poseFactory.of(94.319, 22.1678, 270);
    private final Pose pegaFlower = poseFactory.of(94.4887, 14.5597, 270);
    private final Pose saiFlowerStart = poseFactory.of(94.4887, 14.5597, 270);
    private final Pose saiFlower = poseFactory.of(94.3613, 22.086, 270);
    private final Pose atira2Start = poseFactory.of(94.3613, 22.086, 270);
    private final Pose atira2 = poseFactory.of(132.1622, 9.5807, 180);
    private final Pose parkStart = poseFactory.of(132.1622, 9.5807, 180);
    private final Pose park = poseFactory.of(132.0377, 19.5435, 180);
    private final Pose parkSemAlvo = poseFactory.of(132.825, 17.8686, 180);

    @Override protected boolean azul() { return true; }       // AZUL
    @Override protected Pose inicio() { return start; }         // pose de partida (calibra a torreta)
    @Override protected String nome() { return "Blue-2"; }

    // ===================== PARK GARANTIDO (usado pela AutoBase) =====================
    @Override protected Pose poseDoPark() { return park; }

    @Override protected void pararMecanismos() {
        if (shooter == null) return;
        shooter.set(0);
        intakeIn.setPower(0);
        intakeEx.setPower(0);
        limelight.stop();
        servosFlower.ativar(false);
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

    // limelight VIU algo: atira e faz o caminho completo
    private Command comAlvo() {
        // sem a flower: atira e vai direto estacionar
        if (!Configuracao.AUTO_PEGAR_FLOWER) {
            return sequential(
                    atirar(4),
                    desShooter(),
                    desLime(),
                    follow(follower, parkDireto())
            );
        }
        return sequential(
                atirar(4),                        // shooter já acelerou durante a procura
                desShooter(),
                follow(follower, flower()),
                instant(() -> servosFlower.ativar(true)),    // servos da flower: posição de pegar
                follow(follower, pegaFlower()),
                waitMs(Configuracao.AUTO_COLETA_MS),
                lgShooter(),                      // acelera durante o sai + atira2
                follow(follower, saiFlower()),
                instant(() -> servosFlower.ativar(false)),   // servos da flower: voltam
                follow(follower, atira2()),
                atirar(5),
                desShooter(),
                desLime(),
                follow(follower, park())
        );
    }

    // limelight NÃO viu nada: só vai para o park
    private Command semAlvo() {
        return sequential(
                desShooter(),
                desLime(),
                follow(follower, parkSemAlvo())
        );
    }

    // ===================== ROTINA =====================
    @Override
    protected Command rotina() {
        pegarHardware();

        return sequential(
                lgLime(),
                lgShooter(),                      // acelera enquanto a limelight procura
                procurarAlvo(Configuracao.AUTO_PROCURA_2_S),
                conditional(() -> viuAlvo, comAlvo(), semAlvo())
        );
    }

    private void pegarHardware() {
        intakeEx = hardwareMap.get(DcMotor.class, "intake-externo");
        intakeIn = hardwareMap.get(DcMotor.class, "intake-interno");
        shooter = new Lancador(hardwareMap);
        servosFlower = new ServosFlower(hardwareMap);
        servosFlower.ativar(false);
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

    public Path flower() {
        return Paths.line(start, flower).linear(start, flower);
    }

    public Path pegaFlower() {
        return Paths.line(pegaFlowerStart, pegaFlower).linear(pegaFlowerStart, pegaFlower)
                .with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(Configuracao.AUTO_VEL_FLOWER));   // 35%
    }

    public Path saiFlower() {
        return Paths.line(saiFlowerStart, saiFlower).linear(saiFlowerStart, saiFlower)
                .with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(Configuracao.AUTO_VEL_FLOWER));   // 35%
    }

    public Path atira2() {
        return Paths.line(atira2Start, atira2).linear(atira2Start, atira2);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }

    // do lugar de partida direto para o park (usado quando Configuracao.AUTO_PEGAR_FLOWER = false)
    public Path parkDireto() {
        return Paths.line(start, park).linear(start, park);
    }

    public Path parkSemAlvo() {
        return Paths.line(start, parkSemAlvo).linear(start, parkSemAlvo);
    }
}