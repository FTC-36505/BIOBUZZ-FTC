package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * LANÇADOR (motor "shooter") controlado por VELOCIDADE.
 *
 * Por quê: com setPower, a mesma potência gira MAIS RÁPIDO com a bateria cheia e mais devagar com ela fraca,
 * então o tiro muda de força durante a partida. Com setVelocity o motor usa o próprio encoder para manter
 * sempre a mesma rotação, não importa a bateria.
 *
 * Como usar: continua pedindo "potência" de 0 a 1 (ex.: 0.72). A classe transforma em velocidade:
 *     velocidade (ticks/s) = potência × VEL_MAX_TICKS
 *
 * SEGURANÇA: se o encoder do shooter não estiver ligado (velocidade fica ~0 mesmo mandando girar),
 * a classe volta sozinha para o modo potência (setPower), igual era antes, e avisa na telemetria.
 *
 * CALIBRAR VEL_MAX_TICKS (uma vez): no FullBot, coloquem a potência em 1.00 (D-pad ↑), segurem o RB
 * com USAR_VELOCIDADE = false e MOSTRAR_TESTE = true e vejam "Shooter vel" na telemetria. Esse número é o VEL_MAX_TICKS.
 *
 * SEM ENCODER: COMPENSAÇÃO DE BATERIA (COMPENSAR_BATERIA = true)
 *   A potência é multiplicada por  V_REFERENCIA / voltagem agora.
 *   Bateria cheia (13 V) -> manda a potência normal. Bateria fraca (12 V) -> manda ~8% a mais.
 *   Assim o shooter gira parecido do começo ao fim da partida.
 *   V_REFERENCIA = voltagem da bateria quando vocês acharam a potência boa (bateria carregada ~13 V).
 */
public class Lancador {

    public static boolean USAR_VELOCIDADE = false;  // true = por velocidade (só depois de calibrar VEL_MAX_TICKS)
    // false = setPower, igual era antes
    public static double VEL_MAX_TICKS = 2800;      // ticks/s do shooter na potência 1 (calibrar, veja acima)
    public static double TOLERANCIA = 0.05;         // até 5% de diferença = "na velocidade"
    public static double TEMPO_SEM_ENCODER_S = 1.0; // girando sem ler velocidade por isso = encoder desligado

    public static boolean COMPENSAR_BATERIA = true; // no modo potência: corrige pela voltagem da bateria
    public static double V_REFERENCIA = 13.0;       // voltagem em que a potência "certa" foi achada

    private final DcMotorEx motor;
    private double potencia = 0;             // potência pedida (0 a 1)
    private boolean semEncoder = false;      // true depois que detectou o encoder desligado
    private final ElapsedTime tempoParado = new ElapsedTime();

    private VoltageSensor sensorBateria;      // sensor de voltagem do Hub
    private double voltagem = 0;              // voltagem filtrada (0 = não leu ainda)
    private final ElapsedTime tempoLeitura = new ElapsedTime();

    public Lancador(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooter");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(USAR_VELOCIDADE ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        for (VoltageSensor v : hardwareMap.voltageSensor) {
            sensorBateria = v;
            break;
        }
        lerBateria(true);
    }

    /** Pede a "potência" do shooter (0 a 1). */
    public void set(double p) {
        potencia = Math.max(0, Math.min(1, p));
        aplicar();
    }

    /** Chame UMA vez por ciclo: lê a bateria e confere se o encoder está funcionando. */
    public void atualizar() {
        if (tempoLeitura.seconds() >= 0.1) {   // lê a bateria 10x por segundo (ler toda hora deixa o loop lento)
            tempoLeitura.reset();
            lerBateria(false);
            aplicar();
        }

        if (modoVelocidade() && potencia > 0.3 && Math.abs(motor.getVelocity()) < 50) {
            // mandando girar e o encoder não mostra nada
            if (tempoParado.seconds() > TEMPO_SEM_ENCODER_S) {
                semEncoder = true;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                aplicar();
            }
        } else {
            tempoParado.reset();
        }
    }

    /** true quando chegou na velocidade pedida (no modo potência não dá para saber: sempre false). */
    public boolean naVelocidade() {
        if (!modoVelocidade() || potencia <= 0) return false;
        double alvo = potencia * VEL_MAX_TICKS;
        return Math.abs(motor.getVelocity() - alvo) <= TOLERANCIA * alvo;
    }

    public double getVelocidade() {
        return motor.getVelocity();
    }

    public double getPotencia() {
        return potencia;
    }

    private boolean modoVelocidade() {
        return USAR_VELOCIDADE && !semEncoder;
    }

    private void aplicar() {
        if (modoVelocidade()) motor.setVelocity(potencia * VEL_MAX_TICKS);
        else motor.setPower(Math.min(1, potencia * fatorBateria()));
    }

    // V_REFERENCIA / voltagem agora (1 = sem correção). Limitado entre 0.85 e 1.25 por segurança.
    private double fatorBateria() {
        if (!COMPENSAR_BATERIA || voltagem < 9) return 1;
        return Math.max(0.85, Math.min(1.25, V_REFERENCIA / voltagem));
    }

    // Lê a voltagem e suaviza (a voltagem pula quando as rodas puxam muita corrente)
    private void lerBateria(boolean primeiraVez) {
        if (sensorBateria == null) return;
        double v = sensorBateria.getVoltage();
        if (v < 9) return;                                   // leitura inválida
        voltagem = (primeiraVez || voltagem == 0) ? v : voltagem + 0.2 * (v - voltagem);
    }

    public static boolean MOSTRAR_TESTE = false;   // true = mostra velocidade/bateria do shooter (para testar)

    // Na partida não mostra nada. Com MOSTRAR_TESTE = true mostra os números.
    public void telemetria(Telemetry telemetry) {
        if (!MOSTRAR_TESTE) return;
        if (semEncoder) {
            telemetry.addLine("SHOOTER SEM ENCODER: usando potência");
            return;
        }
        if (modoVelocidade()) {
            telemetry.addData("Shooter vel", "%.0f / %.0f ticks/s %s", motor.getVelocity(),
                    potencia * VEL_MAX_TICKS, naVelocidade() ? "(OK)" : "");
        } else {
            telemetry.addData("Shooter", "bateria %.1f V -> potência x%.2f", voltagem, fatorBateria());
        }
    }
}