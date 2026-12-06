package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.DEU_MERDA.subsystemsMerda;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.Lancador;

/*
 * VERSÃO RESERVA do cmShooter (shooter + compressão + intake interno). Mais simples.
 *
 * GAMEPAD 1 (segurando):
 *   RB          = shooter na potência escolhida     | solto: POT_ESPERA
 *   D-pad ↑ / ↓ = potência +0.02 / -0.02
 *   LB          = compressão pólen (ou nectar, se o sensor viu nectar da aliança)
 *   Y           = compressão COMP_Y
 *                 sem LB e sem Y: COMP_ESPERA
 *   A           = intake interno puxando
 *   B           = intake interno ao contrário
 *
 * SENSOR (se USAR_SENSOR = true):
 *   - nectar da ALIANÇA visto com o LB segurado: compressão de nectar até soltar o LB;
 *   - nectar INIMIGO: ejeta por TEMPO_EJETAR segundos (intakes ao contrário).
 *   Se o sensor der problema na competição: USAR_SENSOR = false (o resto continua funcionando).
 *
 * SHOOTER (USAR_LANCADOR):
 *   true  = usa a classe Lancador (compensação de bateria, igual ao FullBot normal);
 *   false = setPower simples, direto no motor (o mais simples possível).
 */
public class lascou_cmShooter {

    // ===================== VALORES: mude só aqui =====================
    public static double POT_INICIAL = 0.72;   // potência do shooter no começo
    public static double PASSO = 0.02;         // quanto o D-pad muda
    public static double POT_ESPERA = 0.3;     // shooter com o RB solto

    public static double COMP_POLEN = 0.4;
    public static double COMP_NECTAR = 0.6;
    public static double COMP_ESPERA = 0.25;
    public static double COMP_Y = 0.6;

    public static boolean USAR_SENSOR = true;  // false = ignora o sensor de cor
    public static boolean USAR_LANCADOR = true; // true = Lancador (bateria compensada) | false = setPower simples
    public static double TEMPO_EJETAR = 1.5;   // segundos ejetando o nectar inimigo

    // ===================== HARDWARE =====================
    DcMotor shooterSimples, intakeIn;   // shooterSimples: só usado com USAR_LANCADOR = false
    Lancador lancador;                  // só usado com USAR_LANCADOR = true
    Servo compressao;
    NormalizedColorSensor sensor;

    // ===================== ESTADO =====================
    double potencia = POT_INICIAL;
    boolean cimaAntes = false, baixoAntes = false;
    boolean nectarNoTiro = false;   // viu nectar da aliança com o LB segurado
    boolean ejetando = false;
    ElapsedTime tempoEjetar = new ElapsedTime();

    // sensor de cor (igual ao cmShooter original)
    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;
    float red = 0, green = 0, blue = 0, soma = 0;

    public void iniciar(HardwareMap hardwareMap) {
        if (USAR_LANCADOR) lancador = new Lancador(hardwareMap);
        else shooterSimples = hardwareMap.get(DcMotor.class, "shooter");
        intakeIn = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeIn.setDirection(DcMotorSimple.Direction.REVERSE);
        compressao = hardwareMap.get(Servo.class, "compressao");
        compressao.setPosition(COMP_ESPERA);

        if (USAR_SENSOR) {
            sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
            if (sensor instanceof SwitchableLight) ((SwitchableLight) sensor).enableLight(true);
            sensor.setGain(8.0f);
        }
    }

    public void rodar(Gamepad gamepad1, boolean azul) {
        if (lancador != null) lancador.atualizar();

        // ---- 1. potência no D-pad (um aperto = um passo) ----
        if (gamepad1.dpad_up && !cimaAntes) potencia += PASSO;
        if (gamepad1.dpad_down && !baixoAntes) potencia -= PASSO;
        cimaAntes = gamepad1.dpad_up;
        baixoAntes = gamepad1.dpad_down;
        potencia = Math.round(Math.max(0, Math.min(1, potencia)) * 100) / 100.0;

        // ---- 2. sensor de cor ----
        if (USAR_SENSOR) {
            detectColor();
        } else {
            isVermelho = false;
            isAzul = false;
            isAmarelo = false;
        }
        boolean nectarAlianca = azul ? isAzul : isVermelho;
        boolean nectarInimigo = azul ? isVermelho : isAzul;

        if (nectarInimigo && !ejetando) {
            ejetando = true;
            tempoEjetar.reset();
        }
        if (ejetando && tempoEjetar.seconds() >= TEMPO_EJETAR) ejetando = false;

        // ---- 3. ejetando: só isso, e mais nada ----
        if (ejetando) {
            shooter(POT_ESPERA);
            intakeIn.setPower(-1);
            return;
        }

        // ---- 4. shooter (RB) ----
        if (gamepad1.right_bumper) shooter(potencia);
        else shooter(POT_ESPERA);

        // ---- 5. compressão (Y, LB) ----
        if (gamepad1.left_bumper && nectarAlianca) nectarNoTiro = true;
        if (!gamepad1.left_bumper) nectarNoTiro = false;

        if (gamepad1.y) compressao.setPosition(COMP_Y);
        else if (gamepad1.left_bumper && nectarNoTiro) compressao.setPosition(COMP_NECTAR);
        else if (gamepad1.left_bumper) compressao.setPosition(COMP_POLEN);
        else compressao.setPosition(COMP_ESPERA);

        // ---- 6. intake interno (B, A) ----
        if (gamepad1.b) intakeIn.setPower(-1);
        else if (gamepad1.a) intakeIn.setPower(1);
        else intakeIn.setPower(0);
    }

    // ===================== SENSOR DE COR (igual ao cmShooter original) =====================
    public void detectColor() {
        isVermelho = false;
        isAzul = false;
        isAmarelo = false;

        NormalizedRGBA colors = sensor.getNormalizedColors();
        soma = colors.red + colors.green + colors.blue;

        if (soma > 0.04f) {
            red = colors.red / soma;
            green = colors.green / soma;
            blue = colors.blue / soma;

            if (blue > red && blue > green && blue > 0.40f) {
                isAzul = true;
            } else if (red > blue && green > blue && red > 0.35f) {
                isVermelho = true;                 // no vermelho, red fica em torno de 0.40
            } else if (red > blue && green > blue && red <= 0.35f && (red + green) > 0.72f) {
                isAmarelo = true;                  // no amarelo, red cai para ~0.30
            }
        }
    }

    // liga o shooter pelo Lancador ou direto no motor, conforme USAR_LANCADOR
    void shooter(double p) {
        if (lancador != null) lancador.set(p);
        else shooterSimples.setPower(p);
    }

    public boolean isEjetando() {
        return ejetando;
    }

    public void telemetria(Telemetry telemetry) {
        telemetry.addData("Potência lançador", "%.2f  [D-pad ↑/↓]", potencia);
    }
}