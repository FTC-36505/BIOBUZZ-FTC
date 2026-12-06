package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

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

/*
 * SHOOTER + COMPRESSÃO + INTAKE INTERNO + SENSOR DE COR (na torreta)
 *
 * GAMEPAD 1 (segurando):
 *   RB          = shooter na potência escolhida (com AUMENTO_NECTAR no modo nectar) | solto: POT_ESPERA
 *   D-pad ↑ / ↓ = potência +PASSO / -PASSO (começa em POT_INICIAL)
 *   Y           = compressão COMP_Y
 *   LB          = compressão COMP_POLEN (ou COMP_NECTAR no modo nectar)
 *                 sem Y e sem LB: COMP_ESPERA
 *   B           = intake interno ao contrário
 *   A           = intake interno puxando
 *
 * MODO NECTAR: o sensor vê um nectar NOVO da aliança -> começa a contar:
 *   a potência muda na hora; a compressão espera ESPERA_NECTAR s e fica em COMP_NECTAR por TEMPO_NECTAR s.
 *
 * EJEÇÃO: o sensor vê nectar INIMIGO -> por TEMPO_EJETAR s o intake interno gira ao contrário e o
 *   shooter fica em POT_ESPERA (o intake externo também gira ao contrário: veja a classe intake).
 */
public class cmShooter {

    // ===================== VALORES: mude só aqui =====================
    public static double POT_INICIAL = 0.72;      // potência do shooter no começo do TeleOp
    public static double PASSO = 0.02;            // quanto cada aperto no D-pad muda
    public static double POT_ESPERA = 0.3;        // shooter com o RB solto
    public static double AUMENTO_NECTAR = -0.3;   // somado à potência no modo nectar (0 = não muda)
    public static double VEL_INTERNO = 1.0;       // intake interno

    public static final double COMP_POLEN = 0.4;  // LB
    public static final double COMP_NECTAR = 0.6; // LB no modo nectar
    public static final double COMP_ESPERA = 0.25;// sem LB e sem Y
    public static final double COMP_Y = 0.6;      // Y

    public static double ESPERA_NECTAR = 2.5;     // s depois de detectar até a compressão ir para COMP_NECTAR
    public static double TEMPO_NECTAR = 3.0;      // s que a compressão fica em COMP_NECTAR
    public static double TEMPO_EJETAR = 1.5;      // s ejetando o nectar inimigo

    // ===================== HARDWARE =====================
    DcMotor shoot, intakeInterno;
    Servo compressao;
    NormalizedColorSensor sensor;

    // ===================== ESTADO =====================
    double potManual = POT_INICIAL;               // potência escolhida no D-pad
    boolean cimaAntes = false, baixoAntes = false;

    boolean modoNectar = false;
    boolean nectarAntes = false;
    ElapsedTime timeNectar = new ElapsedTime();

    boolean ejetando = false;
    ElapsedTime timeEjetar = new ElapsedTime();

    boolean shooterLigado = false;                // só para a telemetria
    double potenciaShooter = 0;                   // só para a telemetria

    // sensor de cor
    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;
    float red = 0, green = 0, blue = 0, soma = 0;

    // ===================== INIT =====================
    public void inin(HardwareMap hardwareMap) {
        shoot = hardwareMap.get(DcMotor.class, "shooter");

        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        compressao = hardwareMap.get(Servo.class, "compressao");
        compressao.setPosition(COMP_ESPERA);

        sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
        if (sensor instanceof SwitchableLight) ((SwitchableLight) sensor).enableLight(true);
        sensor.setGain(8.0f);
    }

    // ===================== LOOP =====================
    public void roda(Gamepad gamepad1, boolean aliancaAzul) {
        detectColor();
        boolean nectarAlianca = aliancaAzul ? isAzul : isVermelho;
        boolean nectarInimigo = aliancaAzul ? isVermelho : isAzul;

        // ---- 1. modo nectar: começa quando aparece um nectar NOVO da aliança ----
        if (nectarAlianca && !nectarAntes) {
            modoNectar = true;
            timeNectar.reset();
        }
        nectarAntes = nectarAlianca;
        if (modoNectar && timeNectar.seconds() >= ESPERA_NECTAR + TEMPO_NECTAR) modoNectar = false;
        boolean compNectar = modoNectar && timeNectar.seconds() >= ESPERA_NECTAR;

        // ---- 2. ejeção do nectar inimigo (passa na frente de tudo) ----
        if (nectarInimigo && !ejetando) {
            ejetando = true;
            timeEjetar.reset();
        }
        if (ejetando && timeEjetar.seconds() >= TEMPO_EJETAR) ejetando = false;

        if (ejetando) {
            shooterLigado = false;
            definirShooter(POT_ESPERA);
            intakeInterno.setPower(-1);
            return;   // a compressão não muda durante a ejeção
        }

        // ---- 3. D-pad ↑/↓: potência (um aperto = um PASSO) ----
        if (gamepad1.dpad_up && !cimaAntes) potManual += PASSO;
        if (gamepad1.dpad_down && !baixoAntes) potManual -= PASSO;
        cimaAntes = gamepad1.dpad_up;
        baixoAntes = gamepad1.dpad_down;
        potManual = Math.round(Math.max(0, Math.min(1, potManual)) * 100) / 100.0;   // 0 a 1, sem "0.7199999"

        // ---- 4. RB: shooter ----
        shooterLigado = gamepad1.right_bumper;
        if (shooterLigado) {
            double p = modoNectar ? potManual + AUMENTO_NECTAR : potManual;
            definirShooter(Math.max(0, Math.min(1, p)));
        } else {
            definirShooter(POT_ESPERA);
        }

        // ---- 5. Y / LB: compressão ----
        if (gamepad1.y) compressao.setPosition(COMP_Y);
        else if (gamepad1.left_bumper) compressao.setPosition(compNectar ? COMP_NECTAR : COMP_POLEN);
        else compressao.setPosition(COMP_ESPERA);

        // ---- 6. B / A: intake interno ----
        if (gamepad1.b) intakeInterno.setPower(-VEL_INTERNO);
        else if (gamepad1.a) intakeInterno.setPower(VEL_INTERNO);
        else intakeInterno.setPower(0);
    }

    // true enquanto ejeta um nectar inimigo (o intake externo gira ao contrário junto)
    public boolean isEjetando() {
        return ejetando;
    }

    // ===================== SENSOR DE COR =====================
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

    // ===================== AUXILIARES =====================
    void definirShooter(double p) {
        potenciaShooter = p;
        shoot.setPower(p);
    }

    public void telemtria(Telemetry telemetry) {
        telemetry.addData("Potência lançador", "%.2f  [D-pad ↑/↓]", potManual);
        String estado;
        if (!shooterLigado) estado = "espera";
        else if (modoNectar) estado = "NECTAR (" + AUMENTO_NECTAR + ")";
        else estado = "atirando";
        telemetry.addData("Shooter agora", "%.2f  (%s)", potenciaShooter, estado);
        if (ejetando) telemetry.addLine(">>> EJETANDO ELEMENTO INIMIGO <<<");
    }
}