package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.qualcomm.robotcore.hardware.CRServo;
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


public class cmShooter {

    /*
     * OBJETIVO GERAL DA CLASSE:
     * Este código gerencia o subsistema de lançamento (shooter), o intake interno, a compressão
     * e um sensor de cor posicionado na torreta.
     * Ele verifica constantemente a cor do elemento capturado para saber se ele pertence à aliança
     * do robô ou se é do time inimigo. Caso seja um elemento inimigo, o robô ativa automaticamente
     * uma rotina de ejeção para expelir o item. Se for um elemento aliado, ele ajusta a compressão
     * e aciona os motores internos com temporizações específicas. Além disso, permite controlar a
     * potência do motor de disparo através do bumper do gamepad.
     *
     * POTÊNCIA PELA DISTÂNCIA: a potência de disparo não é fixa. A torreta informa a distância até o
     * alvo (calculada pela odometria) e a classe escolhe a potência numa tabela distância -> potência,
     * interpolando em linha reta entre os pontos: quanto mais longe o alvo, mais potência.
     *
     * CONTROLES (gamepad 1):
     *   A segurar = ATIRA:
     *     - na hora: liga o shooter na potência de tiro + posiciona a compressão;
     *     - depois de 1 s (tempo do shooter ganhar velocidade): liga o intake interno e alimenta.
     *   A solto   = shooter em POT_ESPERA (girando devagar, para acelerar mais rápido no próximo tiro).
     *
     * POTÊNCIA DE TIRO:
     *   - normal: automática (tabela pela distância; sem distância usa POT_PADRAO);
     *   - se o sensor detectar um nectar DA ALIANÇA enquanto o A está apertado: automática + AUMENTO_NECTAR.
     *     Depois de detectar, o aumento fica até soltar o A (para a potência não cair quando o nectar
     *     sai da frente do sensor no meio do tiro).
     */

    DcMotor shoot, intakeInterno;
    CRServo servoInterno;
    Servo compressao;
    NormalizedColorSensor sensor;

    ElapsedTime time = new ElapsedTime();
    ElapsedTime timeEjetar = new ElapsedTime();

    // Potência atual do shooter ao atirar (atualizada pela distância até o alvo)
    double pw = .75;

    // ---- TABELA DE POTÊNCIA POR DISTÂNCIA ----
    // Distância do robô até o alvo (polegadas, em ordem CRESCENTE) -> potência do shooter.
    // Entre dois pontos a potência é interpolada; antes do primeiro ou depois do último vale o valor da ponta.
    // Para calibrar: veja a linha "Shooter" na telemetria (mostra a distância) e anote a potência que funciona ali.
    public static double[] DIST_POL = {51.6, 81.9};   // perto de (55.6, 7.1) e perto de (0, 0)
    public static double[] POT = {0.80, 0.73};
    public static double POT_PADRAO = .73;            // usada quando a distância não é confiável
    double distanciaTiro = Double.NaN;                // última distância recebida (só para a telemetria)

    // ---- SHOOTER ----
    public static double AUMENTO_NECTAR = 0.4;    // quanto a potência sobe quando detecta nectar da aliança
    public static double POT_ESPERA = 0.3;        // shooter com o A solto (0 = desligado)
    boolean nectarNoTiro = false;                 // detectou nectar da aliança neste aperto do A?
    double potenciaShooter = 0;                   // potência mandada agora (só para a telemetria)

    boolean lg = false;
    boolean ejetando = false;

    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;
    float red = 0, green = 0, blue = 0, soma = 0;

    // Método para ler e identificar a cor do elemento usando o sensor de cor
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
            }
            // No vermelho, red fica em torno de 0.40 (bem próximo de green)
            else if (red > blue && green > blue && red > 0.35f) {
                isVermelho = true;
            }
            // No amarelo, red cai para ~0.30, ficando abaixo de 0.35
            else if (red > blue && green > blue && red <= 0.35f && (red + green) > 0.72f) {
                isAmarelo = true;
            }
        }
    }

    // Recebe a distância (polegadas) até o alvo da torreta e atualiza a potência do shooter com a tabela
    public void setDistancia(double distanciaPol) {
        distanciaTiro = distanciaPol;
        if (Double.isNaN(distanciaPol)) {
            pw = POT_PADRAO;
        } else {
            // garante que a potência fique entre 0 e 1
            pw = Math.max(0, Math.min(1, potenciaPorDistancia(distanciaPol)));
        }
    }

    // Volta para a potência padrão (usado quando a odometria não é confiável)
    public void usarPotenciaPadrao() {
        distanciaTiro = Double.NaN;
        pw = POT_PADRAO;
    }

    // Interpolação linear na tabela DIST_POL / POT
    private static double potenciaPorDistancia(double d) {
        int n = Math.min(DIST_POL.length, POT.length);
        if (d <= DIST_POL[0]) return POT[0];
        for (int i = 1; i < n; i++) {
            if (d <= DIST_POL[i]) {
                double t = (d - DIST_POL[i - 1]) / (DIST_POL[i] - DIST_POL[i - 1]);
                return POT[i - 1] + t * (POT[i] - POT[i - 1]);
            }
        }
        return POT[n - 1];
    }

    public void alterarComp(Gamepad gamepad1, boolean aliancaAzul) {

        boolean nectarAlianca = aliancaAzul ? isAzul : isVermelho;
        boolean nectarInimigo = aliancaAzul ? isVermelho : isAzul;

        if (nectarInimigo && !ejetando) {
            ejetando = true;
            timeEjetar.reset();
        }
        if (ejetando) {
            definirShooter(POT_ESPERA);   // não atira enquanto ejeta
            compressao.setPosition(.0);
            intakeInterno.setPower(-1);
            servoInterno.setPower(-1);

            if (timeEjetar.seconds() >= 1.5) {
                ejetando = false;
            }
        }

        else if (gamepad1.a) {
            if (!lg) {
                time.reset();
                lg = true;
                nectarNoTiro = false;          // começo de um tiro novo
            }

            // detectou nectar da aliança: potência aumentada até soltar o A
            if (nectarAlianca) nectarNoTiro = true;

            // shooter liga JÁ, junto com a compressão (o intake interno espera 1 s, abaixo)
            definirShooter(potenciaDeTiro());


            if (nectarAlianca) {
                compressao.setPosition(.45);
            } else {
                compressao.setPosition(.15);
            }

            if (time.seconds() >= 1.0) {
                intakeInterno.setPower(1);
                servoInterno.setPower(-1);
            } else {
                intakeInterno.setPower(0);
                servoInterno.setPower(.5);
            }
        }

        else {
            lg = false;
            nectarNoTiro = false;
            definirShooter(POT_ESPERA);
            intakeInterno.setPower(0);
            servoInterno.setPower(.5);
            compressao.setPosition(.0);
        }
    }

    // Potência de tiro: a automática (pw) e, se detectou nectar da aliança, mais AUMENTO_NECTAR (máx. 1)

    // true enquanto está ejetando um nectar inimigo (o FullBot passa isso para o intake externo)
    public boolean isEjetando() {
        return ejetando;
    }

    double potenciaDeTiro() {
        double p = nectarNoTiro ? pw + AUMENTO_NECTAR : pw;
        return Math.max(0, Math.min(1, p));
    }

    // Único lugar que liga o shooter (guarda o valor para a telemetria)
    void definirShooter(double p) {
        potenciaShooter = p;
        shoot.setPower(p);
    }

    // Telemetria do shooter: só o essencial (potência agora, de onde veio e aviso de ejeção)
    public void telemtria(Telemetry telemetry) {
        String origem;
        if (!lg) origem = "espera";
        else if (nectarNoTiro) origem = "NECTAR (+" + AUMENTO_NECTAR + ")";
        else if (Double.isNaN(distanciaTiro)) origem = "padrão";
        else origem = String.format("automática, alvo a %.0f pol", distanciaTiro);
        telemetry.addData("Shooter", "%.2f  (%s)", potenciaShooter, origem);
        if (ejetando) telemetry.addLine(">>> EJETANDO ELEMENTO INIMIGO <<<");
    }

    // Inicializa e configura os motores, servos e sensores mapeados no robô
    public void inin(HardwareMap hardwareMap) {
        shoot = hardwareMap.get(DcMotor.class, "shooter");

        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        servoInterno = hardwareMap.get(CRServo.class, "servo-intake-interno");
        servoInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        compressao = hardwareMap.get(Servo.class, "compressao");
        compressao.setPosition(.2);

        time.reset();
        timeEjetar.reset();

        sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }
        sensor.setGain(8.0f);
    }

    // No TeleOp, chame passando a aliança e a distância até o alvo (NaN = usa a potência padrão)
    public void roda(Gamepad gamepad1, boolean aliancaAzul, double distanciaPol) {
        setDistancia(distanciaPol);
        detectColor();
        alterarComp(gamepad1, aliancaAzul);
    }
}