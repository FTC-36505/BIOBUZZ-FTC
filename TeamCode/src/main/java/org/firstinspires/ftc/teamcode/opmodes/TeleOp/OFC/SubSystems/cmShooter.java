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
    // Para calibrar: veja a "Distância até o alvo" na telemetria da torreta e anote a potência que funciona ali.
    public static double[] DIST_POL = {51.6, 81.9};   // perto de (55.6, 7.1) e perto de (0, 0)
    public static double[] POT = {0.70, 0.75};
    public static double POT_PADRAO = .75;            // usada quando a distância não é confiável
    double distanciaTiro = Double.NaN;                // última distância recebida (só para a telemetria)

    boolean lg = false;
    boolean ejetando = false;

    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;

    // Método para ler e identificar a cor do elemento usando o sensor de cor
    public void detectColor() {
        isVermelho = false;
        isAzul = false;
        isAmarelo = false;

        NormalizedRGBA colors = sensor.getNormalizedColors();
        float soma = colors.red + colors.green + colors.blue;

        // Verifica se há luz suficiente para fazer a leitura
        if (soma > 0.04f) {
            float propR = colors.red / soma;
            float propG = colors.green / soma;
            float propB = colors.blue / soma;

            // Lógica proporcional para definir se a cor detectada é Azul, Vermelha ou Amarela
            if (propB > propR && propB > propG && propB > 0.40f) {
                isAzul = true;
            } else if (propR > propB && propR > (propG * 1.45f)) {
                isVermelho = true;
            } else if (propR > propB && propG > propB && (propR + propG) > 0.72f) {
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

    // Recebe 'aliancaAzul' direto da chamada externa para gerenciar o sistema de compressão, ejeção e disparo
    public void alterarComp(Gamepad gamepad1, boolean aliancaAzul) {
        // Se o bumper direito estiver pressionado, aumenta a potência do shooter; senão, mantém baixa
        if (gamepad1.right_bumper) {
            shoot.setPower(pw);
        } else {
            shoot.setPower(.3);
        }

        // Define qual cor corresponde ao time aliado e qual cor é inimiga com base na aliança
        boolean nectarAlianca = aliancaAzul ? isAzul : isVermelho;
        boolean nectarInimigo = aliancaAzul ? isVermelho : isAzul;

        // Se detectar um elemento inimigo e não estiver ejetando ainda, ativa o modo de ejeção automática
        if (nectarInimigo && !ejetando) {
            ejetando = true;
            timeEjetar.reset();
        }

        // Executa a rotina de ejeção para remover o elemento inimigo do robô por 1.5 segundos
        if (ejetando) {
            compressao.setPosition(.0);
            intakeInterno.setPower(-1);
            servoInterno.setPower(1);

            if (timeEjetar.seconds() >= 1.5) {
                ejetando = false;
            }
        }
        // Se o botão A for pressionado, gerencia a compressão e o intake interno baseado na cor do elemento aliado
        else if (gamepad1.a) {
            if (!lg) {
                time.reset();
                lg = true;
            }

            // Ajusta a posição da compressão dependendo se o elemento é da aliança ou não
            if (nectarAlianca) {
                compressao.setPosition(.45);
            } else {
                compressao.setPosition(.15);
            }

            // Aguarda 1 segundo antes de ligar os motores internos com força total para puxar o elemento
            if (time.seconds() >= 1.0) {
                intakeInterno.setPower(1);
                servoInterno.setPower(-1);
            } else {
                intakeInterno.setPower(.3);
                servoInterno.setPower(-.3);
            }
        }
        // Se o botão do analógico direito for pressionado, posiciona a compressão diretamente
        else if (gamepad1.right_stick_button) {
            compressao.setPosition(.45);
        }
        // Estado padrão (nenhum botão acionado): desliga/reseta os mecanismos internos e zera a compressão
        else {
            lg = false;
            intakeInterno.setPower(.3);
            servoInterno.setPower(-.3);
            compressao.setPosition(.0);
        }
    }

    // Envia os dados de telemetria para a Driver Station do FTC para monitoramento em tempo real
    public void telemtria(Telemetry telemetry) {
        telemetry.addData("Potencia", pw);
        telemetry.addData("Distancia p/ potencia (in)", distanciaTiro);
        telemetry.addData("NectarVermelho", isVermelho);
        telemetry.addData("NectarAzul", isAzul);
        telemetry.addData("Polem", isAmarelo);
        telemetry.addData("Ejetando", ejetando);
    }

    // Inicializa e configura os motores, servos e sensores mapeados no robô
    public void inin(HardwareMap hardwareMap) {
        shoot = hardwareMap.get(DcMotor.class, "shooter");

        intakeInterno = hardwareMap.get(DcMotor.class, "intake-interno");
        intakeInterno.setDirection(DcMotorSimple.Direction.REVERSE);

        servoInterno = hardwareMap.get(CRServo.class, "servo-intake-interno");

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

    // No TeleOp, você chama passando a booleana da classe da torreta para rodar no loop principal
    public void roda(Gamepad gamepad1, boolean aliancaAzul) {
        detectColor();
        alterarComp(gamepad1, aliancaAzul);
    }
}