package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

@Disabled
public class colorSensorColor extends OpMode {

    NormalizedColorSensor sensor;

    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;

    // Variáveis de classe para poder mostrar na telemetria
    float red = 0, green = 0, blue = 0, soma = 0;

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

    @Override
    public void init() {
        sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }
        sensor.setGain(8.0f);
    }

    @Override
    public void loop() {
        detectColor();

        telemetry.addData("NectarVermelho", isVermelho);
        telemetry.addData("NectarAzul", isAzul);
        telemetry.addData("Polem", isAmarelo);
        telemetry.addLine("--- Valores Normalizados ---");
        telemetry.addData("R / G / B", "%.2f / %.2f / %.2f", red, green, blue);
        telemetry.addData("Soma (Luz)", "%.3f", soma);
    }
}