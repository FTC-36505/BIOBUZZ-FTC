package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

@TeleOp(name = "cores")
public class colorSensorColor extends OpMode {

    NormalizedColorSensor sensor;

    public boolean isVermelho = false;
    public boolean isAzul = false;
    public boolean isAmarelo = false;


    public void detectColor() {
        isVermelho = false;
        isAzul = false;
        isAmarelo = false;

        NormalizedRGBA colors = sensor.getNormalizedColors();

            float red = colors.red;
            float green = colors.green;
            float blue = colors.blue;

            if (blue > red && blue > green && blue > 0.40f) {
                isAzul = true;
            } else if (red > blue && red > (green * 1.45f)) {
                isVermelho = true;
            } else if (red > blue && green > blue && (red + green) > 0.72f) {
                isAmarelo = true;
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
        telemetry.addData("NectarVermelho", isVermelho);
        telemetry.addData("NectarAzul", isAzul);
        telemetry.addData("Polem", isAmarelo);
    }
}
