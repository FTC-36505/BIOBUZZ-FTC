package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Disabled
public class sensorColor extends OpMode {

    NormalizedColorSensor sensor;

    @Override
    public void init() {
        sensor = hardwareMap.get(NormalizedColorSensor.class, "sensor-torreta");
        sensor.setGain(2);
    }

    @Override
    public void loop() {
        NormalizedRGBA cores = sensor.getNormalizedColors();

        // 4) Converte para HSV. O "hue" (matiz) é o mais fácil de usar
        float[] hsv = new float[3];
        Color.colorToHSV(cores.toColor(), hsv);
        float hue = hsv[0];

        // 5) Lê a distância (o sensor também mede proximidade)
        double distancia = ((DistanceSensor) sensor).getDistance(DistanceUnit.CM);

        // 6) Mostra tudo na tela do Driver Station
        telemetry.addData("Vermelho", cores.red);
        telemetry.addData("Verde", cores.green);
        telemetry.addData("Azul", cores.blue);
        telemetry.addData("Hue", hue);
        telemetry.addData("Distancia (cm)", distancia);
        telemetry.update();
    }
}
