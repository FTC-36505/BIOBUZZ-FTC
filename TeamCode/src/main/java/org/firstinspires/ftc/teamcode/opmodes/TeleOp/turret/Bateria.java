package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Bateria: mostra a voltagem no INIT e avisa se estiver fraca.
 * Usada no INIT dos autos (AutoBase) e do TeleOp (TorretaTeleOp).
 */
public class Bateria {

    public static double MINIMO_V = 12.5;   // abaixo disso: aviso de bateria fraca

    /** Voltagem da bateria (V). Se não conseguir ler, devolve 0. */
    public static double voltagem(HardwareMap hardwareMap) {
        double menor = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) menor = Math.min(menor, v);
        }
        return menor == Double.POSITIVE_INFINITY ? 0 : menor;
    }

    /** Uma linha na telemetria: "Bateria: 12.9 V", com aviso se estiver fraca. */
    public static void telemetria(HardwareMap hardwareMap, Telemetry telemetry) {
        double v = voltagem(hardwareMap);
        if (v <= 0) return;
        if (v < MINIMO_V) {
            telemetry.addLine(String.format(">>> BATERIA FRACA: %.1f V  (troque antes da partida) <<<", v));
        } else {
            telemetry.addData("Bateria", "%.1f V", v);
        }
    }
}