package org.firstinspires.ftc.teamcode.opmodes.TeleOp.testes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "sensor-sensor-sensor")
public class sensor extends OpMode {

    Limelight3A limelight;
    int pipeline = 3; // polem = 3 --- necAzul = 4 --- necVermelho = 5
    String detectado = "Aguardando...";

    ElapsedTime temp = new ElapsedTime();
    final double espera = 35;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(pipeline); // Define o pipeline inicial apenas uma vez
        limelight.start();
        temp.reset();
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.getPipelineIndex() == pipeline) {
            if (result.isValid()) {
                if (pipeline == 3) {
                    detectado = "POLEM";
                } else if (pipeline == 4) {
                    detectado = "NECTAR AZUL";
                } else if (pipeline == 5) {
                    detectado = "NECTAR VERMELHO";
                }
                temp.reset();
            } else if (temp.milliseconds() >= espera) {
                detectado = "Procurando...";
                pipeline++;
                if (pipeline > 5) pipeline = 3;

                limelight.pipelineSwitch(pipeline);
                temp.reset();
            }
        }

        telemetry.addData("Detectado", detectado);
        telemetry.addData("Pipeline Pedido", pipeline);
        telemetry.addData("Pipeline Real", result != null ? result.getPipelineIndex() : -1);
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}