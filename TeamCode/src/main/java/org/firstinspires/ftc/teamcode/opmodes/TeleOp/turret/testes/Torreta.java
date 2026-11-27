package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.testes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Torreta que aponta para um ponto do campo usando a pose do Follower (Pedro + Pinpoint).
 * Serve para o autônomo e para o TeleOp.
 *
 * IMPORTANTE: esta classe NÃO chama follower.update().
 * Chame follower.update() no seu loop ANTES de torreta.update().
 *
 * Ângulo da torreta: 0 = frente do robô, positivo = anti-horário visto de cima.
 */
public class Torreta {

    // ===================== NÚMEROS QUE VOCÊ PODE MUDAR =====================
    static final String NOME_MOTOR = "torreta";
    static final boolean MOTOR_INVERTIDO = false;
    static final double TICKS_POR_VOLTA = 288;
    static final double RELACAO = 75.0 / 25.0;

    static final double EIXO_FRENTE = 0;
    static final double EIXO_ESQUERDA = 0;
    static final double AJUSTE_MIRA_GRAUS = 0;
    static final double LIMITE_GRAUS = 175;

    static final double KP = 1.5;
    static final double KD = 0.05;
    static final double POTENCIA_MAX = 1;

    // Pontos de mira (polegadas)
    static final double AZUL_NECTAR_X = 84.55, AZUL_NECTAR_Y = 82.25;
    static final double AZUL_HIVE_X = 84.02, AZUL_HIVE_Y = 57.31;
    static final double VERM_NECTAR_X = 57.13, VERM_NECTAR_Y = 58.72;
    static final double VERM_HIVE_X = 57.48, VERM_HIVE_Y = 84.37;

    // ===================== ESTADO =====================
    // static: sobrevive entre auto e TeleOp enquanto o app/Hub não reiniciar
    static double zeroTicks = 0;

    private final Follower follower;
    private final DcMotorEx motor;

    public boolean ligada = true;

    private double alvoX = AZUL_NECTAR_X, alvoY = AZUL_NECTAR_Y;

    // Valores calculados no último update() (para telemetria)
    public double distancia, anguloAlvo, angulo, erro, potencia;
    public boolean apontada, falhaEncoder, alcancavel;

    public Torreta(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        motor = hardwareMap.get(DcMotorEx.class, NOME_MOTOR);
        motor.setDirection(MOTOR_INVERTIDO ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        // NÃO usa STOP_AND_RESET_ENCODER, para o zero sobreviver entre OpModes
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ===================== CONFIGURAÇÃO =====================

    /** Define "isto é a frente do robô" (alinhe a torreta e chame). */
    public void zerar() {
        zeroTicks = motor.getCurrentPosition();
    }

    public void setAlvo(double x, double y) {
        alvoX = x;
        alvoY = y;
    }

    /** Escolhe o alvo pela aliança e pelo ponto (0 = nectar, 1 = hive). */
    public void escolherAlvo(boolean azul, int ponto) {
        if (azul) {
            if (ponto == 0) setAlvo(AZUL_NECTAR_X, AZUL_NECTAR_Y);
            else            setAlvo(AZUL_HIVE_X, AZUL_HIVE_Y);
        } else {
            if (ponto == 0) setAlvo(VERM_NECTAR_X, VERM_NECTAR_Y);
            else            setAlvo(VERM_HIVE_X, VERM_HIVE_Y);
        }
    }

    // ===================== LOOP =====================

    /** Chame uma vez por ciclo, depois de follower.update(). */
    public void update() {
        Pose pose = follower.pose();
        double h = pose.heading();

        double eixoX = pose.x() + EIXO_FRENTE * Math.cos(h) - EIXO_ESQUERDA * Math.sin(h);
        double eixoY = pose.y() + EIXO_FRENTE * Math.sin(h) + EIXO_ESQUERDA * Math.cos(h);

        double dx = alvoX - eixoX;
        double dy = alvoY - eixoY;
        distancia = Math.hypot(dx, dy);
        anguloAlvo = normalizar(Math.atan2(dy, dx) - h + Math.toRadians(AJUSTE_MIRA_GRAUS));

        double limite = Math.toRadians(LIMITE_GRAUS);
        alcancavel = Math.abs(anguloAlvo) <= limite;
        double meta = Range.clip(anguloAlvo, -limite, limite);

        angulo = anguloDaTorreta();
        double velocidade = velocidadeDaTorreta();
        erro = meta - angulo;
        potencia = KP * erro - KD * velocidade;
        potencia = Range.clip(potencia, -POTENCIA_MAX, POTENCIA_MAX);

        if (angulo >= limite && potencia > 0) potencia = 0;
        if (angulo <= -limite && potencia < 0) potencia = 0;
        falhaEncoder = Math.abs(angulo) > Math.toRadians(LIMITE_GRAUS + 25);
        if (!ligada || falhaEncoder) potencia = 0;

        motor.setPower(potencia);

        apontada = ligada && !falhaEncoder
                && Math.abs(erro) < Math.toRadians(2)
                && Math.abs(velocidade) < Math.toRadians(15);
    }

    /**
     * Controle manual. comando vai de -1 a 1 (positivo = anti-horário, visto de cima).
     * Respeita o limite de giro dos cabos e a POTENCIA_MAX.
     */
    public void manual(double comando) {
        angulo = anguloDaTorreta();
        double limite = Math.toRadians(LIMITE_GRAUS);

        potencia = Range.clip(comando, -1, 1) * POTENCIA_MAX;

        falhaEncoder = Math.abs(angulo) > Math.toRadians(LIMITE_GRAUS + 25);
        // Se o encoder falhou (zero errado), o limite não é confiável: deixa mover livre
        if (!falhaEncoder) {
            if (angulo >= limite && potencia > 0) potencia = 0;
            if (angulo <= -limite && potencia < 0) potencia = 0;
        }

        motor.setPower(potencia);
        apontada = false;
    }

    public void parar() {
        motor.setPower(0);
    }

    // ===================== AUXILIARES =====================

    public double anguloDaTorreta() {
        double ticks = motor.getCurrentPosition() - zeroTicks;
        return ticks / TICKS_POR_VOLTA / RELACAO * 2 * Math.PI;
    }

    public double velocidadeDaTorreta() {
        return motor.getVelocity() / TICKS_POR_VOLTA / RELACAO * 2 * Math.PI;
    }

    private double normalizar(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}