package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.math.Pose;

/**
 * Guarda a última pose do robô para o TeleOp continuar de onde o auto parou.
 *
 * NO AUTO (a cada ciclo do loop):   PoseSalva.salvar(follower.pose());
 *
 * O TeleOp também salva a pose a cada ciclo, então se ele for reiniciado no meio da partida
 * ele continua de onde estava.
 */
public class PoseSalva {

    public static Pose pose = null;
    public static long tempoMs = 0;

    public static void salvar(Pose p) {
        pose = new Pose(p.x(), p.y(), p.heading());   // cópia, para não ser alterada depois
        tempoMs = System.currentTimeMillis();
    }

    /** true se existe uma pose salva e ela é mais recente que maxSegundos. */
    public static boolean valida(double maxSegundos) {
        return pose != null && idadeSegundos() <= maxSegundos;
    }

    public static double idadeSegundos() {
        return (System.currentTimeMillis() - tempoMs) / 1000.0;
    }

    public static void limpar() {
        pose = null;
    }
}