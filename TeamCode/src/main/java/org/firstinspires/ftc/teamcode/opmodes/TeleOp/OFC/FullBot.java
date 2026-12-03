package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.cmShooter;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems.intake;
import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaTeleOp;

/**
 * FullBot
 *
 * TeleOp COMPLETO do robô. Em vez de reescrever tudo, ele HERDA da TorretaTeleOp
 * (que já cuida da torreta, da odometria, da pose/aliança vinda do auto e das rodas com field centric)
 * e só acrescenta os outros subsistemas: o shooter (cmShooter) e o intake.
 *
 * Isso é possível porque a TorretaTeleOp tem dois "ganchos" (métodos vazios) que a classe filha
 * pode sobrescrever: subsistemas() e telemetriaExtra(). A TorretaTeleOp chama os dois a cada ciclo.
 *
 * Mapa completo dos controles: veja o comentário no topo da TorretaTeleOp.
 *   gamepad1 = torreta + shooter;
 *   gamepad2 = rodas + intake externo.
 */
@TeleOp(name = "FullBot", group = "Tuning")
public class FullBot extends TorretaTeleOp {

    cmShooter cms = new cmShooter();   // shooter e transporte interno
    intake intkk = new intake();       // intake externo

    @Override
    public void init() {
        super.init();                  // primeiro faz o init da TorretaTeleOp (odometria, torreta, rodas, pose do auto)
        cms.inin(hardwareMap);         // depois configura o hardware do shooter
        intkk.inin(hardwareMap);       // e o do intake
    }

    // Chamado a cada ciclo pela TorretaTeleOp: roda os subsistemas extras
    @Override
    protected void subsistemas() {
        // A potência do shooter vem da distância até o alvo (tabela no cmShooter).
        // Sem pose conhecida a distância não vale nada, então manda NaN e o shooter usa a potência padrão.
        double distancia = poseConhecida ? torreta.getDistancia() : Double.NaN;
        cms.roda(gamepad1, azul, distancia);
        intkk.roda(gamepad2, cms.isEjetando());
    }

    // Chamado a cada ciclo pela TorretaTeleOp: acrescenta a telemetria do shooter
    @Override
    protected void telemetriaExtra() {
        cms.telemtria(telemetry);
    }
}