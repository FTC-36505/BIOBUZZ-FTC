package org.firstinspires.ftc.teamcode.opmodes.autonomo.joas;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.Posicoes;
import org.firstinspires.ftc.teamcode.opmodes.autonomo.OFC.AutoBase;

// Aliança VERMELHA. Torreta, pose salva e telemetria ficam na AutoBase.
@Disabled
public class red_3 extends AutoBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ATENÇÃO: conferir esta partida no campo (veja o comentário em Posicoes.RED_3)
    private final Pose start = Posicoes.RED_3;   // (59.2755, 140.3287, 90)
    private final Pose path1 = poseFactory.of(10.5803, 117.0131, 163.7944);
    private final Pose path1Control1 = poseFactory.of(63.748, 101.5608, 0);

    @Override protected boolean azul() { return false; }
    @Override protected Pose inicio() { return start; }
    @Override protected String nome() { return "red_3"; }

    // Autonomous routine
    @Override
    protected Command rotina() {
        return sequential(
                follow(follower, path1())
        );
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).tangent();
    }
}