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
public class red_2 extends AutoBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = Posicoes.RED_2;   // (7.9599, 20.01, -90)
    private final Pose path1 = poseFactory.of(7.9599, 7.9211, -90);
    private final Pose point2Start = poseFactory.of(7.9599, 7.9211, -90);
    private final Pose point2 = poseFactory.of(10.3449, 99.0431, -90);
    private final Pose point2Control1 = poseFactory.of(53.1095, 78.7315, 0);

    @Override protected boolean azul() { return false; }
    @Override protected Pose inicio() { return start; }
    @Override protected String nome() { return "red_2"; }

    // Autonomous routine
    @Override
    protected Command rotina() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
}