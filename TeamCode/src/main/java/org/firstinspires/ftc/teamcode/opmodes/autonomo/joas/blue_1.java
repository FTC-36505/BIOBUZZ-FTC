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

// Aliança AZUL. Torreta, pose salva e telemetria ficam na AutoBase.
@Disabled
public class blue_1 extends AutoBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = Posicoes.BLUE_1;   // (85.75, 133.75, -90)
    private final Pose path1 = poseFactory.of(133.75, 112.75, -270);
    private final Pose point2Start = poseFactory.of(133.75, 112.75, -270);
    private final Pose point2 = poseFactory.of(133.75, 133.75, -270);
    private final Pose point3Start = poseFactory.of(133.75, 133.75, -270);
    private final Pose point3 = poseFactory.of(127.75, 46.75, -270);
    private final Pose point3Control1 = poseFactory.of(93.0592, 72.7933, 0);

    @Override protected boolean azul() { return true; }
    @Override protected Pose inicio() { return start; }
    @Override protected String nome() { return "blue_1"; }

    // Autonomous routine
    @Override
    protected Command rotina() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }
}