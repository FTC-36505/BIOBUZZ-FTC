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
public class blue_3 extends AutoBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = Posicoes.BLUE_3;   // (79.75, 7.75, 90)
    private final Pose path1 = poseFactory.of(127.75, 25.75, -10.6197);
    private final Pose path1Control1 = poseFactory.of(79.75, 34.75, 0);

    @Override protected boolean azul() { return true; }
    @Override protected Pose inicio() { return start; }
    @Override protected String nome() { return "blue_3"; }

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