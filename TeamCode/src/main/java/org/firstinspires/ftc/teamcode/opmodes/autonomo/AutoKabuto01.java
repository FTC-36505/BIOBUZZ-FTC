package org.firstinspires.ftc.teamcode.opmodes.autonomo;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoKabuto01", group = "Autonomous")
public class AutoKabuto01 extends LinearOpMode {

    private DcMotor lancador;
    private DcMotor intakeExterno;
    private CRServo intakeInterno;
    private Servo rampaLancador;

    private double forcaTiro;

    private ElapsedTime cronometro = new ElapsedTime();
    private double tempo = 3;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56.167, 18.6551, 90);
    private final Pose point2Start = poseFactory.of(56.167, 18.6551, 90);
    private final Pose point2 = poseFactory.of(7.6297, 10.4875, -90);
    private final Pose point2Control1 = poseFactory.of(35.8506, 67.1132, 0);
    private final Pose point3Start = poseFactory.of(7.6297, 10.4875, 270);
    private final Pose point3 = poseFactory.of(6.4541, 102.8318, 270);
    private final Pose point3Control1 = poseFactory.of(47.5077, 72.5912, 0);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }
    public Command lancadorCommand() {
        return Command.build()
                .setStart(() -> {
                    cronometro.reset();
                    rampaLancador.setPosition(0.2);
                    if (follower.pose().x() <= 60) {
                        forcaTiro = 0.75;
                    } else {
                        forcaTiro = 0.75;
                    }
                    lancador.setPower(forcaTiro);
                })
                .setExecute(() -> {
                    if (cronometro.seconds() >= 1) {
                        intakeInterno.setPower(1);
                    }
                })
                .setDone(() -> {
                    // Sensor cor condição
                    return cronometro.seconds() >= 3.5;
                })
                .setEnd(endCondition -> {
                    intakeInterno.setPower(0);
                    lancador.setPower(0.2);
                });
    }

    public Command intakeCommand() {
        return Command.build()
                .setStart(() -> {
                    cronometro.reset();
                    intakeExterno.setPower(1);
                })
                .setDone(() -> {
                    return cronometro.seconds() >= tempo;
                })
                .setEnd(endCondition -> {
                    intakeExterno.setPower(0);
                });
    }


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                lancadorCommand(),
                follow(follower, path2()),
                intakeCommand(),
                follow(follower, path3())
        );
    }

    @Override
    public void runOpMode() {
        lancador = hardwareMap.get(DcMotor.class, "lancador");
        intakeExterno = hardwareMap.get(DcMotor.class, "intakeExterno");
        intakeInterno = hardwareMap.get(CRServo.class, "intakeInterno");
        rampaLancador = hardwareMap.get(Servo.class, "rampaLancador");

        rampaLancador.setDirection(Servo.Direction.REVERSE);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}