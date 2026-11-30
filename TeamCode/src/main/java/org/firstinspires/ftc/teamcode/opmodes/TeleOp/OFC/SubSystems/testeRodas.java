package org.firstinspires.ftc.teamcode.opmodes.TeleOp.OFC.SubSystems;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class testeRodas {

    private Follower follower;

    public void inin(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    public void roda(Gamepad gamepad2) {
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad2.left_stick_y,
                gamepad2.left_stick_x,
                gamepad2.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();
    }
}
