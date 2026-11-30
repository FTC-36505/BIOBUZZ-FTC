package org.firstinspires.ftc.teamcode.pedro;


import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.algorithm.Foresight;


import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;


public class Constants {


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("F-E");
        c.frontRightName.set("F-D");
        c.backLeftName.set("T-E");
        c.backRightName.set("T-D");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });


    // =====================================================================================
    // ODOMETRIA (PINPOINT)
    //
    // Convenção do Pedro, vista de CIMA do robô, com a frente para cima:
    //     +x = para a FRENTE      -x = para TRÁS
    //     +y = para a ESQUERDA    -y = para a DIREITA
    // Offsets em POLEGADAS, medidos a partir do CENTRO do robô.
    //
    // Medidas do seu robô: comprimento 306 mm, largura 269.8 mm (centro a 134.9 mm da frente e da traseira)
    //
    // Os pods são identificados pela FUNÇÃO (o que a rodinha mede), não pelo nome da porta:
    //
    // POD "FORWARD" (a rodinha gira quando o robô anda para a FRENTE; na foto é o pod de BAIXO):
    //     está a 153 mm da lateral, ou seja, bem no meio  ->  deslocamento lateral = 0
    // POD "STRAFE" (a rodinha gira quando o robô anda para o LADO; na foto é o pod de CIMA):
    //     está a 111.2 mm da frente e o centro está a 134.9 mm  ->  23.7 mm À FRENTE do centro = +0.93 pol
    //
    // CONFIRME na prática qual pod é o forward (empurre o robô para a frente: a rodinha que gira é a forward).
    // SE for o contrário (o pod de CIMA for o forward e o de BAIXO o strafe), use:
    //     OFFSET_POD_FORWARD_LATERAL_POL = 0.0   e   OFFSET_POD_STRAFE_FRENTE_POL = -2.27
    //
    // No Constants do Pedro 3.x os nomes são:
    //     xPodOffset = deslocamento lateral do pod FORWARD   (+ esquerda, - direita)
    //     yPodOffset = deslocamento p/ frente do pod STRAFE  (+ frente,   - atrás)
    // =====================================================================================
    public static final double OFFSET_POD_FORWARD_LATERAL_POL = 0.0;   // pod forward: centrado
    public static final double OFFSET_POD_STRAFE_FRENTE_POL = 0.93;    // pod strafe: 0.93 pol à frente do centro

    // Direção dos pods. Teste: empurre o robô com a mão.
    //   - Para a FRENTE, o x tem que AUMENTAR  -> se diminuir, troque X_POD_DIRECAO.
    //   - Para a ESQUERDA, o y tem que AUMENTAR -> se diminuir, troque Y_POD_DIRECAO.
    // (O TestePods tem um teste que diz qual trocar: botões X e B.)
    // Como o seu auto já funciona, deixei como estava (FORWARD / FORWARD).
    public static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECAO =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;   // pod forward
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECAO =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;   // pod strafe


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(OFFSET_POD_FORWARD_LATERAL_POL);
        c.yPodOffset.set(OFFSET_POD_STRAFE_FRENTE_POL);
        c.xPodDirection.set(X_POD_DIRECAO);
        c.yPodDirection.set(Y_POD_DIRECAO);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });


    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.15440063022179487);
                Controller secondaryTranslationalForward = Controller.proportional(0.0570469072061303);
                Controller primaryTranslationalLateral = Controller.proportional(0.2243687628896536);
                Controller secondaryTranslationalLateral = Controller.proportional(0.08289826264396663);


                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));


                c.coast.set(Controller.proportionalFeedforward(0.01899862137048946));
                c.brake.set(Controller.proportionalFeedforward(0.01614882816491604));


                c.headingFeedback.set(Controller.proportional(1.816700623060893));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05452961103420479, 0.004935221302625899));


                c.linearBrakeCoefficients.set(Matrix.diag(0.08040370074080706, 0.09745067585437965));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010191594929760796, 8.997499566827323E-4));


                c.maxAchievableForwardVelocity.set(59.074426718158705);
                c.maxAchievableStrafeVelocity.set(53.36819996960598);
                c.naturalForwardDeceleration.set(76.56032118017431);
                c.naturalStrafeDeceleration.set(82.03463788006009);

                c.maxPathSpeed.set(.8);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}