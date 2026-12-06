package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * LimelightPose: corrige a odometria do TeleOp usando as AprilTags do campo.
 *
 * A limelight vê uma AprilTag e calcula onde o robô está no campo (botpose). Se essa posição for
 * confiável, a odometria é puxada AOS POUCOS na direção dela (só x e y; o heading continua o da odometria).
 *
 * LIMELIGHT NA TORRETA: a câmera gira junto com a torreta. Por isso, na interface da limelight,
 * a posição da câmera ("camera pose in robot space") é medida a partir do EIXO DA TORRETA
 * (com a torreta virada para a frente), e não do centro do robô. Assim a limelight devolve a posição
 * do EIXO DA TORRETA no campo, que não muda quando a torreta gira. Esta classe desconta a distância
 * do eixo até o centro do robô (EIXO_FRENTE / EIXO_ESQUERDA do TorretaConstantes).
 *
 * TRAVAS (para nunca estragar a pose):
 *   - só corrige com o robô quase parado (VEL_MAX_POL_S) e a torreta parada (sem borrar a imagem);
 *   - ignora leituras longe demais da odometria (SALTO_MAX_POL);
 *   - corrige devagar (FORCA), então uma leitura ruim sozinha quase não muda nada.
 *
 * COMO LIGAR (fazer UMA vez, com calma):
 *   1. Coloquem o pipeline de AprilTag da limelight em PIPELINE_APRILTAG e configurem a posição da
 *      câmera a partir do EIXO DA TORRETA (veja acima).
 *   2. Para TESTAR, coloquem MOSTRAR_TESTE = true e rodem o FullBot com o robô parado num lugar conhecido.
 *      A telemetria mostra "Limelight" (posição pela câmera) e "dif" (diferença para a odometria).
 *   3. Se a posição da câmera estiver girada/espelhada em relação à do Pedro, troquem ROTACAO_GRAUS
 *      (0, 90, 180 ou 270) até bater. Andem com o robô e confiram em 2 ou 3 lugares.
 *   4. Quando "dif" ficar pequena (1 a 3 pol) nos lugares testados: CORRIGIR = true.
 */
public class LimelightPose {

    public static boolean CORRIGIR = false;     // false = não corrige nada (teste antes de ligar!)
    public static boolean MOSTRAR_TESTE = false;// true = mostra a posição da câmera na telemetria (para testar)
    public static int PIPELINE_APRILTAG = 2;    // número do pipeline de AprilTag na limelight
    public static double ROTACAO_GRAUS = 0;     // giro entre o campo da limelight e o do Pedro (0/90/180/270)
    public static double CENTRO_POL = 70.75;    // centro do campo no Pedro (141.5 / 2)

    public static double VEL_MAX_POL_S = 5;     // só corrige com o robô andando menos que isso
    public static double SALTO_MAX_POL = 12;    // ignora leituras mais longe que isso da odometria
    public static double FORCA = 0.05;          // quanto puxa a cada ciclo (0 a 1). Pequeno = suave

    private Limelight3A limelight;
    private double llX = Double.NaN, llY = Double.NaN, diferenca = Double.NaN;
    private String status = "-";

    public LimelightPose(HardwareMap hardwareMap) {
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(PIPELINE_APRILTAG);
            limelight.start();
        } catch (Exception e) {
            limelight = null;   // sem limelight configurada: só não corrige nada
        }
    }

    /**
     * Recebe a pose da odometria, a velocidade do robô e se a torreta está parada.
     * Devolve a pose CORRIGIDA, ou null se não deve corrigir agora.
     */
    public Pose corrigir(Pose odometria, double velocidadeRobo, boolean torretaParada) {
        llX = llY = diferenca = Double.NaN;
        if (limelight == null) { status = "sem limelight"; return null; }

        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) { status = "sem AprilTag"; return null; }
        Pose3D botpose = r.getBotpose();
        if (botpose == null) { status = "sem AprilTag"; return null; }

        // posição que a limelight calculou = EIXO DA TORRETA (centro do campo, polegadas) -> coordenadas do Pedro
        Position pos = botpose.getPosition().toUnit(DistanceUnit.INCH);
        double a = Math.toRadians(ROTACAO_GRAUS);
        double eixoX = CENTRO_POL + pos.x * Math.cos(a) - pos.y * Math.sin(a);
        double eixoY = CENTRO_POL + pos.x * Math.sin(a) + pos.y * Math.cos(a);

        // do eixo da torreta para o CENTRO do robô (o eixo fica EIXO_FRENTE à frente do centro)
        double h = odometria.heading();
        llX = eixoX - (TorretaConstantes.EIXO_FRENTE * Math.cos(h) - TorretaConstantes.EIXO_ESQUERDA * Math.sin(h));
        llY = eixoY - (TorretaConstantes.EIXO_FRENTE * Math.sin(h) + TorretaConstantes.EIXO_ESQUERDA * Math.cos(h));
        diferenca = Math.hypot(llX - odometria.x(), llY - odometria.y());

        if (!CORRIGIR) { status = "só mostrando (CORRIGIR = false)"; return null; }
        if (velocidadeRobo > VEL_MAX_POL_S) { status = "robô andando"; return null; }
        if (!torretaParada) { status = "torreta girando"; return null; }
        if (diferenca > SALTO_MAX_POL) { status = "leitura longe demais: ignorada"; return null; }

        status = "corrigindo";
        return new Pose(odometria.x() + FORCA * (llX - odometria.x()),
                odometria.y() + FORCA * (llY - odometria.y()),
                odometria.heading());
    }

    public void telemetria(Telemetry telemetry) {
        if (!CORRIGIR && !MOSTRAR_TESTE) return;   // desligada: não ocupa a telemetria da partida
        if (Double.isNaN(llX)) {
            telemetry.addData("Limelight", status);
        } else {
            telemetry.addData("Limelight", "%.1f, %.1f  (dif %.1f pol)  %s", llX, llY, diferenca, status);
        }
    }
}