package org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret;

import static org.firstinspires.ftc.teamcode.opmodes.TeleOp.turret.TorretaConstantes.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Torreta com mira por odometria. Funciona no auto e no TeleOp.
 *
 * COMO USAR (a cada ciclo do loop):
 *   follower.update();
 *   torreta.setAlvo(x, y);
 *   torreta.setEstado(TorretaMotor.Estado.MIRA);   // ou setAnguloManual(rad)
 *   torreta.atualizar(follower.pose());
 *
 * Ângulos em RADIANOS. 0 = frente do robô, positivo = anti-horário visto de cima.
 *
 * Estados:
 *   MIRA     = aponta para o alvo
 *   MANUAL   = vai para o ângulo definido em setAnguloManual()
 *   DESCANSO = fica no ângulo de descanso
 *   PARADA   = proteção contra travamento (automático)
 */
public class TorretaMotor {

    public enum Estado {
        PARADA, MANUAL, MIRA, DESCANSO
    }

    // static: o zero sobrevive entre auto e TeleOp enquanto o app/Hub não reiniciar
    private static double zeroTicks = 0;

    private final DcMotorEx motor;
    private final TorretaControlador controlador = new TorretaControlador();
    private final ElapsedTime relogio = new ElapsedTime();

    private Estado estado = Estado.DESCANSO;
    private Estado estadoPedido = Estado.DESCANSO;
    private boolean recuperando = false;
    private double tempoParada = Double.NaN;
    private double anguloManual = 0;
    private double ultimoTempo = Double.NaN;

    // encoder
    private double ticks = 0;
    private double angulo = 0;
    private double velocidade = 0;
    private boolean falhaEncoder = false;

    // controle
    private double meta = 0;
    private boolean dentroLimites = true;
    private double potencia = 0;

    // mira
    private double alvoX = 0, alvoY = 0;
    private double alvoAngulo = 0;
    private double alvoAnguloAnterior = Double.NaN;
    private double taxaAlvo = 0;
    private double distancia = Double.NaN;
    private double tempoAdiantamento = 0;

    // velocidade do robô (para atirar andando)
    private double poseTempo = Double.NaN;
    private double ultimoX = 0, ultimoY = 0;
    private double velX = 0, velY = 0;

    public TorretaMotor(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, NOME_MOTOR);
        motor.setDirection(MOTOR_INVERTIDO ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        // NÃO usa STOP_AND_RESET_ENCODER, para o zero sobreviver entre OpModes
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ===================== CONFIGURAÇÃO =====================

    public void setEstado(Estado novo) {
        if (novo != Estado.PARADA) estadoPedido = novo;
    }

    /** Pede o modo MANUAL indo para este ângulo (radianos). */
    public void setAnguloManual(double radianos) {
        anguloManual = radianos;
        setEstado(Estado.MANUAL);
    }

    public void setAlvo(double x, double y) {
        if (x != alvoX || y != alvoY) {
            alvoX = x;
            alvoY = y;
            alvoAnguloAnterior = Double.NaN;  // evita pico no feedforward ao trocar de alvo
            taxaAlvo = 0;
        }
    }

    /** Define "aqui é a frente do robô" (alinhe a torreta antes de chamar). */
    public void zerarAqui() {
        zeroTicks = motor.getCurrentPosition();
        lerEncoder();
    }

    /** Chame depois de resetar a pose do robô (limpa velocidade e feedforward). */
    public void resetarHistorico() {
        poseTempo = Double.NaN;
        velX = 0;
        velY = 0;
        alvoAnguloAnterior = Double.NaN;
        taxaAlvo = 0;
    }

    // ===================== LOOP =====================

    /** Chame UMA vez por ciclo, depois de follower.update(). */
    public void atualizar(Pose robo) {
        double agora = relogio.seconds();
        double dt = Double.isNaN(ultimoTempo) ? 0 : agora - ultimoTempo;
        ultimoTempo = agora;

        calcularMira(robo, agora, dt);

        lerEncoder();
        if (falhaEncoder) {
            definirPotencia(0);
            return;
        }
        velocidade += FILTRO_VELOCIDADE_ALFA * (ticksParaAngulo(motor.getVelocity()) - velocidade);

        if (estado == Estado.PARADA) {
            manterParado();
            if (agora - tempoParada >= TRAVA_ESPERA_S) {
                recuperando = true;
                mudarEstado(Estado.DESCANSO, agora);
            }
            return;
        }

        if (!recuperando) mudarEstado(proximoEstado(), agora);
        dirigir(agora, dt);
    }

    public void parar() {
        definirPotencia(0);
    }

    public void lerEncoder() {
        ticks = motor.getCurrentPosition() - zeroTicks;
        angulo = ticksParaAngulo(ticks);
        falhaEncoder = angulo < Math.toRadians(LIMITE_MIN_GRAUS - MARGEM_FALHA_GRAUS)
                || angulo > Math.toRadians(LIMITE_MAX_GRAUS + MARGEM_FALHA_GRAUS);
    }

    // ===================== ESTADOS =====================

    private Estado proximoEstado() {
        // alvo fora do alcance (zona cega atrás do robô): descansa em vez de bater no limite
        if (estadoPedido == Estado.MIRA && !TorretaControlador.dentroDosLimites(alvoAngulo)) {
            return Estado.DESCANSO;
        }
        return estadoPedido;
    }

    private void mudarEstado(Estado novo, double agora) {
        if (novo == estado) return;
        if (novo == Estado.PARADA) tempoParada = agora;
        controlador.resetar();
        estado = novo;
    }

    private double objetivoAngulo() {
        switch (estado) {
            case MIRA:
                return alvoAngulo;
            case MANUAL:
                return anguloManual;
            default:
                return Math.toRadians(ANGULO_DESCANSO_GRAUS);
        }
    }

    private void dirigir(double agora, double dt) {
        double objetivo = objetivoAngulo();
        dentroLimites = TorretaControlador.dentroDosLimites(objetivo);
        meta = dentroLimites ? objetivo : 0;

        double taxa = (estado == Estado.MIRA && dentroLimites) ? taxaAlvo : 0;
        double saida = controlador.calcular(angulo, meta, velocidade, taxa, dt);

        if (controlador.travada(saida, meta - angulo, velocidade, agora)) {
            mudarEstado(Estado.PARADA, agora);
            definirPotencia(0);
            return;
        }
        definirPotencia(saida);

        if (recuperando && estado == Estado.DESCANSO && estaEstabilizada()) recuperando = false;
    }

    private void manterParado() {
        controlador.resetar();
        meta = angulo;
        definirPotencia(0);
    }

    private void definirPotencia(double saida) {
        potencia = saida;
        motor.setPower(saida);
    }

    // ===================== MIRA =====================

    private void calcularMira(Pose robo, double agora, double dt) {
        atualizarVelocidadeRobo(robo, agora);

        double h = robo.heading();
        double c = Math.cos(h), s = Math.sin(h);
        // posição do eixo da torreta no campo
        double pivoX = robo.x() + EIXO_FRENTE * c - EIXO_ESQUERDA * s;
        double pivoY = robo.y() + EIXO_FRENTE * s + EIXO_ESQUERDA * c;

        double mx = pivoX, my = pivoY;
        tempoAdiantamento = 0;
        if (ATIRAR_ANDANDO) {
            double[] adiantado = adiantar(pivoX, pivoY, velX, velY, alvoX, alvoY);
            mx = adiantado[0];
            my = adiantado[1];
            tempoAdiantamento = adiantado[2];
        }

        alvoAngulo = wrap(Math.atan2(alvoY - my, alvoX - mx) - h + Math.toRadians(AJUSTE_MIRA_GRAUS));
        distancia = Math.hypot(alvoX - mx, alvoY - my);
        atualizarTaxaAlvo(dt);
    }

    private void atualizarVelocidadeRobo(Pose robo, double agora) {
        if (!Double.isNaN(poseTempo) && agora > poseTempo) {
            double vx = (robo.x() - ultimoX) / (agora - poseTempo);
            double vy = (robo.y() - ultimoY) / (agora - poseTempo);
            if (Math.hypot(vx, vy) <= VEL_ROBO_MAX_POL_S) {
                velX += VEL_POSE_ALFA * (vx - velX);
                velY += VEL_POSE_ALFA * (vy - velY);
            }
        }
        poseTempo = agora;
        ultimoX = robo.x();
        ultimoY = robo.y();
    }

    private void atualizarTaxaAlvo(double dt) {
        if (!Double.isNaN(alvoAnguloAnterior) && dt > 0) {
            double max = Math.toRadians(FF_TAXA_MAX_GRAUS_S);
            double taxa = Range.clip(wrap(alvoAngulo - alvoAnguloAnterior) / dt, -max, max);
            taxaAlvo += FF_FILTRO_ALFA * (taxa - taxaAlvo);
        }
        alvoAnguloAnterior = alvoAngulo;
    }

    /** Onde o robô vai estar quando a bola sair. Retorna {x, y, tempo}. */
    private double[] adiantar(double x, double y, double vx, double vy, double ax, double ay) {
        double t = ATRASO_TRANSFERENCIA_S + tempoDeVoo(Math.hypot(ax - x, ay - y));
        for (int i = 0; i < 3; i++) {
            t = ATRASO_TRANSFERENCIA_S
                    + tempoDeVoo(Math.hypot(ax - (x + vx * t), ay - (y + vy * t)));
        }
        return new double[]{x + vx * t, y + vy * t, t};
    }

    private static double tempoDeVoo(double distancia) {
        int n = Math.min(TOF_DIST_POL.length, TOF_S.length);
        if (distancia <= TOF_DIST_POL[0]) return TOF_S[0];
        for (int i = 1; i < n; i++) {
            if (distancia <= TOF_DIST_POL[i]) {
                double t = (distancia - TOF_DIST_POL[i - 1]) / (TOF_DIST_POL[i] - TOF_DIST_POL[i - 1]);
                return TOF_S[i - 1] + t * (TOF_S[i] - TOF_S[i - 1]);
            }
        }
        return TOF_S[n - 1];
    }

    // ===================== AUXILIARES =====================

    public static double wrap(double radianos) {
        return Math.atan2(Math.sin(radianos), Math.cos(radianos));
    }

    public static double ticksParaAngulo(double ticks) {
        return ticks / TICKS_POR_VOLTA / RELACAO * 2 * Math.PI;
    }

    // ===================== CONSULTAS =====================

    public boolean estaEstabilizada() {
        return !falhaEncoder
                && Math.abs(meta - angulo) < Math.toRadians(TOLERANCIA_GRAUS)
                && Math.abs(velocidade) < Math.toRadians(ESTABILIZADA_VEL_GRAUS_S);
    }

    /** Distância e velocidade do robô dentro do aceitável para atirar. */
    public boolean boaParaAtirar() {
        return distancia <= DIST_MAX_TIRO_POL && getVelocidadeRobo() <= VEL_MAX_TIRO_POL_S;
    }

    /** Pronta para atirar: mirando, no alcance, parada no alvo e com tiro válido. */
    public boolean isApontada() {
        return estado == Estado.MIRA && dentroLimites && estaEstabilizada() && boaParaAtirar();
    }

    public Estado getEstado() { return estado; }
    public Estado getEstadoPedido() { return estadoPedido; }
    public double getAngulo() { return angulo; }
    public double getAnguloAlvo() { return alvoAngulo; }
    public double getErro() { return meta - angulo; }
    public double getDistancia() { return distancia; }
    public double getTicks() { return ticks; }
    public double getPotencia() { return potencia; }
    public boolean isFalhaEncoder() { return falhaEncoder; }
    public boolean isAlcancavel() { return TorretaControlador.dentroDosLimites(alvoAngulo); }
    public double getVelocidadeRobo() { return Math.hypot(velX, velY); }
    public double getTempoAdiantamento() { return tempoAdiantamento; }

    public void adicionarTelemetria(Telemetry t) {
        t.addData("Torreta estado", estado);
        t.addData("Torreta estado pedido", estadoPedido);
        t.addData("Torreta recuperando (travou antes)", recuperando);
        t.addData("Torreta apontada", isApontada());
        t.addData("Distância até o alvo (in)", distancia);
        t.addData("Alcançável", isAlcancavel());
        t.addData("Ângulo desejado (deg)", Math.toDegrees(alvoAngulo));
        t.addData("Ângulo atual (deg)", Math.toDegrees(angulo));
        t.addData("Erro (deg)", Math.toDegrees(meta - angulo));
        t.addData("Taxa do alvo (deg/s)", Math.toDegrees(taxaAlvo));
        t.addData("Velocidade do robô (in/s)", getVelocidadeRobo());
        t.addData("Tempo de adiantamento (s)", tempoAdiantamento);
        t.addData("Potência da torreta", potencia);
        t.addData("Ticks", ticks);
        t.addData("FALHA DE ENCODER", falhaEncoder);
    }
}