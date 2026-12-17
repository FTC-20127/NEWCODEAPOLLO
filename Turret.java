package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Turret driven by two Axon MAX CRServos (turretA, turretB) + AndyMark encoder on QUADRATURE.
 * The encoder is plugged into the ENCODER port of the "intake" motor.
 *
 * RULES:
 *   - Turret must point STRAIGHT AHEAD when START is pressed (that becomes 0 deg).
 *   - Never put "intake" in RUN_USING_ENCODER / RUN_TO_POSITION, and never STOP_AND_RESET_ENCODER it.
 */
public class Turret {

    // ---------- hardware settings ----------
    public static boolean USE_ENCODER = true;
    /** Name of the motor whose ENCODER port the turret encoder is plugged into. */
    public static String QUAD_PORT_MOTOR = "intake";
    /** Encoder counts per ONE encoder shaft turn (verify: 90 deg by hand must read 90). */
    public static double TICKS_PER_ENCODER_REV = 4096.0;
    public static int SERVO_DIR = 1;                              // +1 = positive power turns turret LEFT
    public static int SERVO_B_DIR = 1;                            // 1 = same as turretA, -1 = opposite
    public static int ENCODER_DIR = 1;                            // +1 = angle rises when turning LEFT
    public static double ENCODER_TURNS_PER_TURRET_TURN = 200.0 / 64.0;
    public static double TRAVEL_DEG = 160.0;                      // wire limit each way from START

    /** Target just past the wire limit by <= this: hold at limit instead of whipping around. */
    public static double SEAM_HOLD_DEG = 30.0;

    // ---------- battery compensation ----------
    /** Scale turret power by NOMINAL_VOLTAGE / battery so it behaves the same on full and low batteries. */
    public static boolean VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    // ---------- control tuning ----------
    public static double ODOM_KP = 0.02;
    public static double ODOM_KD = 0.0012;           // braking as it approaches the target (more = less overshoot)
    /** Feedforward: power per (deg/s) of target movement. Makes the turret keep up while driving/turning. */
    public static double ODOM_KV = 0.0015;
    public static double TARGET_RATE_FILTER = 0.4;   // 0..1, smoothing of target speed
    public static double MAX_TARGET_RATE = 400.0;    // deg/s clamp
    public static double TARGET_JUMP_DEG = 20.0;     // bigger one-loop jumps (e.g. CELL flip) don't count as speed
    public static double MIN_POWER = 0.07;           // smallest push near target (too high = overshoot)
    public static double TOLERANCE_DEG = 1.0;
    public static double LOCK_BAND_DEG = 0.75;
    public static double HOME_KP = 0.01;
    public static double MAX_POWER = 1.0;

    private final CRServo servoA;
    private final CRServo servoB;
    private final DcMotorEx quad;

    private enum Mode { IDLE, HOME, ODOMETRY_AIM }
    private Mode mode = Mode.IDLE;
    private boolean started = false;

    private double targetTurretDeg = 0.0;
    private double lastTargetDeg = Double.NaN;
    private double targetRate = 0.0;
    private double lastAngleDeg = Double.NaN;
    private long lastUpdateNs = 0;
    private boolean onTarget = false;
    private boolean holdingAtLimit = false;
    private double lastError = 999.0;
    private double lastPower = 0.0;
    private double voltScale = 1.0;
    private String note = "";

    private int ticks = 0;
    private int zeroTicks = 0;
    private double angleDeg = 0.0;
    private double startAngleDeg = 0.0;

    public Turret(HardwareMap hardwareMap) {
        servoA = hardwareMap.get(CRServo.class, "turretA");
        servoB = hardwareMap.get(CRServo.class, "turretB");
        DcMotorEx q = null;
        if (USE_ENCODER) {
            try {
                q = hardwareMap.get(DcMotorEx.class, QUAD_PORT_MOTOR);
            } catch (RuntimeException e) {
                q = null;
            }
        }
        quad = q;
    }

    private boolean encoderOn() { return USE_ENCODER && quad != null; }

    private double ticksPerTurretTurn() {
        return TICKS_PER_ENCODER_REV * ENCODER_TURNS_PER_TURRET_TURN;
    }

    private void readEncoder() {
        ticks = quad.getCurrentPosition();
        angleDeg = ENCODER_DIR * (ticks - zeroTicks) / ticksPerTurretTurn() * 360.0;
    }

    /** Call every loop with the current battery voltage (from MainTeleop). */
    public void setBatteryVoltage(double volts) {
        if (volts > 8.0 && volts < 15.0) voltScale = NOMINAL_VOLTAGE / volts;
    }

    public void init() {
        startAngleDeg = 0.0;
        if (!encoderOn()) { angleDeg = 0; return; }
        zeroTicks = quad.getCurrentPosition();   // 0 deg in INIT so the hand-turn test is easy to read
        readEncoder();
    }

    public void start() {
        started = true;
        if (encoderOn()) {
            zeroTicks = quad.getCurrentPosition();   // straight ahead at START = 0 deg
            readEncoder();
        }
        startAngleDeg = 0.0;
        lastAngleDeg = Double.NaN;
        lastTargetDeg = Double.NaN;
        targetRate = 0.0;
        lastUpdateNs = System.nanoTime();
    }

    /** Aim the turret to a robot-relative angle (+ = LEFT) from Pinpoint. */
    public void aimToAngle(double desiredTurretDeg) {
        this.mode = Mode.ODOMETRY_AIM;
        this.targetTurretDeg = desiredTurretDeg;
    }

    public void home() {
        mode = Mode.HOME;
        lastTargetDeg = Double.NaN;
        targetRate = 0.0;
    }

    public void idle() {
        mode = Mode.IDLE;
        lastTargetDeg = Double.NaN;
        targetRate = 0.0;
    }

    // Legacy compatibility stubs so old OpModes still compile
    public void track(double tagTxDeg, double robotTurnRateDps, double robotHeadingDeg) { home(); }
    public void forgetTagDirection() { }

    public void update() {
        long now = System.nanoTime();
        double dt = (lastUpdateNs == 0) ? 0.0 : (now - lastUpdateNs) / 1e9;
        lastUpdateNs = now;
        boolean dtOk = dt > 0.001 && dt < 0.2;

        if (encoderOn()) readEncoder();

        // Derivative on measured angle (no kick when the target jumps)
        double angleRate = 0.0;
        if (!Double.isNaN(lastAngleDeg) && dtOk) angleRate = (angleDeg - lastAngleDeg) / dt;
        lastAngleDeg = angleDeg;

        double power = 0.0; // + = turret LEFT

        if (!encoderOn()) {
            note = "NO encoder: motor \"" + QUAD_PORT_MOTOR + "\" not in config!";
            onTarget = false;
        } else if (mode == Mode.ODOMETRY_AIM) {
            // ---- how fast is the target moving? (for feedforward) ----
            double rawRate = 0.0;
            if (!Double.isNaN(lastTargetDeg) && dtOk) {
                double d = targetTurretDeg - lastTargetDeg;
                while (d > 180.0) d -= 360.0;
                while (d < -180.0) d += 360.0;
                if (Math.abs(d) < TARGET_JUMP_DEG) rawRate = d / dt;
            }
            lastTargetDeg = targetTurretDeg;
            targetRate += TARGET_RATE_FILTER * (rawRate - targetRate);
            targetRate = Math.max(-MAX_TARGET_RATE, Math.min(MAX_TARGET_RATE, targetRate));

            double goalDeg = nearestReachable(targetTurretDeg);
            double error = goalDeg - angleDeg;
            lastError = error;

            if (Math.abs(error) <= TOLERANCE_DEG) onTarget = true;
            else if (Math.abs(error) > TOLERANCE_DEG + LOCK_BAND_DEG) onTarget = false;

            if (!onTarget) {
                power = ODOM_KP * error - ODOM_KD * angleRate;
                if (Math.signum(power) == Math.signum(error) && Math.abs(power) < MIN_POWER) {
                    power = Math.copySign(MIN_POWER, power);
                }
            }
            // Feedforward keeps the turret moving WITH the target (even while "on target")
            if (!holdingAtLimit) power += ODOM_KV * targetRate;

            if (holdingAtLimit) note = String.format("HOLD at limit (target %.0f° behind)", targetTurretDeg);
            else note = onTarget ? "on target" : String.format("aiming -> %.1f°", goalDeg);
        } else if (mode == Mode.HOME) {
            onTarget = false;
            double error = nearestReachable(0.0) - angleDeg;
            if (Math.abs(error) > 2.0) {
                power = HOME_KP * error;
                if (Math.abs(power) < MIN_POWER) power = Math.copySign(MIN_POWER, power);
            }
            note = "home (straight ahead)";
        } else {
            onTarget = false;
            note = "idle";
        }

        // Battery compensation: same turret behavior on a full or tired battery
        if (VOLTAGE_COMP) power *= voltScale;

        // Wire limits: never push past ±TRAVEL_DEG from starting angle
        if (encoderOn()) {
            double fromStart = angleDeg - startAngleDeg;
            if (fromStart >= TRAVEL_DEG && power > 0) { power = 0; note = "at LEFT limit"; }
            if (fromStart <= -TRAVEL_DEG && power < 0) { power = 0; note = "at RIGHT limit"; }
        }

        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
        lastPower = started ? power : 0.0;
        if (started) {
            double a = power * SERVO_DIR;
            servoA.setPower(a);
            servoB.setPower(a * SERVO_B_DIR);
        }
    }

    public void stop() {
        servoA.setPower(0);
        servoB.setPower(0);
    }

    /**
     * Pick the reachable version of {@code deg} (deg + 360k) closest to where the turret is now.
     * If the short way is just past the wire limit (<= SEAM_HOLD_DEG), hold at the limit
     * instead of spinning the long way around.
     */
    private double nearestReachable(double deg) {
        double lo = startAngleDeg - TRAVEL_DEG;
        double hi = startAngleDeg + TRAVEL_DEG;

        double best = Double.NaN;        // closest candidate inside the wire limits
        double shortest = Double.NaN;    // closest candidate ignoring the wire limits
        for (int k = -3; k <= 3; k++) {
            double c = deg + 360.0 * k;
            if (Double.isNaN(shortest) || Math.abs(c - angleDeg) < Math.abs(shortest - angleDeg)) {
                shortest = c;
            }
            if (c < lo || c > hi) continue;
            if (Double.isNaN(best) || Math.abs(c - angleDeg) < Math.abs(best - angleDeg)) best = c;
        }

        holdingAtLimit = false;
        if (!Double.isNaN(shortest) && (shortest > hi || shortest < lo)) {
            double over = (shortest > hi) ? shortest - hi : lo - shortest;
            if (over <= SEAM_HOLD_DEG) {
                holdingAtLimit = true;
                return Math.max(lo, Math.min(hi, shortest));   // wait at the limit
            }
        }

        if (Double.isNaN(best)) best = Math.max(lo, Math.min(hi, deg));
        return best;
    }

    /** True when tracking and within tolerance of the target (and not stuck at the wire limit). */
    public boolean isOnTarget() { return mode == Mode.ODOMETRY_AIM && onTarget && !holdingAtLimit; }
    public double aimErrorDeg() { return lastError; }
    public double targetRateDps() { return targetRate; }
    public double angleDeg() { return angleDeg; }
    public double angleFromStartDeg() { return angleDeg - startAngleDeg; }
    public double targetAngleDeg() { return targetTurretDeg; }
    public int encoderTicks() { return ticks; }
    /** Kept so old OpModes compile; a quad encoder has no voltage, so this returns raw ticks. */
    public double encoderVolts() { return ticks; }
    public boolean homeSet() { return false; }
    public double power() { return lastPower; }
    public String note() { return note; }
}
