package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.List;

/*
 * SHOOTER STEP TEST: measures YOUR robot's KS and KV.  TAKE THE BALLS OUT FIRST!
 *
 *   B             : shooter ON / OFF
 *   D-pad Up/Down : power +0.1 / -0.1   (starts at 0.2)
 *   A             : SAVE this point (best after it says STEADY, about 3 seconds)
 *   X             : clear all saved points
 *
 * Do: B -> wait ~3 s (STEADY) -> A -> D-pad Up -> wait ~3 s -> A ... up to 0.9.
 * It fits a straight line through your points:  KS = where the line starts,  KV = how steep it is.
 * Copy the "COPY INTO MainTeleop" line into MainTeleop.
 * Power is multiplied by 12 / battery, so the numbers are "at 12 V" (same as MainTeleop).
 */
@TeleOp(name = "Shooter Step Test (find KS KV)", group = "Tuning")
public class ShooterStepTest extends OpMode {

    public static double START_POWER = 0.2;
    public static double POWER_STEP = 0.1;
    public static double TICKS_PER_REV = 28.0;
    public static double FILTER = 0.75;
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double STEADY_RPM_PER_SEC = 60.0;   // changed less than this in 1 second (or 2%) = STEADY
    public static double SETTLE_TIME_SEC = 2.0;       // always wait this long after changing power

    private List<LynxModule> hubs;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo lock;
    private VoltageSensor battery;

    private boolean running = false;
    private double power = START_POWER;
    private boolean lastA, lastB, lastX, lastUp, lastDown;

    private double filteredRpm = 0.0;
    private double windowStartTime = 0.0, windowStartRpm = 0.0, lastChangePerSec = 9999.0;
    private double powerChangeTime = 0.0;
    private double batteryVolts = 12.0, lastVoltRead = -1.0;

    private static final int MAX_POINTS = 30;
    private final double[] savedRpm = new double[MAX_POINTS];
    private final double[] savedPower = new double[MAX_POINTS];
    private int count = 0;
    private String saveMsg = "";

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        shooterLeft  = hardwareMap.get(DcMotorEx.class, "shooter_left");
        shooterRight = hardwareMap.get(DcMotorEx.class, "Shooter_right");
        lock = hardwareMap.get(Servo.class, MainTeleop.LOCK_SERVO_NAME);
        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (RuntimeException e) {
            battery = null;
        }

        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        lock.setPosition(MainTeleop.LOCK_POS_LOCKED);   // keep balls away from the wheel
    }

    @Override
    public void init_loop() {
        telemetry.addLine("SHOOTER STEP TEST - TAKE THE BALLS OUT");
        telemetry.addLine("B = on/off | D-pad Up/Down = power | A = save point | X = clear");
        telemetry.update();
    }

    @Override
    public void start() {
        lastA = gamepad1.a; lastB = gamepad1.b; lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        windowStartTime = getRuntime();
        powerChangeTime = getRuntime();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = getRuntime();

        if (battery != null && (lastVoltRead < 0 || now - lastVoltRead > 0.25)) {
            double v = battery.getVoltage();
            if (v > 8.0 && v < 15.0) batteryVolts += 0.5 * (v - batteryVolts);
            lastVoltRead = now;
        }

        // ---- measure (per motor RPM, same as MainTeleop) ----
        double leftRpm  = Math.abs(shooterLeft.getVelocity())  / TICKS_PER_REV * 60.0;
        double rightRpm = Math.abs(shooterRight.getVelocity()) / TICKS_PER_REV * 60.0;
        filteredRpm += FILTER * (Math.max(leftRpm, rightRpm) - filteredRpm);

        // How much did the speed change over the last full second?
        if (now - windowStartTime >= 1.0) {
            lastChangePerSec = Math.abs(filteredRpm - windowStartRpm) / (now - windowStartTime);
            windowStartTime = now;
            windowStartRpm = filteredRpm;
        }
        double waited = now - powerChangeTime;
        boolean steady = running && filteredRpm > 50
                && waited > SETTLE_TIME_SEC
                && lastChangePerSec < Math.max(STEADY_RPM_PER_SEC, 0.02 * filteredRpm);

        // ---- buttons ----
        if (gamepad1.b && !lastB) { running = !running; powerChangeTime = now; }
        if (gamepad1.dpad_up && !lastUp) { power = Math.min(1.0, power + POWER_STEP); powerChangeTime = now; }
        if (gamepad1.dpad_down && !lastDown) { power = Math.max(0.0, power - POWER_STEP); powerChangeTime = now; }
        if (gamepad1.x && !lastX) { count = 0; saveMsg = "cleared"; }
        if (gamepad1.a && !lastA) {
            if (!running) saveMsg = "turn the shooter ON first (B)";
            else if (count >= MAX_POINTS) saveMsg = "full - press X to clear";
            else {
                savedPower[count] = power;
                savedRpm[count] = filteredRpm;
                count++;
                saveMsg = String.format("saved #%d: power %.2f -> %.0f RPM%s",
                        count, power, filteredRpm, steady ? "" : "  (was NOT steady yet)");
            }
        }
        lastA = gamepad1.a; lastB = gamepad1.b; lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;

        // ---- hold one power (compensated to 12 V) ----
        double voltScale = NOMINAL_VOLTAGE / Math.max(10.0, batteryVolts);
        double sent = running ? Math.max(0.0, Math.min(1.0, power * voltScale)) : 0.0;
        shooterLeft.setPower(sent);
        shooterRight.setPower(sent);

        // ---- straight line through saved points: power = KS + KV x rpm ----
        double ks = Double.NaN, kv = Double.NaN;
        if (count >= 2) {
            double meanX = 0, meanY = 0;
            for (int i = 0; i < count; i++) { meanX += savedRpm[i]; meanY += savedPower[i]; }
            meanX /= count;
            meanY /= count;
            double sxy = 0, sxx = 0;
            for (int i = 0; i < count; i++) {
                double dx = savedRpm[i] - meanX;
                sxy += dx * (savedPower[i] - meanY);
                sxx += dx * dx;
            }
            if (sxx > 1e-6) {
                kv = sxy / sxx;
                ks = meanY - kv * meanX;
            }
        }

        // ---- telemetry ----
        telemetry.addLine(running ? "RUNNING (B = stop)" : "STOPPED (B = start)");
        telemetry.addData("Power (D-pad Up/Down)", "%.2f  (sent %.3f at %.1f V)", power, sent, batteryVolts);
        telemetry.addData("Speed per motor", "%.0f RPM  (L %.0f / R %.0f)", filteredRpm, leftRpm, rightRpm);
        telemetry.addData("Status", !running ? "-"
                : (steady ? "STEADY -> press A to save"
                : String.format("settling... (%.1f s, changed %.0f RPM in last second)", waited, lastChangePerSec)));
        telemetry.addData("Points saved", "%d  %s", count, saveMsg);
        for (int i = 0; i < count; i++) {
            telemetry.addData("  #" + (i + 1), "power %.2f -> %.0f RPM", savedPower[i], savedRpm[i]);
        }
        if (count >= 2 && !Double.isNaN(kv)) {
            telemetry.addLine("");
            telemetry.addLine("COPY INTO MainTeleop:");
            telemetry.addLine(String.format("SHOOTER_KS = %.4f;  SHOOTER_KV = %.7f;", ks, kv));
            if (ks < 0) telemetry.addLine("(KS came out below 0 -> use 0.0 and save more points)");
        } else {
            telemetry.addLine("Save at least 2 points (best: 0.2 up to 0.9)");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        shooterLeft.setPower(0);
        shooterRight.setPower(0);
        lock.setPosition(MainTeleop.LOCK_POS_LOCKED);
    }
}
