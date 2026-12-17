package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/*
 * MAIN TeleOp: Control Hub IMU drive (UNCHANGED) + Pinpoint Limelight-free tracking
 * + Pollen shooting with RPM AND HOOD ANGLE from PollenRpmTable (by distance)
 * + Shooter speed control: KS + KV feedforward + KP + small KI auto-correct, 12 V battery compensation.
 *     Run the shooter ~5 s without shooting, then copy "LEARNED KV" from telemetry into SHOOTER_KV.
 * + SMOOTH rapid fire: intake + transfer run nonstop while LT is held.
 *   Ball spacing comes from SHOOT_TRANSFER_POWER (lower = bigger gap between balls).
 * + shooter LOCK servo ("lock"): opens only while shooting (LEFT trigger)
 * + "AIM READY" rumble when turret is on target AND shooter RPM is ready.
 *
 * BEFORE PRESSING START (in INIT):
 *   Put the robot in the START CORNER and keep it still.
 *   D-pad Left / Right    : Select RED / BLUE alliance
 *   Wait until telemetry says "Start pose: SET"
 *   Point the turret STRAIGHT AHEAD (that becomes turret 0 deg at START)
 *
 * GAMEPAD 1:
 *   Left stick            : drive (field relative)
 *   Right stick X         : turn
 *   Right stick press     : switch robot relative / field relative
 *   Left stick press      : slow mode on/off
 *   X                     : reset Control Hub IMU drive heading
 *   Left trigger  (hold)  : SHOOT - lock OPENS now, intake + transfer start after SHOOT_FEED_DELAY_SEC
 *   Right trigger (hold)  : intake forward only (lock stays closed)
 *   Right bumper  (hold)  : intake + transfer forward (lock stays closed)
 *   Left bumper   (hold)  : intake + transfer REVERSE (lock stays closed)
 *   D-pad Up              : shooter ON/OFF toggle (RPM + hood from PollenRpmTable by distance)
 *   Y                     : flip active HIVE CELL (Audience <-> Scoring when HIVE tips)
 *   B                     : turret tracking on/off (starts OFF for safety while testing)
 *   Back                  : robot is in START CORNER -> reset Pinpoint pose to start pose
 *
 * GAMEPAD 2:
 *   Y                     : TEST ON/OFF - each shooter motor to TEST_MOTOR_RPM (5000)
 *
 * TUNE_MODE ONLY:
 *   gamepad1 D-pad Right / Left : +50 / -50 RPM trim
 *   gamepad1 D-pad Down         : turret is directly under the raised cell -> save it as that cell's position
 *   gamepad2 D-pad Up / Down    : +1 / -1 deg hood trim
 */
@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleop extends OpMode {

    public static double DRIVE_ANGLE_OFFSET_DEG = 0;

    public static double MAX_SPEED = 1.0;        // lower this for outreach events
    public static double SLOW_MODE_SCALE = 0.4;  // drive speed while slow mode is on

    // ---------- shooter control ----------
    // The RPM TABLE decides the target speed. This control just gets the wheel to that speed and holds it.
    public static double SHOOTER_MAX_RPM = 7000.0;
    public static double SHOOTER_DEFAULT_RPM = 6000.0;  // TOTAL RPM used only when there is no distance at all
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    public static double SHOOTER_SPINUP_RPM = 600.0;  // per motor: farther than this BELOW target -> FULL power (fast spin-up)
    public static double SHOOTER_KS = 0.04;          // power where the wheel just starts turning
    public static double SHOOTER_KV = 0.000150;      // power per motor RPM (normal ~6000 RPM motor)
    public static double SHOOTER_KP = 0.0008;        // pushes harder the farther it is from target
    public static double SHOOTER_KI = 0.0010;        // keeps pushing until it is EXACTLY at the table RPM
    public static double SHOOTER_I_MAX = 400.0;      // limit: KI x this = 0.40 max extra power
    public static double SHOOTER_FILTER = 0.75;
    public static double SHOOTER_FEED_BOOST = 0.0;
    public static double NOMINAL_VOLTAGE = 12.0;

    // ---------- rapid fire ----------
    // >>> BALL SPACING: transfer power while shooting. Lower = bigger gap between balls. <<<
    // Ball 3 hits ball 2 -> lower by 0.05. No collisions + want faster -> raise by 0.05.
    public static double SHOOT_TRANSFER_POWER = 0.75;

    // ---------- shot counter (telemetry only) ----------
    public static double SHOT_DETECT_DROP_RPM = 200.0;  // TOTAL RPM dip that counts as a shot
    public static double SHOT_LOCKOUT_SEC = 0.08;       // ignore the rest of the same dip

    // ---------- OPTIONAL pause-based spacing (OFF = completely smooth feed) ----------
    public static boolean SHOT_SPACING = false;         // true = pause after each shot (can jitter)
    public static double SHOT_SPACING_SEC = 0.10;
    public static boolean FEED_GATE = false;            // true = wait for RPM after each shot (can jitter)
    public static double GATE_GO_RPM = 150.0;
    public static double GATE_MAX_WAIT_SEC = 0.35;

    // ---------- LT ramp ----------
    public static double FEED_RAMP_RPM_PER_STEP = 0.0;
    public static double FEED_RAMP_STEP_SEC     = 0.5;
    public static double FEED_RAMP_MAX_RPM      = 800.0;

    // ---------- SHOOTER LOCK SERVO ("lock") ----------
    public static String LOCK_SERVO_NAME = "lock";
    public static double LOCK_POS_LOCKED   = 0.5;
    public static double LOCK_POS_UNLOCKED = 0.05;
    public static double SHOOT_FEED_DELAY_SEC = 0.3;

    // ---------- TEST: gamepad2 Y = each shooter motor to this RPM ----------
    public static double TEST_MOTOR_RPM = 5000.0;

    // ---------- "AIM READY" signal ----------
    public static double READY_RPM_BAND = 120.0;      // TOTAL RPM (about 2%) to count as ready
    public static int READY_RUMBLE_MS = 150;

    // ---------- ADJUSTABLE HOOD (1 servo named "hood") ----------
    public static boolean ADJUSTABLE_HOOD = true;
    public static double HOOD_MIN_ANGLE_DEG = 0.0;
    public static double HOOD_MAX_ANGLE_DEG = 30.0;
    public static double HOOD_POS_AT_MIN_ANGLE = 0.208;
    public static double HOOD_POS_AT_MAX_ANGLE = 0.08;
    public static double HOOD_DEFAULT_ANGLE_DEG = 0.0;
    public static double HOOD_FIXED_POSITION = 0.208;
    public static double HOOD_FEED_PUSH      = 0.0;

    public static double INTAKE_POWER = 1.0;
    public static double PASSTHROUGH_POWER = 1.0;
    public static double TRIGGER_DEADZONE = 0.1;

    public static boolean TUNE_MODE = true;
    public static boolean START_WITH_TRACKING_ON = false;

    public static PinpointFieldTracker.Alliance DEFAULT_ALLIANCE = PinpointFieldTracker.Alliance.BLUE;

    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;
    IMU imu;

    DcMotor intake;
    DcMotor passthrough;
    DcMotorEx shooterLeft;
    DcMotorEx shooterRight;
    Servo hood;
    Servo lock;
    VoltageSensor batterySensor;
    List<LynxModule> allHubs;

    PinpointFieldTracker tracker;
    Turret turret;
    PinpointFieldTracker.Alliance alliance;

    boolean shooterOn = false, lastDpadUp = false;
    boolean lastY = false;
    boolean tracking = false, lastB = false;
    boolean lastBack = false;
    boolean lastDpadRight = false, lastDpadLeft = false;
    boolean lastDpadDown = false;
    boolean lastG2Up = false, lastG2Down = false;
    boolean testMaxMode = false, lastG2Y = false;
    boolean lastShootTrigger = false;
    double shootPressTime = 0.0;
    boolean wasAimReady = false;
    String cellSaveMsg = "";
    String rpmSource = "-";
    double lastGoodDistIn = Double.NaN;
    double encoderBadTime = 0.0;
    boolean encoderBad = false;

    // shot detection / spacing
    double shotPeakRpm = 0.0;
    double dipStartRpm = 0.0;
    double lastShotTime = -10.0;
    double lastDipRpm = 0.0;
    int shotCount = 0;
    boolean feedLatched = false;
    String feedState = "-";

    double filteredRpm = 0;          // per motor
    double shooterIntegral = 0;      // KI auto-correct memory
    double lastLoopTime = 0;
    double shooterPower = 0;
    double hoodTarget = HOOD_FIXED_POSITION;
    double hoodAngleDeg = HOOD_DEFAULT_ANGLE_DEG;
    boolean slowMode = false, lastLeftStickBtn = false;
    boolean robotRelative = false, lastRightStickBtn = false;

    double totalTargetRpm = SHOOTER_DEFAULT_RPM;
    double burstTotalRpm = SHOOTER_DEFAULT_RPM;
    double burstHoodDeg = HOOD_DEFAULT_ANGLE_DEG;
    boolean wasShooting = false;
    double tuneRpmOffset = 0.0;
    double hoodTrimDeg = 0.0;
    double feedRampRpm = 0.0;
    double feedRampTimer = 0.0;

    double batteryVolts = 12.0;
    double lastVoltRead = -1.0;

    boolean startPoseApplied = false;

    double headingDeg = 0;
    double headingRad = 0;
    double loopMs = 0;

    private double hoodAngleToPosition(double deg) {
        double span = HOOD_MAX_ANGLE_DEG - HOOD_MIN_ANGLE_DEG;
        if (Math.abs(span) < 1e-6) return HOOD_POS_AT_MIN_ANGLE;
        double t = (deg - HOOD_MIN_ANGLE_DEG) / span;
        return HOOD_POS_AT_MIN_ANGLE + t * (HOOD_POS_AT_MAX_ANGLE - HOOD_POS_AT_MIN_ANGLE);
    }

    private double clampHoodAngle(double deg) {
        double lo = Math.min(HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);
        double hi = Math.max(HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);
        return Math.max(lo, Math.min(hi, deg));
    }

    @Override
    public void init() {
        // MANUAL bulk caching: ONE hardware read per loop (less lag)
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        telemetry.setMsTransmissionInterval(100);   // send telemetry less often = less lag

        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        intake       = hardwareMap.get(DcMotor.class,   "intake");
        passthrough  = hardwareMap.get(DcMotor.class,   "passthrought");
        shooterLeft  = hardwareMap.get(DcMotorEx.class, "shooter_left");
        shooterRight = hardwareMap.get(DcMotorEx.class, "Shooter_right");
        hood         = hardwareMap.get(Servo.class,     "hood");
        lock         = hardwareMap.get(Servo.class,     LOCK_SERVO_NAME);
        lock.setPosition(LOCK_POS_LOCKED);

        try {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
        } catch (RuntimeException e) {
            batterySensor = null;
        }

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Turret quad encoder is on the intake's encoder port: never STOP_AND_RESET intake.
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        passthrough.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);
        passthrough.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        alliance = DEFAULT_ALLIANCE;
        tracker = new PinpointFieldTracker(hardwareMap);
        turret = new Turret(hardwareMap);
        tracker.init(alliance);
        turret.init();
        startPoseApplied = false;
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : allHubs) hub.clearBulkCache();

        PinpointFieldTracker.Alliance chosen = alliance;
        if (gamepad1.dpad_left) chosen = PinpointFieldTracker.Alliance.RED;
        else if (gamepad1.dpad_right) chosen = PinpointFieldTracker.Alliance.BLUE;
        if (chosen != alliance) {
            alliance = chosen;
            tracker.setAlliance(alliance);
            startPoseApplied = false;
        }

        tracker.update();
        turret.update();

        if (!startPoseApplied && tracker.isReady()) {
            tracker.applyStartPose();
            startPoseApplied = true;
        }

        telemetry.addData("Alliance (D-pad L=RED / R=BLUE)", alliance);
        telemetry.addData("Starting CELL", tracker.getActiveCellName());
        telemetry.addData("Pinpoint status", tracker.status());
        telemetry.addData("Start pose", startPoseApplied ? "SET" : "WAITING for Pinpoint READY - don't press START yet");
        telemetry.addData("Pinpoint pose", "X=%.1f Y=%.1f H=%.1f°",
                tracker.getXIn(), tracker.getYIn(), tracker.getHeadingDeg());
        telemetry.addData("Turret encoder ticks", turret.encoderTicks());
        telemetry.addData("Turret angle (hand-turn 90° should read 90)", "%.1f°", turret.angleDeg());
        telemetry.addData("Turret note", turret.note());
    }

    @Override
    public void start() {
        imu.resetYaw();
        turret.start();
        tracking = START_WITH_TRACKING_ON;
        shooterOn = false;
        testMaxMode = false;
        feedRampRpm = 0.0;
        feedRampTimer = 0.0;
        wasShooting = false;
        wasAimReady = false;
        hoodTrimDeg = 0.0;
        tuneRpmOffset = 0.0;
        shotCount = 0;
        lastShotTime = -10.0;
        lock.setPosition(LOCK_POS_LOCKED);

        if (tracker.isReady()) {
            tracker.applyStartPose();
            startPoseApplied = true;
        }

        lastDpadUp = gamepad1.dpad_up;
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadDown = gamepad1.dpad_down;
        lastG2Up = gamepad2.dpad_up;
        lastG2Down = gamepad2.dpad_down;
        lastG2Y = gamepad2.y;
        lastShootTrigger = gamepad1.left_trigger > TRIGGER_DEADZONE;
        shootPressTime = getRuntime();

        hoodAngleDeg = HOOD_DEFAULT_ANGLE_DEG;
        hoodTarget = ADJUSTABLE_HOOD ? hoodAngleToPosition(hoodAngleDeg) : HOOD_FIXED_POSITION;
        hoodTarget = Math.max(0.0, Math.min(1.0, hoodTarget));
        hood.setPosition(hoodTarget);

        lastLoopTime = getRuntime();
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) hub.clearBulkCache();   // fresh hardware data this loop

        // ---------- timing ----------
        double now = getRuntime();
        double rawDt = now - lastLoopTime;
        double dt = Math.max(0.0, Math.min(0.1, rawDt));
        lastLoopTime = now;
        loopMs = rawDt * 1000.0;

        // ---------- battery voltage (a few times per second is plenty) ----------
        if (batterySensor != null && (lastVoltRead < 0 || now - lastVoltRead > 0.25)) {
            double v = batterySensor.getVoltage();
            if (v > 8.0 && v < 15.0) batteryVolts += 0.5 * (v - batteryVolts);
            lastVoltRead = now;
        }

        // ---------- Control Hub IMU + drive (UNCHANGED) ----------
        if (gamepad1.x) { imu.resetYaw(); }
        headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        headingRad = Math.toRadians(headingDeg);

        if (gamepad1.left_stick_button && !lastLeftStickBtn) slowMode = !slowMode;
        lastLeftStickBtn = gamepad1.left_stick_button;
        if (gamepad1.right_stick_button && !lastRightStickBtn) robotRelative = !robotRelative;
        lastRightStickBtn = gamepad1.right_stick_button;

        double forward = -gamepad1.left_stick_y;
        double right   = -gamepad1.left_stick_x;
        double rotate  = -gamepad1.right_stick_x;
        double speed   = slowMode ? MAX_SPEED * SLOW_MODE_SCALE : MAX_SPEED;

        if (robotRelative) {
            drive(forward, right, rotate, speed);
        } else {
            driveFieldRelative(forward, right, rotate, speed);
        }

        // ---------- Pinpoint update + CELL flip (Y) + pose reset (Back) ----------
        tracker.update();
        if (gamepad1.y && !lastY) tracker.toggleCell();
        lastY = gamepad1.y;

        if (gamepad1.back && !lastBack) {
            tracker.applyStartPose();
            startPoseApplied = true;
        }
        lastBack = gamepad1.back;

        // ---------- TUNE_MODE only ----------
        if (TUNE_MODE) {
            if (gamepad1.dpad_right && !lastDpadRight) tuneRpmOffset += 50.0;
            if (gamepad1.dpad_left && !lastDpadLeft) tuneRpmOffset -= 50.0;
            if (gamepad1.dpad_down && !lastDpadDown && tracker.isReady() && startPoseApplied) {
                cellSaveMsg = tracker.setActiveCellToTurretPosition();
            }
            if (gamepad2.dpad_up && !lastG2Up) hoodTrimDeg += 1.0;
            if (gamepad2.dpad_down && !lastG2Down) hoodTrimDeg -= 1.0;
        }
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadDown = gamepad1.dpad_down;
        lastG2Up = gamepad2.dpad_up;
        lastG2Down = gamepad2.dpad_down;

        // ---------- buttons ----------
        boolean shootHeld      = gamepad1.left_trigger  > TRIGGER_DEADZONE;   // LT = shoot
        boolean intakeOnlyHeld = gamepad1.right_trigger > TRIGGER_DEADZONE;   // RT = intake only
        boolean reverseBoth    = gamepad1.left_bumper;                        // LB = reverse

        if (shootHeld && !lastShootTrigger) shootPressTime = now;
        lastShootTrigger = shootHeld;
        boolean feedDelayDone = shootHeld && (now - shootPressTime >= SHOOT_FEED_DELAY_SEC);
        boolean lockOpen      = !reverseBoth && shootHeld;

        // ---------- shooter on/off (D-pad Up) + TEST (gamepad2 Y) ----------
        if (gamepad1.dpad_up && !lastDpadUp) shooterOn = !shooterOn;
        lastDpadUp = gamepad1.dpad_up;

        if (gamepad2.y && !lastG2Y) {
            testMaxMode = !testMaxMode;
            shooterOn = testMaxMode;
        }
        lastG2Y = gamepad2.y;

        boolean shooting = shooterOn && lockOpen && feedDelayDone;
        boolean rampActive = shooting;

        // ---------- measure shooter speed (per motor RPM) ----------
        double leftRpmNow  = Math.abs(shooterLeft.getVelocity())  / SHOOTER_TICKS_PER_REV * 60.0;
        double rightRpmNow = Math.abs(shooterRight.getVelocity()) / SHOOTER_TICKS_PER_REV * 60.0;
        double measuredRpm = Math.max(leftRpmNow, rightRpmNow);
        filteredRpm += SHOOTER_FILTER * (measuredRpm - filteredRpm);
        double totalRpmNow = filteredRpm * 2.0;

        // ---------- target RPM + HOOD from table ----------
        boolean poseGood = tracker.isReady() && startPoseApplied;

        // Keep using the LAST GOOD distance if the Pinpoint drops out (instead of a fixed default)
        double liveDist = tracker.getDistanceToCellIn();
        if (poseGood && !Double.isNaN(liveDist)) lastGoodDistIn = liveDist;
        double distIn = lastGoodDistIn;

        double tableTotalRpm = SHOOTER_DEFAULT_RPM;
        double tableHoodDeg = HOOD_DEFAULT_ANGLE_DEG;
        if (Double.isNaN(distIn)) {
            rpmSource = !startPoseApplied
                    ? "DEFAULT - start pose NOT SET (robot in corner, press BACK)"
                    : "DEFAULT - Pinpoint: " + tracker.status();
        } else {
            double tableRpm = PollenRpmTable.totalRpmFor(distIn);
            double tableHood = PollenRpmTable.hoodDegFor(distIn);
            if (!Double.isNaN(tableRpm)) tableTotalRpm = tableRpm;
            if (!Double.isNaN(tableHood)) tableHoodDeg = tableHood;
            rpmSource = String.format("%s @ %.0f in -> %.0f RPM, hood %.0f°",
                    poseGood ? "TABLE" : "TABLE (last good dist, Pinpoint: " + tracker.status() + ")",
                    distIn, tableTotalRpm, tableHoodDeg);
        }
        tableTotalRpm = Math.max(0.0, Math.min(11500.0, tableTotalRpm + tuneRpmOffset));
        tableHoodDeg = clampHoodAngle(tableHoodDeg + hoodTrimDeg);

        // Burst lock + reset shot counter when a new burst starts
        if (shooting && !wasShooting) {
            burstTotalRpm = tableTotalRpm;
            burstHoodDeg = tableHoodDeg;
            shotCount = 0;
            lastShotTime = -10.0;
            lastDipRpm = 0.0;
            shotPeakRpm = totalRpmNow;
            feedLatched = false;
        }
        wasShooting = shooting;
        double baseTotalRpm = shooting ? burstTotalRpm : tableTotalRpm;
        hoodAngleDeg = shooting ? burstHoodDeg : tableHoodDeg;

        // ---------- LT ramp ----------
        if (rampActive) {
            feedRampTimer += dt;
            while (feedRampTimer >= FEED_RAMP_STEP_SEC) {
                feedRampTimer -= FEED_RAMP_STEP_SEC;
                feedRampRpm += FEED_RAMP_RPM_PER_STEP;
            }
            feedRampRpm = Math.min(feedRampRpm, FEED_RAMP_MAX_RPM);
        } else {
            feedRampRpm = 0.0;
            feedRampTimer = 0.0;
        }
        totalTargetRpm = Math.min(11500.0, baseTotalRpm + feedRampRpm);
        if (testMaxMode) totalTargetRpm = 2.0 * TEST_MOTOR_RPM;

        // ---------- shooter power: KS + KV x target + KP x error + KI auto-correct, x 12/battery ----------
        double voltScale = NOMINAL_VOLTAGE / Math.max(10.0, batteryVolts);
        double targetRpm = totalTargetRpm / 2.0;     // per motor

        // Encoder safety: lots of power but the wheel "reads" stopped for 1 s -> encoders not read.
        if (!shooterOn) {
            encoderBad = false;
            encoderBadTime = 0.0;
        } else if (shooterPower > 0.5 && filteredRpm < 300.0) {
            encoderBadTime += dt;
            if (encoderBadTime > 1.0) encoderBad = true;
        } else {
            encoderBadTime = 0.0;
        }

        double rpmError = targetRpm - filteredRpm;
        boolean spinningUp = false;
        if (shooterOn && targetRpm > 10.0) {
            if (!encoderBad && !shooting && rpmError > SHOOTER_SPINUP_RPM) {
                // Far below the table RPM (just turned on, or table asked for more): FULL power
                spinningUp = true;
                shooterPower = 1.0;
            } else {
                double ff = SHOOTER_KS + SHOOTER_KV * targetRpm;
                double p = encoderBad ? 0.0 : SHOOTER_KP * rpmError;

                // KI: keeps adding power until the wheel is AT the table RPM (frozen while shooting, no windup)
                if (!encoderBad && !shooting) {
                    double raw = (ff + p + SHOOTER_KI * shooterIntegral) * voltScale;
                    boolean maxedOut = (raw >= 1.0 && rpmError > 0) || (raw <= 0.0 && rpmError < 0);
                    if (!maxedOut) {
                        shooterIntegral = Math.max(-SHOOTER_I_MAX,
                                Math.min(SHOOTER_I_MAX, shooterIntegral + rpmError * dt));
                    }
                }
                double u = ff + p + (encoderBad ? 0.0 : SHOOTER_KI * shooterIntegral);
                if (shooting) u += SHOOTER_FEED_BOOST;
                shooterPower = Math.max(0.0, Math.min(1.0, u * voltScale));   // never reverse a flywheel
            }
        } else {
            shooterPower = 0;
        }
        shooterLeft.setPower(shooterPower);
        shooterRight.setPower(shooterPower);

        // ---------- SHOT COUNTER (each ball makes the RPM dip) ----------
        boolean pauseSpacingOn = SHOT_SPACING || FEED_GATE;
        if (shooting) {
            if (now - lastShotTime < SHOT_LOCKOUT_SEC) {
                lastDipRpm = Math.max(lastDipRpm, dipStartRpm - totalRpmNow);
                shotPeakRpm = totalRpmNow;
            } else {
                shotPeakRpm = Math.max(shotPeakRpm, totalRpmNow);
                if (shotPeakRpm - totalRpmNow > SHOT_DETECT_DROP_RPM) {
                    shotCount++;
                    lastShotTime = now;
                    dipStartRpm = shotPeakRpm;
                    lastDipRpm = shotPeakRpm - totalRpmNow;
                    shotPeakRpm = totalRpmNow;
                    if (pauseSpacingOn) feedLatched = false;   // only pauses if spacing/gate turned on
                }
            }
        } else {
            shotPeakRpm = totalRpmNow;
        }

        // ---------- FEED: smooth by default ----------
        boolean spacingWait = false;
        boolean rpmWait = false;
        boolean feedNow;
        if (!pauseSpacingOn) {
            // SMOOTH: nothing stops the motors while LT is held
            feedNow = feedDelayDone;
        } else {
            double rpmDeficit = totalTargetRpm - totalRpmNow;
            double feedStartTime = shootPressTime + SHOOT_FEED_DELAY_SEC;
            double waitFrom = Math.max(lastShotTime, feedStartTime);
            if (!shooting) {
                feedLatched = false;
            } else if (!feedLatched) {
                spacingWait = SHOT_SPACING && (now - lastShotTime) < SHOT_SPACING_SEC;
                rpmWait = FEED_GATE && !testMaxMode
                        && rpmDeficit > GATE_GO_RPM
                        && (now - waitFrom) < GATE_MAX_WAIT_SEC;
                if (!spacingWait && !rpmWait) feedLatched = true;
            }
            feedNow = feedDelayDone && (!shooting || feedLatched);
        }

        if (!shootHeld) feedState = "-";
        else if (!feedDelayDone) feedState = "waiting (delay)";
        else if (spacingWait) feedState = "PAUSE - spacing";
        else if (rpmWait) feedState = "PAUSE - RPM recovering";
        else feedState = "FEEDING";

        // ---------- intake / transfer / lock ----------
        boolean intakeForward   = !reverseBoth && (feedNow || intakeOnlyHeld || gamepad1.right_bumper);
        boolean transferForward = !reverseBoth && (feedNow || gamepad1.right_bumper);

        if (reverseBoth)         intake.setPower(-INTAKE_POWER);
        else if (intakeForward)  intake.setPower(INTAKE_POWER);
        else                     intake.setPower(0);

        if (reverseBoth)           passthrough.setPower(-PASSTHROUGH_POWER);
        else if (transferForward)  passthrough.setPower(shooting ? SHOOT_TRANSFER_POWER : PASSTHROUGH_POWER);
        else                       passthrough.setPower(0);

        lock.setPosition(lockOpen ? LOCK_POS_UNLOCKED : LOCK_POS_LOCKED);

        // ---------- hood ----------
        double hoodBase = ADJUSTABLE_HOOD ? hoodAngleToPosition(hoodAngleDeg) : HOOD_FIXED_POSITION;
        hoodTarget = hoodBase + (shooting ? HOOD_FEED_PUSH : 0.0);
        hoodTarget = Math.max(0.0, Math.min(1.0, hoodTarget));
        hood.setPosition(hoodTarget);

        // ---------- turret: B toggles tracking ----------
        if (gamepad1.b && !lastB) tracking = !tracking;
        lastB = gamepad1.b;

        if (tracking && poseGood) {
            turret.aimToAngle(tracker.getTargetTurretAngleDeg());
        } else {
            turret.home();
        }
        turret.setBatteryVoltage(batteryVolts);
        turret.update();

        // ---------- AIM READY ----------
        boolean rpmReady = shooterOn && Math.abs(tableTotalRpm - totalRpmNow) <= READY_RPM_BAND;
        boolean aimReady = tracking && poseGood && turret.isOnTarget() && rpmReady;
        if (aimReady && !wasAimReady && READY_RUMBLE_MS > 0) gamepad1.rumble(READY_RUMBLE_MS);
        wasAimReady = aimReady;

        // ---------- telemetry ----------
        telemetry.addData("RPM SOURCE", "%s | trim %+.0f", rpmSource, tuneRpmOffset);
        if (encoderBad) {
            telemetry.addLine("!! SHOOTER ENCODERS READ 0 - check shooter encoder cables. Running WITHOUT feedback !!");
        }
        // Your robot's REAL KV, learned by KI. Copy it when the RPM is steady.
        if (shooterOn && !shooting && targetRpm > 10.0 && Math.abs(rpmError) < 60.0) {
            telemetry.addData("LEARNED KV (copy into SHOOTER_KV)", "%.7f  (auto-correct %+.3f)",
                    SHOOTER_KV + SHOOTER_KI * shooterIntegral / targetRpm, SHOOTER_KI * shooterIntegral);
        }
        if (!startPoseApplied) {
            telemetry.addLine("!! START POSE NOT SET - put robot in start corner and press BACK !!");
        }
        if (testMaxMode) {
            telemetry.addData(">>> TEST MODE (gamepad2 Y to stop)", "target %.0f per motor | L %.0f  R %.0f | pow %.2f",
                    TEST_MOTOR_RPM, leftRpmNow, rightRpmNow, shooterPower);
        }
        telemetry.addData("AIM", aimReady ? ">>> AIM READY - SHOOT <<<"
                : String.format("aim err %.1f° | RPM %s", turret.aimErrorDeg(), rpmReady ? "ok" : "not ready"));
        telemetry.addData("Loop", "%.0f ms | Drive %s | IMU %.1f° | Batt %.1f V",
                loopMs, robotRelative ? "ROBOT" : "FIELD", headingDeg, batteryVolts);
        telemetry.addData("Pinpoint", "%s | X=%.1f Y=%.1f H=%.1f° | speed %.0f in/s",
                tracker.status(), tracker.getXIn(), tracker.getYIn(), tracker.getHeadingDeg(),
                tracker.getSpeedInPerSec());
        telemetry.addData("Pinpoint bad reads", tracker.getBadReads());
        telemetry.addData("CELL (Y flips)", "%s | Dist %.1f in | lead %.2f s",
                tracker.getActiveCellName(), distIn, tracker.getLeadTimeSec());
        telemetry.addData("Aim offset", "%s -> %.1f°", tracker.getAimZoneName(), tracker.getActiveShotOffsetDeg());
        if (!cellSaveMsg.isEmpty()) telemetry.addData("COPY INTO CODE", cellSaveMsg);
        telemetry.addData("Turret (B toggles)", "%s | cur %.1f° -> tgt %.1f° (pow %+.2f, ff %.0f°/s) [%s]",
                tracking ? "TRACK" : "HOME",
                turret.angleDeg(), turret.targetAngleDeg(), turret.power(), turret.targetRateDps(), turret.note());
        if (tracking && !poseGood) {
            telemetry.addData("TRACKING BLOCKED",
                    !startPoseApplied ? "start pose not set -> put robot in corner, press BACK"
                            : "Pinpoint: " + tracker.status());
        }
        telemetry.addData("Turret ticks", turret.encoderTicks());
        telemetry.addData("Shooter L / R RPM (raw, + or -)", "%.0f / %.0f",
                shooterLeft.getVelocity() / SHOOTER_TICKS_PER_REV * 60.0,
                shooterRight.getVelocity() / SHOOTER_TICKS_PER_REV * 60.0);
        String shooterState = !shooterOn ? "off" : (testMaxMode ? "TEST"
                : (shooting ? "FIRING" : (spinningUp ? "SPIN-UP (full power)" : (rpmReady ? "AT TABLE RPM" : "getting there"))));
        telemetry.addData("Shooter (D-pad Up)", "%s | REAL wheel RPM %.0f / target %.0f | pow %.2f",
                shooterState, filteredRpm, shooterOn ? totalTargetRpm / 2.0 : 0.0, shooterPower);
        telemetry.addData("Shooter TOTAL (table units = 2 x real)", "%.0f / %.0f",
                totalRpmNow, shooterOn ? totalTargetRpm : 0.0);
        telemetry.addData("SHOTS", "%d counted | last dip %.0f RPM | feed: %s | transfer %.2f",
                shotCount, lastDipRpm, feedState, SHOOT_TRANSFER_POWER);
        telemetry.addData("Lock (LT opens)", lockOpen ? "OPEN (%.2f)" : "LOCKED (%.2f)",
                lockOpen ? LOCK_POS_UNLOCKED : LOCK_POS_LOCKED);
        telemetry.addData("Hood", ADJUSTABLE_HOOD
                ? String.format("%.1f° (servo %.3f)%s", hoodAngleDeg, hoodTarget,
                hoodTrimDeg != 0 ? String.format(" trim %+.0f°", hoodTrimDeg) : "")
                : String.format("FIXED (servo %.3f)", hoodTarget));
        telemetry.addData("Intake (LT/RT/RB fwd, LB rev)", reverseBoth ? "REVERSE" : (intakeForward ? "FORWARD" : "off"));
        telemetry.addData("Transfer (LT/RB fwd, LB rev)", reverseBoth ? "REVERSE" : (transferForward ? "FORWARD" : "off"));
        if (TUNE_MODE) {
            telemetry.addData("WRITE DOWN", "{ %.1f, %.0f, %.1f, %.2f },",
                    distIn, baseTotalRpm, hoodAngleDeg, PollenRpmTable.flightTimeFor(distIn));
        }
    }

    @Override
    public void stop() {
        drive(0, 0, 0, 0);
        intake.setPower(0);
        passthrough.setPower(0);
        shooterLeft.setPower(0);
        shooterRight.setPower(0);
        lock.setPosition(LOCK_POS_LOCKED);
        turret.stop();
    }

    private void driveFieldRelative(double forward, double right, double rotate, double speed) {
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        theta = AngleUnit.normalizeRadians(theta + headingRad);

        drive(r * Math.sin(theta), r * Math.cos(theta), rotate, speed);
    }

    // Thanks to FTC16072 for sharing this code!!
    public void drive(double forward, double right, double rotate, double speed) {
        if (DRIVE_ANGLE_OFFSET_DEG != 0) {
            double a = Math.toRadians(DRIVE_ANGLE_OFFSET_DEG);
            double f = forward * Math.cos(a) + right * Math.sin(a);
            double r = right * Math.cos(a) - forward * Math.sin(a);
            forward = f;
            right = r;
        }

        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(speed * (frontLeftPower / maxPower));
        frontRightDrive.setPower(speed * (frontRightPower / maxPower));
        backLeftDrive.setPower(speed * (backLeftPower / maxPower));
        backRightDrive.setPower(speed * (backRightPower / maxPower));
    }
}
