package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 *
 * FIELD AXES (looking from the Audience wall toward the Scoring/Rear wall):
 *   Origin (0, 0) = center of the 144x144 in field (center of the HIVE frame)
 *   +X = RIGHT (toward Blue Alliance wall)   |  -X = LEFT (toward Red Alliance wall)
 *   +Y = AWAY from Audience (Scoring wall)   |  -Y = TOWARD Audience wall
 *   Heading: 0 deg = facing Blue (+X), +90 deg = facing Scoring (+Y),
 *            180 deg = facing Red (-X), -90 deg = facing Audience (-Y). (+ = CCW / LEFT)
 *
 * BLUE DRIVER VIEW (standing at the Blue wall): HIVE is seen from the SIDE,
 *   Audience CELL on the LEFT, Scoring CELL on the RIGHT, cells tip left/right.
 */
public class PinpointFieldTracker {

    public enum Alliance { RED, BLUE }

    // ---------- 1. PINPOINT SETTINGS ----------
    public static String PINPOINT_NAME = "pinpoint";

    // WIRING: forward-rolling pod (vertical wheel, RIGHT dot in CAD) -> Pinpoint X port
    //         strafe-rolling pod (sideways wheel, LEFT dot in CAD)  -> Pinpoint Y port
    // xOffset = sideways position of the X (forward) pod: + = LEFT of center, - = RIGHT
    // yOffset = forward position of the Y (strafe) pod:   + = FORWARD of center, - = BACK
    public static double FORWARD_POD_OFFSET_MM = -25.949;   // X pod is 25.949 mm RIGHT of center
    public static double STRAFE_POD_OFFSET_MM  = 90.267;    // Y pod is 90.267 mm FORWARD of center

    // Check: facing window, push forward -> X goes DOWN; push left -> Y goes DOWN.
    public static GoBildaPinpointDriver.EncoderDirection X_POD_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection Y_POD_DIR =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    /** A real robot can't move this far between two loops; a bigger jump means bad data / Pinpoint reset. */
    public static double MAX_JUMP_IN = 12.0;

    // ---------- 2. TURRET PIVOT OFFSET FROM ROBOT CENTER (inches) ----------
    // From CAD: turret center of rotation is 47.212 mm IN FRONT of robot center, on the centerline.
    public static double TURRET_OFFSET_FORWARD_IN = 1.859;   // + = turret is forward of center
    public static double TURRET_OFFSET_LEFT_IN    = 0.0;     // + = turret is left of center

    // ---------- 3. BIOBUZZ HIVE CELL CENTERS (inches from field center (0, 0)) ----------
    // Measure the floor point directly UNDER each cell while that cell is UP (active).
    //   X = 72 - (inches from camera/Blue wall)
    //   Y = 72 - (inches from right/Scoring wall)
    // (Or use D-pad Down in TUNE_MODE with the turret under the cell, and copy the telemetry line.)
    public static double RED_AUDIENCE_X  = -12.0;
    public static double RED_AUDIENCE_Y  = -14.0;
    public static double RED_SCORING_X   = -12.0;
    public static double RED_SCORING_Y   = +14.0;

    public static double BLUE_AUDIENCE_X = +10.2;
    public static double BLUE_AUDIENCE_Y = -12.6;
    public static double BLUE_SCORING_X  = +4.5;
    public static double BLUE_SCORING_Y  = +14.6;

    // ---------- 4. MATCH STARTING POSES (update to match where you place the robot) ----------
    // Start values assume robot center is 9 in from the walls it touches (18x18 robot).
    // RED: Tile A6 — back on Red wall, LEFT side on Scoring wall, facing Blue (+X)
    public static double RED_START_X_IN        = -63.0;
    public static double RED_START_Y_IN        = +63.0;
    public static double RED_START_HEADING_DEG = 0.0;

    // BLUE: Tile F6 — back on Blue wall (driver wall), RIGHT side on Scoring wall,
    //       facing Red (-X, straight across the field away from Blue drivers)
    public static double BLUE_START_X_IN        = +63.0;
    public static double BLUE_START_Y_IN        = +63.0;
    public static double BLUE_START_HEADING_DEG = 180.0;

    // ---------- 5. AIMING: WHOLE-FIELD OFFSET MAP ----------
    /**
     * Aim offset in degrees (+ aims more LEFT, - aims more RIGHT) for each part of the field.
     * Laid out exactly as you SEE the field from your driver (camera) wall:
     *   top row = FAR (window side), bottom row = NEAR (your side)
     *   left column = LEFT wall side, right column = RIGHT wall side
     * Each number is the offset at the CENTER of that square; the code blends smoothly between them.
     * EVERY ROW MUST HAVE 3 NUMBERS WITH COMMAS.
     */
    public static double[][] OFFSET_GRID_DEG = {
            //  LEFT    CENTER   RIGHT        (as seen from your driver wall)
            {   -2,   -7.0,    -0 },   // FAR    (window side)
            {   -7.0,   -7.0,    -0 },   // MIDDLE (beside the HIVE)
            {   0,   -7.0,    -5 },   // NEAR   (your side, start corner = bottom right)
    };
    /** How far (inches) the outer squares' centers are from the field center. 48 = 2 tiles. */
    public static double OFFSET_GRID_REACH_IN = 48.0;
    /** Kept so old code still compiles; not used anymore. */
    public static double SHOT_OFFSET_DEG = 0.0;

    /** Side-angle aim (optional). 0 = off (the offset map handles it). */
    public static double SIDE_AIM_SHIFT_IN = 0.0;
    /** Which way the cell OPENINGS face: 0 = toward camera/window walls, 90 = toward right/left walls. */
    public static double BLUE_CELL_FACING_DEG = 0.0;
    public static double RED_CELL_FACING_DEG  = 0.0;

    // ---------- 6. SHOOT-ON-THE-MOVE LEAD ----------
    /** true = lead time comes from PollenRpmTable flight time (changes with distance). */
    public static boolean USE_TABLE_FLIGHT_TIME = true;
    /** Multiply the table flight time (shots land BEHIND -> raise, e.g. 1.2; AHEAD -> lower, e.g. 0.8). */
    public static double FLIGHT_TIME_SCALE = 1.0;
    /** Fixed lead (s) used when the table has no flight time yet, or USE_TABLE_FLIGHT_TIME = false. 0 = off. */
    public static double SHOT_LEAD_TIME_SEC = 0.30;
    /** How many times to repeat: distance -> flight time -> new aim point. 3 is plenty. */
    public static int LEAD_ITERATIONS = 3;
    /** Smoothing of robot speed (0..1, higher = reacts faster, noisier). */
    public static double VEL_FILTER = 0.3;

    private static final String[] ROW_NAMES = { "FAR", "MIDDLE", "NEAR" };
    private static final String[] COL_NAMES = { "LEFT", "CENTER", "RIGHT" };

    // ---------- STATE ----------
    private final GoBildaPinpointDriver pinpoint;
    private final String configProblem;

    private Alliance alliance = Alliance.BLUE;
    private boolean audienceCellUp = false; // Match start: Red = Audience up, Blue = Scoring up

    private double xIn = 0.0;
    private double yIn = 0.0;
    private double headingDeg = 0.0;
    private double distanceToCellIn = Double.NaN;
    private double targetTurretAngleDeg = 0.0;
    private double sideFactor = 0.0;
    private double activeShotOffsetDeg = 0.0;
    private double leadTimeSec = 0.0;
    private String aimZoneName = "";
    private boolean ready = false;
    private boolean everReady = false;
    private double lastTurretX = 0.0, lastTurretY = 0.0;

    // robot velocity (field frame, in/s)
    private double velX = 0.0, velY = 0.0;
    private double velPrevX = 0.0, velPrevY = 0.0;
    private long velPrevNs = 0;
    private boolean haveVelPrev = false;

    // bad-data protection
    private boolean poseLost = false;
    private String poseLostReason = "";
    private int badReads = 0;
    private int notReadyLoops = 0;
    private int skipJumpChecks = 0;
    private boolean havePose = false;
    private double lastRawX = 0.0, lastRawY = 0.0;

    public PinpointFieldTracker(HardwareMap hardwareMap) {
        GoBildaPinpointDriver driver = null;
        String err = null;
        try {
            driver = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        } catch (RuntimeException e) {
            err = "no \"" + PINPOINT_NAME + "\" in robot config";
        }
        pinpoint = driver;
        configProblem = err;
    }

    /** Call in init() while robot is completely still. */
    public void init(Alliance startAlliance) {
        setAlliance(startAlliance);
        if (pinpoint == null) return;

        pinpoint.setOffsets(FORWARD_POD_OFFSET_MM, STRAFE_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(X_POD_DIR, Y_POD_DIR);
        everReady = false;
        poseLost = false;
        badReads = 0;
        notReadyLoops = 0;
        havePose = false;
        skipJumpChecks = 10;
        resetVelocity();
        pinpoint.resetPosAndIMU();
    }

    public void setAlliance(Alliance newAlliance) {
        this.alliance = newAlliance;
        this.audienceCellUp = (newAlliance == Alliance.RED);
    }

    /** Put the robot in the start corner first. Also clears POSE LOST. */
    public void applyStartPose() {
        if (pinpoint == null) return;
        if (alliance == Alliance.RED) {
            setFieldPose(RED_START_X_IN, RED_START_Y_IN, RED_START_HEADING_DEG);
        } else {
            setFieldPose(BLUE_START_X_IN, BLUE_START_Y_IN, BLUE_START_HEADING_DEG);
        }
    }

    public void setFieldPose(double xInches, double yInches, double headingDegrees) {
        if (pinpoint == null) return;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, xInches, yInches,
                AngleUnit.DEGREES, headingDegrees
        ));
        poseLost = false;
        poseLostReason = "";
        havePose = false;
        notReadyLoops = 0;
        skipJumpChecks = 10;   // first few reads after setPosition may still show the old pose
        resetVelocity();
    }

    private void resetVelocity() {
        velX = 0.0;
        velY = 0.0;
        haveVelPrev = false;
    }

    /** Flip between Audience CELL and Scoring CELL when the HIVE tips. */
    public void toggleCell() {
        audienceCellUp = !audienceCellUp;
    }

    /** Call once per loop. */
    public void update() {
        if (pinpoint == null) {
            ready = false;
            return;
        }
        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus st = pinpoint.getDeviceStatus();
        String stName = st.name();

        // Bad I2C read: keep last good pose + target, don't use this sample.
        if (stName.equals("FAULT_BAD_READ")) {
            badReads++;
            ready = everReady && !poseLost;
            return;
        }

        if (st == GoBildaPinpointDriver.DeviceStatus.READY) {
            everReady = true;
            notReadyLoops = 0;
        } else if (everReady && (st == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                || st == GoBildaPinpointDriver.DeviceStatus.CALIBRATING)) {
            notReadyLoops++;
            if (notReadyLoops >= 10) {
                // Stayed not-ready for ~10 loops -> Pinpoint really rebooted, its position was reset
                markLost("Pinpoint reset (" + stName + ")");
            } else {
                ready = !poseLost;   // brief glitch: keep last good pose + target
                return;
            }
        }

        boolean hardFault =
                st == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED
                        || st == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                        || st == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                        || st == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY;

        ready = everReady && !hardFault && !poseLost;
        if (!ready) return;

        Pose2D pose = pinpoint.getPosition();
        if (pose == null) return;

        double rawX = pose.getX(DistanceUnit.INCH);
        double rawY = pose.getY(DistanceUnit.INCH);
        double rawH = pose.getHeading(AngleUnit.DEGREES);
        if (Double.isNaN(rawX) || Double.isNaN(rawY) || Double.isNaN(rawH)) { badReads++; return; }

        // Impossible jump = bad data or silent reset
        if (skipJumpChecks > 0) {
            skipJumpChecks--;
            resetVelocity();
        } else if (havePose && Math.hypot(rawX - lastRawX, rawY - lastRawY) > MAX_JUMP_IN) {
            markLost(String.format("jumped %.0f in", Math.hypot(rawX - lastRawX, rawY - lastRawY)));
            ready = false;
            return;
        }
        lastRawX = rawX;
        lastRawY = rawY;
        havePose = true;

        xIn = rawX;
        yIn = rawY;
        headingDeg = rawH;

        // ---- robot velocity (field frame) from pose changes ----
        long nowNs = System.nanoTime();
        if (haveVelPrev) {
            double dt = (nowNs - velPrevNs) / 1e9;
            if (dt > 0.003 && dt < 0.2) {
                double rawVx = (xIn - velPrevX) / dt;
                double rawVy = (yIn - velPrevY) / dt;
                velX += VEL_FILTER * (rawVx - velX);
                velY += VEL_FILTER * (rawVy - velY);
            }
        }
        velPrevX = xIn;
        velPrevY = yIn;
        velPrevNs = nowNs;
        haveVelPrev = true;

        // ---- turret position on the field ----
        double hRad = Math.toRadians(headingDeg);
        double turretX = xIn + TURRET_OFFSET_FORWARD_IN * Math.cos(hRad) - TURRET_OFFSET_LEFT_IN * Math.sin(hRad);
        double turretY = yIn + TURRET_OFFSET_FORWARD_IN * Math.sin(hRad) + TURRET_OFFSET_LEFT_IN * Math.cos(hRad);
        lastTurretX = turretX;
        lastTurretY = turretY;

        // ---- side-angle aim (optional, SIDE_AIM_SHIFT_IN = 0 turns it off) ----
        double cellX = getActiveCellX();
        double cellY = getActiveCellY();
        sideFactor = 0.0;
        double rx = turretX - cellX;
        double ry = turretY - cellY;
        double rLen = Math.hypot(rx, ry);
        if (SIDE_AIM_SHIFT_IN != 0.0 && rLen > 1e-6) {
            double f = Math.toRadians(alliance == Alliance.RED ? RED_CELL_FACING_DEG : BLUE_CELL_FACING_DEG);
            double fx = Math.cos(f), fy = Math.sin(f);
            sideFactor = (fx * ry - fy * rx) / rLen;
            double shift = -sideFactor * SIDE_AIM_SHIFT_IN;
            cellX += -fy * shift;
            cellY +=  fx * shift;
        }

        // ---- shoot-on-the-move: aim at a "virtual" cell = cell - robot velocity x flight time ----
        // Flight time depends on distance, so repeat: distance -> flight time -> new aim point.
        leadTimeSec = SHOT_LEAD_TIME_SEC;
        double aimX = cellX - velX * leadTimeSec;
        double aimY = cellY - velY * leadTimeSec;
        if (USE_TABLE_FLIGHT_TIME) {
            aimX = cellX;
            aimY = cellY;
            int loops = Math.max(1, LEAD_ITERATIONS);
            for (int i = 0; i < loops; i++) {
                double d = Math.hypot(aimX - turretX, aimY - turretY);
                double tof = PollenRpmTable.flightTimeFor(d);
                leadTimeSec = Double.isNaN(tof) ? SHOT_LEAD_TIME_SEC : tof * FLIGHT_TIME_SCALE;
                aimX = cellX - velX * leadTimeSec;
                aimY = cellY - velY * leadTimeSec;
            }
        }

        double dx = aimX - turretX;
        double dy = aimY - turretY;

        distanceToCellIn = Math.hypot(dx, dy);
        double fieldAngleToCellDeg = Math.toDegrees(Math.atan2(dy, dx));

        // ---- whole-field offset map ----
        activeShotOffsetDeg = offsetFromGrid(turretX, turretY);

        targetTurretAngleDeg = wrapDeg(fieldAngleToCellDeg - headingDeg + activeShotOffsetDeg);
    }

    /**
     * Blend the offset from OFFSET_GRID_DEG for a field position.
     * Rows: FAR (window) -> NEAR (your wall).  Columns: LEFT wall -> RIGHT wall (driver's view).
     */
    private double offsetFromGrid(double fieldX, double fieldY) {
        double[][] g = OFFSET_GRID_DEG;
        int rows = g.length;
        if (rows == 0 || g[0].length == 0) { aimZoneName = "no grid"; return 0.0; }
        int cols = g[0].length;
        for (double[] row : g) cols = Math.min(cols, row.length);   // safety: never read past a short row
        if (cols == 0) { aimZoneName = "grid row empty"; return 0.0; }

        // Driver's-view coordinates: BLUE: your wall is +X, your right is +Y. RED: mirrored.
        double nearAmt  = (alliance == Alliance.RED) ? -fieldX : fieldX;   // + = closer to you
        double rightAmt = (alliance == Alliance.RED) ? -fieldY : fieldY;   // + = more to your right

        double reach = Math.max(1.0, OFFSET_GRID_REACH_IN);
        double r = (rows == 1) ? 0.0 : (nearAmt + reach) / (2.0 * reach) * (rows - 1);
        double c = (cols == 1) ? 0.0 : (rightAmt + reach) / (2.0 * reach) * (cols - 1);
        r = Math.max(0.0, Math.min(rows - 1, r));
        c = Math.max(0.0, Math.min(cols - 1, c));

        int r0 = Math.min((int) Math.floor(r), Math.max(0, rows - 2));
        int c0 = Math.min((int) Math.floor(c), Math.max(0, cols - 2));
        int r1 = Math.min(r0 + 1, rows - 1);
        int c1 = Math.min(c0 + 1, cols - 1);
        double fr = r - r0, fc = c - c0;

        double top    = g[r0][c0] * (1 - fc) + g[r0][c1] * fc;
        double bottom = g[r1][c0] * (1 - fc) + g[r1][c1] * fc;
        double value  = top * (1 - fr) + bottom * fr;

        int nr = (int) Math.round(r), nc = (int) Math.round(c);
        String rn = (rows == 3) ? ROW_NAMES[nr] : ("row " + nr);
        String cn = (cols == 3) ? COL_NAMES[nc] : ("col " + nc);
        aimZoneName = rn + " / " + cn + "  [grid " + nr + "][" + nc + "]";
        return value;
    }

    /** Save the turret's current field position as the ACTIVE cell (robot must be STILL). */
    public String setActiveCellToTurretPosition() {
        double x = lastTurretX, y = lastTurretY;
        String name;
        if (alliance == Alliance.RED) {
            if (audienceCellUp) { RED_AUDIENCE_X = x; RED_AUDIENCE_Y = y; name = "RED_AUDIENCE"; }
            else                { RED_SCORING_X  = x; RED_SCORING_Y  = y; name = "RED_SCORING"; }
        } else {
            if (audienceCellUp) { BLUE_AUDIENCE_X = x; BLUE_AUDIENCE_Y = y; name = "BLUE_AUDIENCE"; }
            else                { BLUE_SCORING_X  = x; BLUE_SCORING_Y  = y; name = "BLUE_SCORING"; }
        }
        return String.format("%s_X = %.1f;  %s_Y = %.1f;", name, x, name, y);
    }

    private void markLost(String reason) {
        poseLost = true;
        poseLostReason = reason;
    }

    private double getActiveCellX() {
        if (alliance == Alliance.RED) return audienceCellUp ? RED_AUDIENCE_X : RED_SCORING_X;
        return audienceCellUp ? BLUE_AUDIENCE_X : BLUE_SCORING_X;
    }

    private double getActiveCellY() {
        if (alliance == Alliance.RED) return audienceCellUp ? RED_AUDIENCE_Y : RED_SCORING_Y;
        return audienceCellUp ? BLUE_AUDIENCE_Y : BLUE_SCORING_Y;
    }

    private static double wrapDeg(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }

    public boolean isReady() { return ready; }
    public boolean isPoseLost() { return poseLost; }
    public int getBadReads() { return badReads; }
    public double getXIn() { return xIn; }
    public double getYIn() { return yIn; }
    public double getHeadingDeg() { return headingDeg; }
    public double getVelXIn() { return velX; }
    public double getVelYIn() { return velY; }
    public double getSpeedInPerSec() { return Math.hypot(velX, velY); }
    public double getSideFactor() { return sideFactor; }
    /** Lead time (s) being used for shoot-on-the-move right now. */
    public double getLeadTimeSec() { return leadTimeSec; }
    /** Kept so old telemetry still compiles. */
    public boolean isOnRightSide() { return lastTurretY > getActiveCellY(); }
    /** Which square of the offset map the robot is closest to, e.g. "FAR / RIGHT  [grid 0][2]". */
    public String getAimZoneName() { return aimZoneName; }
    /** The aim offset (degrees) being used right now (blended from the map). */
    public double getActiveShotOffsetDeg() { return activeShotOffsetDeg; }
    /** Distance to the (side/lead-adjusted) aim point — used for the RPM table. */
    public double getDistanceToCellIn() { return distanceToCellIn; }
    public double getTargetTurretAngleDeg() { return targetTurretAngleDeg; }
    public String getActiveCellName() { return alliance.name() + " " + (audienceCellUp ? "AUDIENCE" : "SCORING"); }
    public String status() {
        if (pinpoint == null) return configProblem;
        if (poseLost) return "POSE LOST (" + poseLostReason + ") - put robot in start corner, press BACK";
        return pinpoint.getDeviceStatus().toString();
    }
}
