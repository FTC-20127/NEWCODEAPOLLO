package org.firstinspires.ftc.teamcode.mechanisms;

/**
 * POLLEN shooter settings by distance: RPM + HOOD ANGLE + FLIGHT TIME.
 *
 * Each row: { distance (in), total RPM, hood angle (deg), flight time (s) }
 * Distance = floor distance from the turret to the floor under the active cell ("Dist" on telemetry).
 *
 * RPM here = SCREEN / TABLE units = both shooter motors added together (real wheel RPM = half, if 1:1).
 * Farthest shot = 80 in = 6650 (highest). Farther than 80 in also uses 6650.
 *
 * QUICK FIX: every shot HIGH/LONG -> RPM_SCALE = 0.95.  Every shot LOW/SHORT -> RPM_SCALE = 1.05.
 * FINE TUNE: MainTeleop.TUNE_MODE = true, park at each distance, shooter on (D-pad Up),
 *   RPM:  gamepad1 D-pad Right / Left  (+50 / -50)
 *   HOOD: gamepad2 D-pad Up / Down     (+1 / -1 deg)
 *   then copy the "WRITE DOWN" line into this table.
 *
 * KEEP ROWS SORTED from smallest distance to largest. Every row needs 4 numbers.
 */
public final class PollenRpmTable {

    private PollenRpmTable() {
    }

    /** Multiplies every RPM in the table. 1.0 = as written. */
    public static double RPM_SCALE = 1.0;

    public static double[][] TABLE = {
            //  dist (in)   total RPM   hood (0 close, 30 far)   flight time (s)
            {   24,         5365,        0.0,                     0.36 },   // close
            {   36,         5620,        6.0,                     0.40 },
            {   48,         5905,       12.0,                     0.43 },
            {   60,         6190,       18.0,                     0.455 },
            {   72,         6465,       25.0,                     0.48 },
            {   80,         6650,       30.0,                     0.50 },   // farthest = highest
    };

    /** Total RPM for {@code distanceIn}, or NaN if distance is unknown. */
    public static double totalRpmFor(double distanceIn) {
        return interpolate(distanceIn, 1) * RPM_SCALE;
    }

    /** Hood angle (deg) for {@code distanceIn}, or NaN if unknown / no hood column. */
    public static double hoodDegFor(double distanceIn) {
        return interpolate(distanceIn, 2);
    }

    /** Ball flight time (s) for {@code distanceIn}, or NaN if unknown / no flight-time column. */
    public static double flightTimeFor(double distanceIn) {
        return interpolate(distanceIn, 3);
    }

    private static double interpolate(double distanceIn, int col) {
        double[][] rows = TABLE;
        if (Double.isNaN(distanceIn) || rows.length == 0) return Double.NaN;
        for (double[] r : rows) if (r.length <= col) return Double.NaN;   // column missing

        if (distanceIn <= rows[0][0]) return rows[0][col];
        for (int i = 1; i < rows.length; i++) {
            if (distanceIn <= rows[i][0]) {
                double d0 = rows[i - 1][0], d1 = rows[i][0];
                if (d1 == d0) return rows[i][col];
                double t = (distanceIn - d0) / (d1 - d0);
                return rows[i - 1][col] + t * (rows[i][col] - rows[i - 1][col]);
            }
        }
        return rows[rows.length - 1][col];
    }
}
