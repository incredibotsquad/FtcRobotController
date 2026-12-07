package org.firstinspires.ftc.teamcode.common;

import org.firstinspires.ftc.teamcode.commands.LaunchReadinessCommand;

/**
 * Where the turret probably was at a given moment, for the turret-mounted Limelight (2026-12): a
 * camera frame is a few tens of ms old, and its tag positions are relative to the TURRET, so they
 * have to be turned into robot space with the turret angle at the time the frame was taken.
 *
 * The servo gives no feedback, so this is an estimate like LaunchReadinessCommand's: it moves toward
 * the last commanded position at LaunchReadinessCommand.TURRET_SERVO_RPM. LaunchSubsystem reports
 * every command (commanded()) and calls update() every loop; the last HISTORY loops are kept.
 * Static, so it works for any OpMode that has a LaunchSubsystem. With no command since the app
 * started, the turret is assumed at CrossOpModeStorage.turretPosition, standing still.
 * Times are System.nanoTime() in ms.
 */
public final class TurretTracker {

    private static final int HISTORY = 128; // ~1-2.5 s of loops
    private static final long[] timesMs = new long[HISTORY];
    private static final double[] positions = new double[HISTORY];
    private static int newest = -1, count = 0;

    private static double commanded = Double.NaN;
    private static double estimate = Double.NaN;
    private static long lastUpdateMs = -1;

    private TurretTracker() {}

    public static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    /** A new servo command (LaunchSubsystem.setTurretPosition). */
    public static synchronized void commanded(double position) {
        if (Double.isNaN(estimate)) estimate = CrossOpModeStorage.turretPosition;
        commanded = position;
    }

    /** Once per loop (LaunchSubsystem.periodic): moves the estimate and records it. */
    public static synchronized void update() {
        long now = nowMs();
        if (Double.isNaN(estimate)) estimate = CrossOpModeStorage.turretPosition;
        if (!Double.isNaN(commanded) && lastUpdateMs >= 0) {
            double speed = LaunchReadinessCommand.turretSpeedPosPerSec();
            double step = speed * (now - lastUpdateMs) / 1000.0;
            double error = commanded - estimate;
            if (speed <= 0 || Math.abs(error) <= step) estimate = commanded;
            else estimate += Math.signum(error) * step;
        }
        lastUpdateMs = now;
        newest = (newest + 1) % HISTORY;
        timesMs[newest] = now;
        positions[newest] = estimate;
        count = Math.min(count + 1, HISTORY);
    }

    /** Estimated servo position at {@code ms} (interpolated; the oldest / newest sample outside the history). */
    public static synchronized double positionAt(long ms) {
        if (count == 0) return Double.isNaN(estimate) ? CrossOpModeStorage.turretPosition : estimate;
        int i = newest;
        for (int k = 0; k < count; k++) {
            if (timesMs[i] <= ms) {
                if (i == newest) return positions[i];
                int next = (i + 1) % HISTORY;
                long span = timesMs[next] - timesMs[i];
                if (span <= 0) return positions[next];
                double f = (double) (ms - timesMs[i]) / span;
                return positions[i] + f * (positions[next] - positions[i]);
            }
            if (k < count - 1) i = (i - 1 + HISTORY) % HISTORY;
        }
        return positions[i]; // older than the history: the oldest sample
    }

    /** Turret angle at {@code ms}, degrees CCW from robot forward (LaunchReadinessCommand's geometry). */
    public static double angleDegAt(long ms) {
        return LaunchReadinessCommand.turretPositionToRelativeDeg(positionAt(ms));
    }

    /**
     * True if the estimate stayed within {@code tolerance} (servo position units) of its value at
     * {@code toMs} from {@code fromMs} to {@code toMs}. Unknown history counts as still.
     */
    public static synchronized boolean stillBetween(long fromMs, long toMs, double tolerance) {
        if (count == 0) return true;
        double ref = positionAt(toMs);
        if (Math.abs(positionAt(fromMs) - ref) > tolerance) return false;
        int i = newest;
        for (int k = 0; k < count; k++) {
            if (timesMs[i] < fromMs) break;
            if (timesMs[i] <= toMs && Math.abs(positions[i] - ref) > tolerance) return false;
            i = (i - 1 + HISTORY) % HISTORY;
        }
        return true;
    }
}
