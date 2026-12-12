package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.common.HiveCell;
import org.firstinspires.ftc.teamcode.common.HiveState;

import java.util.Locale;

/**
 * "Has the HIVE finished tipping up?" before an auto launch (LeftWallAuto.HIVE_UP_SETTLE_MS). The
 * Limelight sees a CELL's tags while the HIVE is still tipping, so after HiveState sees the target CELL
 * change from down to up (HiveState.getUpCellChangedAtMs), no launch starts until HIVE_UP_SETTLE_MS
 * after that moment. No wait if the up CELL hasn't changed since the match start (no TIP seen), or if
 * the TIP was long enough ago. A drop back down during the wait cancels it; the next tip-up starts a
 * new one (HiveState stamps every change). Used by LeftWallAuto and LeftWallAutoNoFlower.
 */
final class HiveUpSettle {
    /** HiveState change time of the wait being tracked (for the start / cancel / done log lines), or 0. */
    private long trackedChangeMs = 0;
    /** HiveState change time already handled (a wait logged, or the TIP too old to need one). */
    private long handledChangeMs = 0;

    /** Time (ms, System.nanoTime based) the settle wait for {@code cell} ends, or 0: none (CELL down, no TIP seen, off). */
    static long endMs(AllianceColors alliance, HiveCell cell) {
        if (LeftWallAuto.HIVE_UP_SETTLE_MS <= 0 || HiveState.getUpCell(alliance) != cell) return 0;
        long changed = HiveState.getUpCellChangedAtMs(alliance);
        return changed > 0 ? changed + LeftWallAuto.HIVE_UP_SETTLE_MS : 0;
    }

    /** True while {@code cell} is up but came up less than HIVE_UP_SETTLE_MS ago: don't launch yet. */
    static boolean settling(AllianceColors alliance, HiveCell cell, long nowMs) {
        return nowMs < endMs(alliance, cell);
    }

    /**
     * READY_TIMEOUT_MS's "fire anyway" clock start: when the CELL was first seen up at this visit
     * ({@code cellUpSinceMs}) or the end of the settle wait, whichever is later.
     */
    static long readyClockStartMs(long cellUpSinceMs, AllianceColors alliance, HiveCell cell) {
        return Math.max(cellUpSinceMs, endMs(alliance, cell));
    }

    /** Status line part while settling. */
    static String status(AllianceColors alliance, HiveCell cell, long nowMs) {
        long changed = HiveState.getUpCellChangedAtMs(alliance);
        return String.format(Locale.US, "CELL came up %d ms ago, letting the HIVE settle (HIVE_UP_SETTLE_MS %d, %d ms left)",
                nowMs - changed, LeftWallAuto.HIVE_UP_SETTLE_MS, Math.max(0, endMs(alliance, cell) - nowMs));
    }

    /**
     * Call every loop while waiting to launch into {@code cell} (whether it is up or down). Returns a
     * line to log when a settle wait starts, is cancelled (the CELL went down again) or is done, else null.
     */
    String observe(AllianceColors alliance, HiveCell cell, long nowMs) {
        long changed = HiveState.getUpCellChangedAtMs(alliance);
        boolean up = HiveState.getUpCell(alliance) == cell;
        if (trackedChangeMs > 0) {
            if (!up || changed != trackedChangeMs) {
                long settledFor = nowMs - trackedChangeMs;
                trackedChangeMs = 0;
                return "HIVE settle CANCELLED: the CELL went down again " + settledFor
                        + " ms after coming up (the timer starts again at the next tip-up)";
            }
            if (nowMs >= trackedChangeMs + LeftWallAuto.HIVE_UP_SETTLE_MS) {
                long settledFor = nowMs - trackedChangeMs;
                trackedChangeMs = 0;
                return "HIVE settle done: CELL up " + settledFor + " ms (HIVE_UP_SETTLE_MS "
                        + LeftWallAuto.HIVE_UP_SETTLE_MS + "), launch allowed";
            }
            return null;
        }
        if (up && changed > 0 && changed != handledChangeMs) {
            handledChangeMs = changed;
            if (settling(alliance, cell, nowMs)) {
                trackedChangeMs = changed;
                return "HIVE settle START: CELL seen coming up " + (nowMs - changed) + " ms ago, no launch for "
                        + (changed + LeftWallAuto.HIVE_UP_SETTLE_MS - nowMs) + " ms more (HIVE_UP_SETTLE_MS "
                        + LeftWallAuto.HIVE_UP_SETTLE_MS + ")";
            }
        }
        return null;
    }
}
