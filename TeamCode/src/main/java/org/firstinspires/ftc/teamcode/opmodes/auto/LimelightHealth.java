package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.common.HiveCell;
import org.firstinspires.ftc.teamcode.common.HiveTags;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem.Health;

/**
 * The Limelight health line shared by the match autos (DynamicAuto, LeftWallAuto / NoFlower,
 * Right3Tip): one DS line every INIT loop, one log line at START, and a log line whenever the
 * state changes during the match (at most every LimelightSubsystem.HEALTH_LOG_MIN_INTERVAL_MS).
 * Only reads what LimelightSubsystem.periodic() already gathered: no hardware reads of its own.
 *
 * The autos decide CELL up / down only from HiveState, which only the Limelight updates, so a dead
 * camera stalls them; this line is how the drive team finds out before the match.
 */
final class LimelightHealth {

    private final LimelightSubsystem ll;
    private Health logged = null;
    private long loggedAtMs = 0;

    LimelightHealth(LimelightSubsystem ll) {
        this.ll = ll;
    }

    /** The DS line. Problems start with ">>". */
    String line(AllianceColors alliance) {
        switch (ll.health(alliance)) {
            case NOT_CONNECTED:
                return ">> LIMELIGHT NOT CONNECTED (USB, device name \"" + LimelightSubsystem.LIMELIGHT_NAME + "\")";
            case NO_FRAMES:
                long f = ll.msSinceNewFrame();
                return ">> Limelight: no frames (" + (f < 0 ? "none yet" : "last " + secs(f) + " ago") + ")" + pipelineNote();
            case NO_HIVE_TAGS:
                long t = ll.msSinceAnyTag();
                String ids = ll.lastTagIdsText();
                long h = ll.msSinceHiveSeen(alliance);
                return ">> Limelight: frames but no HIVE tags (" + alliance + " " + hiveIds(alliance) + "); "
                        + (t < 0 || ids.isEmpty() ? "no tags seen" : "sees " + ids + " " + secs(t) + " ago")
                        + (h < 0 ? "" : ", our HIVE " + secs(h) + " ago") + pipelineNote();
            default:
                HiveCell up = ll.lastHiveFrameUpCell(alliance);
                String cell = up != null ? Side.of(up, alliance == AllianceColors.RED) + " CELL up"
                        : ll.lastHiveFrameConflict(alliance) ? "tags disagree" : "none usable: too far / ambiguous";
                return "Limelight: OK, our HIVE seen " + secs(ll.msSinceHiveSeen(alliance)) + " ago ("
                        + cell + ", " + ll.lastHiveTagCount(alliance) + " tags)" + pipelineNote();
        }
    }

    /** The START / change log line: the DS line plus frame age, result age, pipeline and tag IDs. Marks this state as logged. */
    String logLine(AllianceColors alliance) {
        Health h = ll.health(alliance);
        logged = h;
        loggedAtMs = nowMs();
        long anyTag = ll.msSinceAnyTag();
        return h + " | " + line(alliance)
                + " | new frame " + ll.msSinceNewFrame() + " ms ago, result age " + ll.resultStalenessMs()
                + " ms, pipeline " + ll.getPipelineIndex() + " (want " + LimelightSubsystem.LL_PIPELINE + ")"
                + ", last tags [" + ll.lastTagIdsText() + "] " + anyTag + " ms ago"
                + " | " + ll.describeHive(alliance);
    }

    /** During the match: a log line if the state changed since the last one (rate-limited), else null. Cheap when nothing changed. */
    String changeLogLine(AllianceColors alliance) {
        if (ll.health(alliance) == logged || nowMs() - loggedAtMs < LimelightSubsystem.HEALTH_LOG_MIN_INTERVAL_MS) return null;
        Health before = logged;
        return "Limelight health " + before + " -> " + logLine(alliance);
    }

    private String pipelineNote() {
        int p = ll.getPipelineIndex();
        return p >= 0 && p != LimelightSubsystem.LL_PIPELINE ? " | PIPELINE " + p + ", want " + LimelightSubsystem.LL_PIPELINE : "";
    }

    private static String hiveIds(AllianceColors alliance) {
        return alliance == AllianceColors.RED
                ? HiveTags.FIRST_ID + "-37"
                : "38-" + HiveTags.LAST_ID;
    }

    private static String secs(long ms) {
        return String.format("%.1f s", ms / 1000.0);
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }
}
