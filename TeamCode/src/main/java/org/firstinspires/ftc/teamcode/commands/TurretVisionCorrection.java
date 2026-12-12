package org.firstinspires.ftc.teamcode.commands;

import android.util.Log;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;

/**
 * Limelight fine-tuning for the turret aim. Odometry does the aiming; this only adds a small,
 * smoothed correction to the robot position the turret aims from, and only while the Limelight
 * has clean data. Odometry's pose itself is never changed (paths and auto are unaffected).
 *
 * Each new Limelight frame, the robot position is estimated from the tags of OUR HIVE only
 * (LimelightSubsystem.estimateRobotPosition with the odometry heading). The frame is clean when:
 *  - the robot is slower than MAX_SPEED_IN_PER_SEC and turning slower than MAX_TURN_DEG_PER_SEC
 *    (the frame is a few tens of ms old, so motion would smear it), and the turret (which carries
 *    the camera since 2026-12) stood still when the frame was taken,
 *  - at least MIN_TAGS tags of our HIVE are seen and their estimates agree within MAX_SPREAD_IN,
 *  - the estimate is within MAX_CORRECTION_IN of odometry (a bigger jump means bad data, e.g. a
 *    misread tag or a wrong camera setup; it's rejected rather than clamped).
 * The correction (vision minus odometry) moves SMOOTHING of the way to each clean frame's value.
 * Without clean data it is held for HOLD_MS (short dropouts don't make the turret twitch), then
 * fades to zero over FADE_MS: plain odometry again.
 *
 * Aiming from tag-relative position also cancels errors in the placeholder HIVE coordinates
 * (LaunchTargets.RED_HIVE_X etc.): the tag and CELL positions share them.
 *
 * CORRECT_DISTANCE (on) also uses the corrected position for the shot-table distance (RPM). The
 * shot rows were tuned from fresh start poses, where odometry and vision agree.
 *
 * Autos (2026-12-11, setAutoMode(true) from Incredibot.initAuto()):
 *  - ENABLED_IN_AUTO is the switch instead of ENABLED (like LaunchRelocalizeCommand). false = the autos
 *    aim and pick the RPM from odometry only, every shot.
 *  - SNAP_WHEN_STILL_IN_AUTO: while the robot stands still, once CORRECTION_WAIT_MIN_FRAMES clean frames
 *    agree within SNAP_MAX_SPREAD_IN the correction jumps to their mean (once per standstill), and it is
 *    held (no fade) while frames are rejected only because the turret is moving. Why: with SMOOTHING 0.1
 *    a 3 in discrepancy needs ~17 clean frames to get within 0.5 in, and each step re-aims the turret,
 *    which blocks frames for TURRET_STILL_MS; the latch at gate open froze whatever fraction it had
 *    reached (1/3 on the RIGHT side, none on the LEFT, 2026-12-11 logs). The frame discrepancy (vision
 *    minus odometry) doesn't depend on the correction, so averaging it can't chase itself; the snap
 *    re-aims the turret once.
 *  - isCorrectionReady() / LaunchWait: the autos wait for it before a launch (WAIT_FOR_CORRECTION_IN_AUTO,
 *    up to CORRECTION_WAIT_TIMEOUT_MS; skipped when the correction is off or the camera can't see our HIVE).
 * TeleOp is unchanged (no snap, no still-hold, no wait). Since 2026-12-12 the autos default to the same as
 * TeleOp (SNAP_WHEN_STILL_IN_AUTO and WAIT_FOR_CORRECTION_IN_AUTO false, ENABLED_IN_AUTO true); the switches
 * bring the 2026-12-11 auto behavior back.
 */
@Configurable
public class TurretVisionCorrection {

    /** Master switch for TeleOp (and the tuners), live in Panels. false = odometry only. */
    public static boolean ENABLED = true;
    /** The switch in the autos instead of ENABLED (2026-12-11). false = every auto shot from odometry only. */
    public static boolean ENABLED_IN_AUTO = true;
    /** Also use the corrected position for the distance -> RPM lookup. */
    public static boolean CORRECT_DISTANCE = true; // on since 2026-11-19: odometry drifted 8-10 in in a run

    public static int MIN_TAGS = 2;
    /** Largest disagreement between single-tag estimates in one frame, inches. */
    public static double MAX_SPREAD_IN = 3.0; // 2.0 -> 3.0 (2026-11-19): 5-tag frames (both CELLs) sat at 2.0-2.9 in
    /** Reject frames that would move the aim point more than this from odometry, inches. */
    public static double MAX_CORRECTION_IN = 12.0; // 8 -> 12 (2026-11-19): real drift reached 8-10 in with tags agreeing
    public static double MAX_SPEED_IN_PER_SEC = 20.0;
    public static double MAX_TURN_DEG_PER_SEC = 45.0;
    /** 0..1: fraction of the way the correction moves toward each clean frame. */
    public static double SMOOTHING = 0.1; // was 0.3: with the turret-mounted camera 0.3 let the turret oscillate at the launch spot (2026-12-07)
    /** Keep the last correction this long after the last clean frame. */
    public static long HOLD_MS = 300;
    /** Then fade it out over this long (0 = drop at once). */
    public static long FADE_MS = 300;
    /** Odometry moving more than this in one loop is a pose reset (relocalize): the correction restarts. */
    public static double POSE_JUMP_RESET_IN = 3.0;

    // ---------------------------------------------------- autos: standstill snap and the launch wait (2026-12-11)
    /**
     * Autos: snap to the mean of the standstill's clean frames, and hold while the turret moves (see the class comment).
     * Off since 2026-12-12 (autos launch like TeleOp: plain smoothing); true = the 2026-12-11 auto behavior.
     */
    public static boolean SNAP_WHEN_STILL_IN_AUTO = false;
    /** Standing still = slower than this and turning slower than STILL_TURN_DEG_PER_SEC (same as a stationary shot). */
    public static double STILL_SPEED_IN_PER_SEC = 4.0;
    public static double STILL_TURN_DEG_PER_SEC = 10.0;
    /** Clean frames in this standstill the snap averages and isCorrectionReady() needs (max 32). */
    public static int CORRECTION_WAIT_MIN_FRAMES = 5;
    /** The snap's frames must agree: each within this of their mean, inches (else the window slides on). */
    public static double SNAP_MAX_SPREAD_IN = 1.5;
    /** Converged: the applied correction within this of the mean of the last CORRECTION_WAIT_MIN_FRAMES clean frames, inches. */
    public static double CONVERGED_IN = 0.5;
    /**
     * Autos wait for isCorrectionReady() before a launch (LaunchWait), once the CELL is up and the robot settled.
     * Only with DynamicAuto.WAIT_BEFORE_LAUNCH (the whole pre-launch wait); off since 2026-12-12 (as TeleOp: no wait).
     */
    public static boolean WAIT_FOR_CORRECTION_IN_AUTO = false;
    /** Longest correction wait; then the launch goes anyway (DynamicAuto.READY_TIMEOUT_MS also still fires anyway). */
    public static long CORRECTION_WAIT_TIMEOUT_MS = 600;
    /**
     * Blind camera: no clean frame yet after this long of waiting and our HIVE not seen with MIN_TAGS tags in the
     * last this-many ms = skip the wait (don't sit out the timeout on a camera that can't help).
     */
    public static long CORRECTION_WAIT_BLIND_MS = 200;

    /**
     * Threshold check logging (tag TurretVision): every STATS_LOG_MS with new frames, a summary of the
     * frames that had enough tags: how many were used, how many MAX_SPREAD_IN / MAX_CORRECTION_IN
     * rejected, the rejected values, and how many would have passed at 1.5x and 2x the threshold.
     * Each spread / correction rejection is also logged on its own, at most once per REJECT_LOG_MS.
     */
    public static boolean LOG_THRESHOLD_STATS = false; // off for competition 2026-11-21; true = log threshold summaries / rejections
    public static long STATS_LOG_MS = 10000;
    public static long REJECT_LOG_MS = 1000;

    private static final String TAG = "TurretVision";

    // Threshold stats since the last summary (frames with >= MIN_TAGS of our tags, robot slow).
    private int statCandidates, statUsed, statSpreadRejected, statCorrectionRejected, statFewTags, statNoTags, statMoving;
    private final java.util.List<Double> statSpreadRejectedValues = new java.util.ArrayList<>();
    private final java.util.List<Double> statCorrectionRejectedValues = new java.util.ArrayList<>();
    private double statMaxSpreadUsed = 0, statMaxCorrectionUsed = 0;
    private long statSinceMs = -1, lastRejectLogMs = 0;

    private final LimelightSubsystem limelight; // null = no Limelight: odometry only
    private final OdometrySubsystem odometry;

    /** Smoothed correction, field inches (vision - odometry), at full weight. */
    private double offX = 0, offY = 0;
    private long lastCleanMs = -1;
    private long lastFrameMs = 0;
    private double lastHeadingRad = Double.NaN;
    private long lastHeadingMs = 0;
    private double turnDegPerSec = 0;
    private double weight = 0;
    private String reason = "no data yet";
    private boolean wasUsingVision = false;
    private Pose2d lastPose = null;

    /** Autos: ENABLED_IN_AUTO is the switch, and the standstill snap / hold apply. Set by Incredibot.initAuto(). */
    private boolean auto = false;
    /** Clean frames the current correction is built from (since it last started from zero). */
    private int cleanFramesSinceStart = 0;
    /** Standstill tracking: raw (vision - odometry) of the last clean frames, ring buffer. */
    private static final int MAX_WINDOW = 32;
    private final double[] winDx = new double[MAX_WINDOW], winDy = new double[MAX_WINDOW];
    private int winNext = 0, winCount = 0;
    /** Clean frames in this standstill; still = this loop's robot motion is below the STILL_* limits. */
    private int stillCleanFrames = 0;
    private boolean still = false;
    private boolean snapped = false;
    /** Last frame rejected only because the turret moved, during a standstill (SNAP_WHEN_STILL_IN_AUTO: refreshes the hold). */
    private long lastHoldRefreshMs = -1;

    public TurretVisionCorrection(LimelightSubsystem limelight, OdometrySubsystem odometry) {
        this.limelight = limelight;
        this.odometry = odometry;
    }

    /** Call once per loop. Returns the robot position to aim from (odometry + correction). */
    public Translation2d update(Pose2d pose, AllianceColors alliance) {
        return update(pose, alliance, false);
    }

    /**
     * Same, with {@code paused} (the turret is locked, 2026-12-10): no correction is learned or applied
     * and any correction is cleared, so it restarts from zero once unlocked (a locked turret's frames
     * would teach a correction that only shows up after unlocking).
     */
    public Translation2d update(Pose2d pose, AllianceColors alliance, boolean paused) {
        // A NaN / infinite pose would poison the smoothed offset (2026-12-11): learn nothing, hand the pose back
        // (LaunchReadinessCommand sees it isn't finite and holds its last shot).
        if (!OdometrySubsystem.isFinite(pose)) {
            reason = "odometry pose not finite";
            return pose == null ? new Translation2d(Double.NaN, Double.NaN) : pose.getTranslation();
        }
        if (paused) {
            lastPose = pose;
            if (!"turret locked".equals(reason)) {
                Log.i(TAG, "turret locked: correction paused and cleared");
            }
            reset("turret locked");
            return pose.getTranslation();
        }
        long now = System.nanoTime() / 1_000_000L;
        updateTurnRate(pose.getHeading(), now);
        // Relocalized: odometry now holds what the correction was adding, so drop the correction.
        if (lastPose != null && lastPose.getTranslation().getDistance(pose.getTranslation()) > POSE_JUMP_RESET_IN) {
            Log.i(TAG, String.format("odometry jumped %.1f in (relocalized): correction reset",
                    lastPose.getTranslation().getDistance(pose.getTranslation())));
            reset("odometry reset");
        }
        lastPose = pose;

        if (!isOn()) {
            reset(limelight == null ? "no Limelight" : auto ? "off in auto (ENABLED_IN_AUTO)" : "off");
            return pose.getTranslation();
        }

        // Standstill: a robot that moves ends it (the snap may run again at the next stop).
        boolean nowStill = odometry.getFieldSpeedInchesPerSecond() <= STILL_SPEED_IN_PER_SEC
                && turnDegPerSec <= STILL_TURN_DEG_PER_SEC;
        if (!nowStill) clearStandstill();
        still = nowStill;

        long frameMs = limelight.getFrameTimestampMs();
        if (frameMs != lastFrameMs) {
            lastFrameMs = frameMs;
            evaluateFrame(pose, alliance, now);
        } else if (limelight.getObservations().isEmpty()) {
            reason = "no tags in view";
        }

        // Weight: 1 while fresh, then fade to 0.
        long freshMs = Math.max(lastCleanMs, lastCleanMs < 0 ? -1 : lastHoldRefreshMs);
        long age = freshMs < 0 ? Long.MAX_VALUE : now - freshMs;
        if (age <= HOLD_MS) {
            weight = 1;
        } else if (FADE_MS > 0 && age < HOLD_MS + FADE_MS) {
            weight = 1.0 - (double) (age - HOLD_MS) / FADE_MS;
        } else {
            weight = 0;
            offX = 0;
            offY = 0;
            if (cleanFramesSinceStart > 0) clearStandstill(); // faded out: the next frames start a new window
            cleanFramesSinceStart = 0;
        }

        if (!Double.isFinite(offX) || !Double.isFinite(offY)) { // defensive: never hand out a NaN aim position
            Log.w(TAG, "correction not finite: reset");
            reset("correction not finite");
        }

        boolean usingVision = weight > 0;
        if (usingVision != wasUsingVision) {
            Log.i(TAG, usingVision
                    ? String.format("Using Limelight: correction (%.1f, %.1f) in", offX, offY)
                    : "Odometry only: " + reason);
            wasUsingVision = usingVision;
        }
        return new Translation2d(pose.getX() + weight * offX, pose.getY() + weight * offY);
    }

    private void evaluateFrame(Pose2d pose, AllianceColors alliance, long now) {
        if (statSinceMs < 0) statSinceMs = now;
        maybeLogStats(now);
        double speed = odometry.getFieldSpeedInchesPerSecond();
        if (speed > MAX_SPEED_IN_PER_SEC) { reason = "moving too fast"; statMoving++; return; }
        if (turnDegPerSec > MAX_TURN_DEG_PER_SEC) { reason = "turning too fast"; statMoving++; return; }

        if (!limelight.isFramePoseUsable()) {
            reason = "turret moving";
            statMoving++;
            // Autos, standing still: the offset between odometry and vision doesn't change while only the turret
            // moves (e.g. re-aiming after the snap), so keep it at full weight instead of fading it.
            if (snapInAuto() && still && stillCleanFrames > 0) lastHoldRefreshMs = now;
            return;
        }
        LimelightSubsystem.PositionEstimate est = limelight.estimateRobotPosition(pose.getHeading(), alliance);
        if (est == null) { reason = "no tags of our HIVE"; statNoTags++; return; }
        if (est.tagCount < MIN_TAGS) { reason = est.tagCount + " tag(s), need " + MIN_TAGS; statFewTags++; return; }

        double dx = est.position.getX() - pose.getX();
        double dy = est.position.getY() - pose.getY();
        double correction = Math.hypot(dx, dy);
        if (!Double.isFinite(correction) || !Double.isFinite(est.spreadIn)) { reason = "Limelight estimate not finite"; return; }
        statCandidates++;
        if (est.spreadIn > MAX_SPREAD_IN) {
            reason = String.format("tags disagree (%.1f in)", est.spreadIn);
            statSpreadRejected++;
            statSpreadRejectedValues.add(est.spreadIn);
            logRejection(now, String.format(java.util.Locale.US, "REJECTED by MAX_SPREAD_IN %.1f: spread %.2f in, %d tags, correction would be %.1f in",
                    MAX_SPREAD_IN, est.spreadIn, est.tagCount, correction));
            return;
        }
        if (correction > MAX_CORRECTION_IN) {
            reason = String.format("too far from odometry (%.1f in)", correction);
            statCorrectionRejected++;
            statCorrectionRejectedValues.add(correction);
            logRejection(now, String.format(java.util.Locale.US, "REJECTED by MAX_CORRECTION_IN %.1f: correction %.2f in (dx %.1f, dy %.1f), %d tags, spread %.2f in",
                    MAX_CORRECTION_IN, correction, dx, dy, est.tagCount, est.spreadIn));
            return;
        }
        statUsed++;
        statMaxSpreadUsed = Math.max(statMaxSpreadUsed, est.spreadIn);
        statMaxCorrectionUsed = Math.max(statMaxCorrectionUsed, correction);

        // Continue from what is applied now (it may be part-faded), then smooth toward this frame.
        offX *= weight;
        offY *= weight;
        double a = Math.max(0, Math.min(1, SMOOTHING));
        offX += a * (dx - offX);
        offY += a * (dy - offY);
        lastCleanMs = now;
        weight = 1;
        cleanFramesSinceStart++;
        reason = est.tagCount + " tags";

        if (still) {
            winDx[winNext] = dx;
            winDy[winNext] = dy;
            winNext = (winNext + 1) % MAX_WINDOW;
            winCount = Math.min(winCount + 1, MAX_WINDOW);
            stillCleanFrames++;
            int n = windowSize();
            if (snapInAuto() && !snapped && winCount >= n) {
                double[] m = windowMean(n);
                double spread = windowSpread(n, m);
                if (spread <= SNAP_MAX_SPREAD_IN) {
                    Log.i(TAG, String.format(java.util.Locale.US,
                            "standstill snap: correction (%.2f, %.2f) -> (%.2f, %.2f) in, mean of %d clean frames (spread %.2f in)",
                            offX, offY, m[0], m[1], n, spread));
                    offX = m[0];
                    offY = m[1];
                    snapped = true;
                }
            }
        }
    }

    private boolean isOn() {
        return limelight != null && (auto ? ENABLED_IN_AUTO : ENABLED);
    }

    private boolean snapInAuto() {
        return auto && SNAP_WHEN_STILL_IN_AUTO;
    }

    private static int windowSize() {
        return Math.max(1, Math.min(MAX_WINDOW, CORRECTION_WAIT_MIN_FRAMES));
    }

    /** Mean of the newest n raw frame discrepancies (n <= winCount). */
    private double[] windowMean(int n) {
        double sx = 0, sy = 0;
        for (int k = 1; k <= n; k++) {
            int i = (winNext - k + MAX_WINDOW) % MAX_WINDOW;
            sx += winDx[i];
            sy += winDy[i];
        }
        return new double[]{sx / n, sy / n};
    }

    private double windowSpread(int n, double[] m) {
        double spread = 0;
        for (int k = 1; k <= n; k++) {
            int i = (winNext - k + MAX_WINDOW) % MAX_WINDOW;
            spread = Math.max(spread, Math.hypot(winDx[i] - m[0], winDy[i] - m[1]));
        }
        return spread;
    }

    private void clearStandstill() {
        winNext = 0;
        winCount = 0;
        stillCleanFrames = 0;
        snapped = false;
        lastHoldRefreshMs = -1;
    }

    private void logRejection(long now, String line) {
        if (!LOG_THRESHOLD_STATS || now - lastRejectLogMs < REJECT_LOG_MS) return;
        lastRejectLogMs = now;
        Log.i(TAG, line);
    }

    /** Summary of the threshold checks since the last one (see LOG_THRESHOLD_STATS). */
    private void maybeLogStats(long now) {
        if (!LOG_THRESHOLD_STATS || now - statSinceMs < STATS_LOG_MS) return;
        if (statCandidates + statFewTags + statNoTags + statMoving > 0) {
            Log.i(TAG, String.format(java.util.Locale.US,
                    "THRESHOLDS last %.0f s: %d frames with >= %d tags: %d used, %d rejected by spread (> %.1f in): %s, %d rejected by correction (> %.1f in): %s"
                            + " | largest used: spread %.2f in, correction %.2f in | also skipped: %d too few tags, %d none of our tags, %d moving/turning",
                    (now - statSinceMs) / 1000.0, statCandidates, MIN_TAGS, statUsed,
                    statSpreadRejected, MAX_SPREAD_IN, describe(statSpreadRejectedValues, MAX_SPREAD_IN),
                    statCorrectionRejected, MAX_CORRECTION_IN, describe(statCorrectionRejectedValues, MAX_CORRECTION_IN),
                    statMaxSpreadUsed, statMaxCorrectionUsed, statFewTags, statNoTags, statMoving));
        }
        statCandidates = statUsed = statSpreadRejected = statCorrectionRejected = statFewTags = statNoTags = statMoving = 0;
        statSpreadRejectedValues.clear();
        statCorrectionRejectedValues.clear();
        statMaxSpreadUsed = statMaxCorrectionUsed = 0;
        statSinceMs = now;
    }

    /** "min-max, median m; would pass at 1.5x: n, at 2x: n" for rejected values. */
    private static String describe(java.util.List<Double> values, double threshold) {
        if (values.isEmpty()) return "none";
        java.util.List<Double> v = new java.util.ArrayList<>(values);
        java.util.Collections.sort(v);
        int at15 = 0, at2 = 0;
        for (double x : v) {
            if (x <= threshold * 1.5) at15++;
            if (x <= threshold * 2.0) at2++;
        }
        return String.format(java.util.Locale.US, "%.2f-%.2f in, median %.2f; would pass at %.1f in: %d, at %.1f in: %d",
                v.get(0), v.get(v.size() - 1), v.get(v.size() / 2), threshold * 1.5, at15, threshold * 2, at2);
    }

    private void updateTurnRate(double headingRad, long now) {
        if (!Double.isNaN(lastHeadingRad) && now > lastHeadingMs) {
            double d = Math.toDegrees(headingRad - lastHeadingRad);
            d = LaunchReadinessCommand.normalizeDeg(d);
            turnDegPerSec = Math.abs(d) * 1000.0 / (now - lastHeadingMs);
        }
        lastHeadingRad = headingRad;
        lastHeadingMs = now;
    }

    private void reset(String why) {
        offX = 0;
        offY = 0;
        weight = 0;
        lastCleanMs = -1;
        reason = why;
        wasUsingVision = false;
        cleanFramesSinceStart = 0;
        clearStandstill();
    }

    /** Correction currently applied to the aim position, field inches (already weighted). */
    public double getAppliedOffsetX() {
        return weight * offX;
    }

    public double getAppliedOffsetY() {
        return weight * offY;
    }

    /** 1 = full vision correction, 0 = odometry only, in between = fading. */
    public double getWeight() {
        return weight;
    }

    /** Why the last frame was used or rejected. */
    public String getReason() {
        return reason;
    }

    /** For telemetry: "LIMELIGHT (dx, dy)" or "odometry (reason)". */
    public String status() {
        return weight > 0
                ? String.format("LIMELIGHT (%.1f, %.1f) in%s", weight * offX, weight * offY, weight < 1 ? " fading" : "")
                : "odometry (" + reason + ")";
    }

    public boolean isUsingVision() {
        return weight > 0;
    }

    // ---------------------------------------------------- autos (2026-12-11)

    /** true = running in an auto: ENABLED_IN_AUTO is the switch, and the standstill snap / hold apply. */
    public void setAutoMode(boolean auto) {
        this.auto = auto;
    }

    public boolean isAutoMode() {
        return auto;
    }

    /** The correction is switched on for this OpMode (ENABLED, or ENABLED_IN_AUTO in an auto) and there is a Limelight. */
    public boolean isEnabledNow() {
        return isOn();
    }

    /** Clean frames the applied correction is built from (since it last started from zero). */
    public int getCleanFrameCount() {
        return cleanFramesSinceStart;
    }

    /** Clean frames since the robot last stood still. */
    public int getStillCleanFrameCount() {
        return stillCleanFrames;
    }

    public boolean isSnapped() {
        return snapped;
    }

    /**
     * Distance (in) between the correction and the mean of the last CORRECTION_WAIT_MIN_FRAMES clean frames of this
     * standstill; NaN with fewer frames.
     */
    public double getResidualIn() {
        int n = windowSize();
        if (winCount < n) return Double.NaN;
        double[] m = windowMean(n);
        return Math.hypot(offX - m[0], offY - m[1]);
    }

    /** At least CORRECTION_WAIT_MIN_FRAMES clean frames this standstill, and the correction within CONVERGED_IN of their mean. */
    public boolean isConverged() {
        double r = getResidualIn();
        return still && !Double.isNaN(r) && r <= CONVERGED_IN;
    }

    /** Converged and applied at full weight: a shot latched now gets the whole correction. */
    public boolean isCorrectionReady() {
        return isOn() && weight >= 1 && isConverged();
    }

    /** For the LaunchShot line: "vision (x, y) in, weight w, N clean frames (S this standstill), converged/NOT converged (residual r in)[, snapped]". */
    public String describeForLog() {
        if (!isOn()) return "vision OFF (" + reason + ")";
        double r = getResidualIn();
        return String.format(java.util.Locale.US, "vision (%.2f, %.2f) in, weight %.2f, %d clean frames (%d this standstill), %s (residual %s)%s",
                weight * offX, weight * offY, weight, cleanFramesSinceStart, stillCleanFrames,
                isCorrectionReady() ? "converged" : "NOT converged",
                Double.isNaN(r) ? "n/a" : String.format(java.util.Locale.US, "%.2f in", r),
                snapped ? ", snapped" : "");
    }

    /**
     * The autos' wait for the correction before a launch (one per auto). Call update() every loop once the CELL is
     * up, the launcher ready and the robot settled; it returns true once the launch may go: the correction is ready,
     * CORRECTION_WAIT_TIMEOUT_MS ran out, or the wait is skipped (WAIT_FOR_CORRECTION_IN_AUTO off, correction off,
     * no Limelight, or a blind camera after CORRECTION_WAIT_BLIND_MS). It never blocks for longer than that, and the
     * autos' READY_TIMEOUT_MS still fires anyway. reset() before each launch decision; outcome() for the log.
     */
    public static final class LaunchWait {
        private long startMs = -1;
        private String outcome = null;

        public void reset() {
            startMs = -1;
            outcome = null;
        }

        /** {@code correction} may be null (drive-only mode: no LaunchReadinessCommand). */
        public boolean update(TurretVisionCorrection correction, AllianceColors alliance, long nowMs) {
            if (outcome != null) return true;
            if (startMs < 0) startMs = nowMs;
            long waited = nowMs - startMs;
            if (!WAIT_FOR_CORRECTION_IN_AUTO) return done("skipped (WAIT_FOR_CORRECTION_IN_AUTO off)");
            if (correction == null) return done("skipped (no launch readiness command)");
            if (correction.limelight == null) return done("skipped (no Limelight)");
            if (!correction.isOn()) return done("skipped (correction off: "
                    + (correction.auto ? "ENABLED_IN_AUTO" : "ENABLED") + " false)");
            if (!correction.limelight.isConnected()) return done("skipped (Limelight not connected)");
            if (correction.isCorrectionReady()) {
                return done(String.format(java.util.Locale.US, "ready after %d ms: %s", waited, correction.describeForLog()));
            }
            if (waited >= CORRECTION_WAIT_BLIND_MS && correction.stillCleanFrames == 0) {
                long seen = correction.limelight.msSinceHiveSeen(alliance);
                if (seen < 0 || seen > CORRECTION_WAIT_BLIND_MS || correction.limelight.lastHiveTagCount(alliance) < MIN_TAGS) {
                    return done(String.format(java.util.Locale.US,
                            "skipped after %d ms (camera blind: our HIVE %s, no clean frame)", waited,
                            seen < 0 ? "never seen" : seen > CORRECTION_WAIT_BLIND_MS ? "not seen for " + seen + " ms"
                                    : "seen with only " + correction.limelight.lastHiveTagCount(alliance) + " tag(s)"));
                }
            }
            if (waited >= CORRECTION_WAIT_TIMEOUT_MS) {
                return done(String.format(java.util.Locale.US, "TIMEOUT after %d ms (CORRECTION_WAIT_TIMEOUT_MS %d, last frame: %s): %s",
                        waited, CORRECTION_WAIT_TIMEOUT_MS, correction.reason, correction.describeForLog()));
            }
            return false;
        }

        private boolean done(String why) {
            outcome = why;
            return true;
        }

        /** Still waiting (started, not done). */
        public boolean isWaiting() {
            return startMs >= 0 && outcome == null;
        }

        /** For the auto's log: the outcome, or (READY_TIMEOUT_MS fired first) how long it had waited. */
        public String outcome(long nowMs) {
            if (outcome != null) return outcome;
            if (startMs < 0) return "not started (READY_TIMEOUT_MS fired before the launcher was ready / the robot settled)";
            return "cut short by READY_TIMEOUT_MS after " + (nowMs - startMs) + " ms";
        }

        /** For the DS status line while waiting. */
        public String status(TurretVisionCorrection correction, long nowMs) {
            return "waiting for the vision correction " + (startMs < 0 ? 0 : nowMs - startMs) + " ms ("
                    + (correction == null ? "?" : correction.getStillCleanFrameCount() + "/" + windowSize()
                    + " clean frames, last: " + correction.getReason()) + ")";
        }
    }
}
