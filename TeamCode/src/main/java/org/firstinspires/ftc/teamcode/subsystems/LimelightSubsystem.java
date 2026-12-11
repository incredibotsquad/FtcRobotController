package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.common.DebugTelemetry;

import android.util.Log;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.common.HiveCell;
import org.firstinspires.ftc.teamcode.common.HiveState;
import org.firstinspires.ftc.teamcode.common.HiveTags;
import org.firstinspires.ftc.teamcode.common.TurretTracker;
import org.firstinspires.ftc.teamcode.commands.LaunchReadinessCommand;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Limelight 3A looking at the HIVE AprilTags. Since the 2026-12 rebuild the camera is MOUNTED ON THE
 * TURRET (CAMERA_ON_TURRET), so it looks wherever the turret aims (our HIVE), whatever the chassis
 * heading. Each tag's position comes back relative to the turret; it is turned into robot space with
 * the turret angle at the moment the frame was taken (TurretTracker: the servo has no feedback, so
 * this is an estimate) plus the turret axis offset (LaunchSubsystem.TURRET_AXIS_*). Tag height (up/down) doesn't
 * depend on the turret angle; positions (relocalization, aim correction) are only given for frames
 * taken with the turret standing still for TURRET_STILL_MS (isFramePoseUsable()).
 *
 * Why not Limelight's MegaTag field localization: the tags are on the CELLS and move every time a
 * HIVE TIPS, so a static field map is wrong for half the tags after the first TIP. Instead, every
 * loop this subsystem reads each tag's position in ROBOT space (Limelight does the camera-to-robot
 * transform) and:
 *  1. Classifies the tag's CELL as up or down from the tag height (about 50 in vs 36 in), and
 *     updates HiveState once a HIVE reads the same way for HIVE_CONFIRM_FRAMES frames in a row.
 *  2. Keeps the tag observations so {@link #estimateRobotPosition(double)} can work out the robot's
 *     field X/Y from the known tag positions and the odometry heading.
 *
 * Limelight setup (web UI, http://limelight.local:5801 while connected over USB):
 *  - Pipeline LL_PIPELINE: AprilTag / fiducial, family 36h11, tag size 82.55 mm (3.25 in).
 *  - Robot-space camera pose: with CAMERA_ON_TURRET, the camera's position and angle relative to the
 *    TURRET'S ROTATION AXIS on the floor, with the turret pointing straight forward
 *    (LaunchReadinessCommand.TURRET_FORWARD_POSITION). The axis' own place on the robot goes in
 *    LaunchSubsystem.TURRET_AXIS_FORWARD_IN / _LEFT_IN. It must be accurate, or tag heights and positions
 *    will be off.
 *  - No field map needed.
 *
 * Check ROBOT_SPACE_Y_IS_LEFT before trusting results: hold a tag to the robot's LEFT and look at
 * "Limelight: first tag (fwd, left, up)". "left" must be positive. If it's negative, flip the flag.
 *
 * Before it will work on the robot:
 * 1. In the Limelight web UI, set up pipeline 0 for AprilTags: family 36h11, tag size 82.55 mm. Also enter the camera's position and angle relative to the robot center on the floor. If that is off, the heights and positions will be off too.
 * 2. Name the device limelight in the Robot Controller configuration.
 * 3. Check one sign. Hold a tag to the robot's left and watch the "Limelight: first tag (fwd, left, up)" telemetry; left should be positive. I set the code up for Limelight's documented convention, but I'm not certain of it, so if left comes out negative, set ROBOT_SPACE_Y_IS_LEFT = true.
 * 4. The tag heights and Y positions in HiveTags were worked out from the manual's drawings (±1.5 in). Measure them on a real field. Tag height is also visible in that telemetry line.
 */
@Configurable
public class LimelightSubsystem extends SubsystemBase {

    public static String LIMELIGHT_NAME = "limelight";
    public static int LL_PIPELINE = 0;
    public static int POLL_RATE_HZ = 100;

    /**
     * Limelight's robot space is documented as X forward, Y right, Z up. Our frame (Pinpoint/FTCLib)
     * is X forward, Y LEFT. Leave false to negate Limelight's Y; set true if the check above shows
     * Limelight already reports +Y to the left.
     */
    public static boolean ROBOT_SPACE_Y_IS_LEFT = false;

    /**
     * true (default): the Limelight's target pose in robot space uses camera-style axes (x right,
     * y down, z forward), so forward = z, left = -x, up = -y. Verified on the robot 2026-11-19 at
     * (41.5, 8, 90 deg): tags 34-37 read within ~1 in of their field positions. false = the old
     * reading (x forward, y right/left per ROBOT_SPACE_Y_IS_LEFT, z up), which put every tag 90 deg off
     * and made the turret correction reject all frames ("tags disagree").
     * Camera pose in the Limelight UI, relative to the TURRET AXIS (measured 2026-12-06, turret mount):
     * 5.39 in (0.137 m) forward, 0 side, 325 mm (12.8 in) up, pitch +45 deg (up from level), roll / yaw 0.
     * (Old chassis mount, relative to the robot center: 5.0 in forward, 11.5 in up, pitch +40 deg.)
     */
    public static boolean ROBOT_SPACE_CAMERA_AXES = true;

    /** Camera on the turret (2026-12 rebuild). false = the old chassis-fixed camera (pose relative to the robot center). */
    public static boolean CAMERA_ON_TURRET = true;
    /** Positions only from frames taken after the turret estimate had stood still this long (servo wobble at the end of a move). */
    public static long TURRET_STILL_MS = 400; // was 150: frames during the servo's real settle made the aim correction chase itself (turret back and forth, 2026-12-07)
    /** "Still" allows this much turret motion (deg): the aim follows odometry noise by hundredths of a degree. */
    public static double TURRET_STILL_TOLERANCE_DEG = 0.5;

    /** Ignore results older than this. */
    public static long MAX_RESULT_AGE_MS = 100;
    /** Ignore tags farther than this (horizontal distance); pose error grows with range. */
    public static double MAX_TAG_DISTANCE_IN = 110;
    /** Tags within this many inches of the up/down height threshold are ambiguous and ignored. */
    public static double UP_DOWN_MARGIN_IN = 3.0;
    /** Consecutive frames a HIVE must read the same before HiveState changes (filters noise and mid-TIP frames). */
    public static int HIVE_CONFIRM_FRAMES = 3;

    /** Health check: no new frame (the Limelight's own frame timestamp not moving, or the result older than this) for this long = "no frames". */
    public static long HEALTH_FRAME_TIMEOUT_MS = 500;
    /** Health check: our HIVE counts as seen while any of its tags was in a frame this recent. */
    public static long HEALTH_HIVE_RECENT_MS = 1000;
    /** Health-change log lines during a match at most this often (the autos' "Limelight health" lines). */
    public static long HEALTH_LOG_MIN_INTERVAL_MS = 2000;

    /** Camera state for the autos' INIT line and match log (see opmodes/auto/LimelightHealth). */
    public enum Health { NOT_CONNECTED, NO_FRAMES, NO_HIVE_TAGS, OK }

    /** One usable tag sighting this frame. */
    public static class TagObservation {
        public final int id;
        public final boolean cellUp;
        /** Tag position relative to the robot center, inches (forward, left, up). */
        public final double forward, left, up;

        TagObservation(int id, boolean cellUp, double forward, double left, double up) {
            this.id = id;
            this.cellUp = cellUp;
            this.forward = forward;
            this.left = left;
            this.up = up;
        }
    }

    /** Robot position estimate from the current frame's tags. */
    public static class PositionEstimate {
        public final Translation2d position;
        public final int tagCount;
        /** Largest distance from any single tag's estimate to the average, inches. */
        public final double spreadIn;

        PositionEstimate(Translation2d position, int tagCount, double spreadIn) {
            this.position = position;
            this.tagCount = tagCount;
            this.spreadIn = spreadIn;
        }
    }

    private final Limelight3A limelight;
    private final TelemetryManager telemetry;

    private List<TagObservation> observations = Collections.emptyList();
    private long frameTimestampMs = 0;
    private LLResult latestResult = null;

    // Per-HIVE debounce: index 0 = RED, 1 = BLUE.
    private final HiveCell[] pendingUpCell = new HiveCell[2];
    private final int[] pendingCount = new int[2];

    // Per-HIVE diagnostics (index 0 = RED, 1 = BLUE): every tag of that HIVE in the last frame
    // that had any, including rejected ones, and when that frame was.
    private final String[] lastHiveView = {"never seen", "never seen"};
    private final long[] lastHiveSeenMs = new long[2];
    private String frameStatus = "no frame yet";
    /** Turret angle (deg, CCW from robot forward) used for the latest frame, and whether it stood still. */
    private double frameTurretDeg = 0;
    private boolean framePoseUsable = true;

    // Health (all times System.nanoTime() ms). Updated by periodic(), no extra hardware reads.
    private boolean connected = false;
    private double lastLlTimestamp = Double.NaN;
    private long lastNewFrameMs = 0;
    private int pipelineIndex = -1;
    private static final int MAX_FRAME_TAG_IDS = 16;
    /** Every tag ID (HIVE or not) in the last frame that had any tag, and when that was. */
    private final int[] frameTagIds = new int[MAX_FRAME_TAG_IDS];
    private int frameTagIdCount = 0;
    private long lastAnyTagMs = 0;
    /** Per HIVE (0 = RED, 1 = BLUE), from the last frame that had its tags: tag count, and the up CELL the usable ones agreed on (null = none usable or they disagreed). */
    private final int[] lastHiveTagCount = new int[2];
    private final HiveCell[] lastHiveFrameUpCell = new HiveCell[2];
    private final boolean[] lastHiveFrameConflict = new boolean[2];
    private final int[] hiveTagsThisFrame = new int[2];

    public LimelightSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.pipelineSwitch(LL_PIPELINE);
        limelight.start();
    }

    /** Tags seen in the latest fresh frame (empty if none). */
    public List<TagObservation> getObservations() {
        return observations;
    }

    /** Control Hub time (System.currentTimeMillis) of the latest frame used, or 0 if none yet. */
    public long getFrameTimestampMs() {
        return frameTimestampMs;
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    /**
     * What the camera last saw of this alliance's HIVE, for logs: each tag's height and verdict
     * (UP / DOWN / ambiguous / too far), how long ago, and the current frame status.
     */
    public String describeHive(AllianceColors alliance) {
        int i = alliance == AllianceColors.RED ? 0 : 1;
        String age = lastHiveSeenMs[i] == 0 ? ""
                : String.format(" (%d ms ago)", System.nanoTime() / 1_000_000L - lastHiveSeenMs[i]);
        return "last seen: " + lastHiveView[i] + age + "; frame now: " + frameStatus;
    }

    /**
     * Robot field X/Y from this frame's tags, using the given heading (radians, from odometry; the
     * Pinpoint IMU heading is more accurate than a single tag's orientation). Returns null if no
     * usable tags.
     *
     * For each tag: tagField = robot + R(heading) * tagRobot, so robot = tagField - R(heading) * tagRobot.
     */
    public PositionEstimate estimateRobotPosition(double headingRad) {
        return estimateRobotPosition(headingRad, null);
    }

    /**
     * Same, but only from the tags of {@code alliance}'s HIVE (null = all HIVE tags). Used by the
     * turret's vision correction, which only trusts the HIVE it is aiming at.
     */
    public PositionEstimate estimateRobotPosition(double headingRad, AllianceColors alliance) {
        if (!framePoseUsable) return null; // turret moving when the frame was taken: angle unknown
        List<TagObservation> obs = observations;
        if (alliance != null) {
            List<TagObservation> mine = new ArrayList<>();
            for (TagObservation o : obs) {
                if (HiveTags.allianceOf(o.id) == alliance) mine.add(o);
            }
            obs = mine;
        }
        if (obs.isEmpty()) return null;

        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double[] xs = new double[obs.size()];
        double[] ys = new double[obs.size()];
        double sumX = 0, sumY = 0;

        for (int i = 0; i < obs.size(); i++) {
            TagObservation o = obs.get(i);
            double tagX = HiveTags.fieldX(o.id);
            double tagY = HiveTags.fieldY(o.id, o.cellUp);
            xs[i] = tagX - (o.forward * cos - o.left * sin);
            ys[i] = tagY - (o.forward * sin + o.left * cos);
            sumX += xs[i];
            sumY += ys[i];
        }

        double meanX = sumX / obs.size();
        double meanY = sumY / obs.size();
        double spread = 0;
        for (int i = 0; i < obs.size(); i++) {
            spread = Math.max(spread, Math.hypot(xs[i] - meanX, ys[i] - meanY));
        }
        return new PositionEstimate(new Translation2d(meanX, meanY), obs.size(), spread);
    }

    /** False if the turret was moving when the latest frame was taken: no positions from it (heights still used). */
    public boolean isFramePoseUsable() {
        return framePoseUsable;
    }

    /** Turret angle (deg, CCW from robot forward) used for the latest frame. */
    public double getFrameTurretDeg() {
        return frameTurretDeg;
    }

    /** The raw Limelight result read by the last periodic() (may be null, invalid or stale). For test OpModes. */
    public LLResult getLatestResult() {
        return latestResult;
    }

    // ---------------------------------------------------------------- health

    /** Cheap (no allocation): what state the camera is in for this alliance's HIVE. */
    public Health health(AllianceColors alliance) {
        if (!connected) return Health.NOT_CONNECTED;
        long now = System.nanoTime() / 1_000_000L;
        if (lastNewFrameMs == 0 || now - lastNewFrameMs > HEALTH_FRAME_TIMEOUT_MS) return Health.NO_FRAMES;
        long seen = lastHiveSeenMs[alliance == AllianceColors.RED ? 0 : 1];
        if (seen == 0 || now - seen > HEALTH_HIVE_RECENT_MS) return Health.NO_HIVE_TAGS;
        return Health.OK;
    }

    /** ms since the Limelight last delivered a new frame, or -1 if never. */
    public long msSinceNewFrame() {
        return lastNewFrameMs == 0 ? -1 : System.nanoTime() / 1_000_000L - lastNewFrameMs;
    }

    /** ms since a frame had any tag of this HIVE (including too far / ambiguous ones), or -1 if never. */
    public long msSinceHiveSeen(AllianceColors alliance) {
        long seen = lastHiveSeenMs[alliance == AllianceColors.RED ? 0 : 1];
        return seen == 0 ? -1 : System.nanoTime() / 1_000_000L - seen;
    }

    /** Tags of this HIVE in the last frame that had any. */
    public int lastHiveTagCount(AllianceColors alliance) {
        return lastHiveTagCount[alliance == AllianceColors.RED ? 0 : 1];
    }

    /** Up CELL the usable tags of that frame agreed on, or null (none usable, or they disagreed: see {@link #lastHiveFrameConflict}). */
    public HiveCell lastHiveFrameUpCell(AllianceColors alliance) {
        return lastHiveFrameUpCell[alliance == AllianceColors.RED ? 0 : 1];
    }

    public boolean lastHiveFrameConflict(AllianceColors alliance) {
        return lastHiveFrameConflict[alliance == AllianceColors.RED ? 0 : 1];
    }

    /** ms since a frame had any tag at all, or -1 if never. */
    public long msSinceAnyTag() {
        return lastAnyTagMs == 0 ? -1 : System.nanoTime() / 1_000_000L - lastAnyTagMs;
    }

    /** The tag IDs of the last frame that had any tag, e.g. "20, 24", or "" if none yet. */
    public String lastTagIdsText() {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < frameTagIdCount; k++) {
            if (k > 0) b.append(", ");
            b.append(frameTagIds[k]);
        }
        return b.toString();
    }

    /** Pipeline index the Limelight reports running, or -1 before the first result. */
    public int getPipelineIndex() {
        return pipelineIndex;
    }

    /** Raw result age (ms, SDK staleness), or -1 if no result. */
    public long resultStalenessMs() {
        return latestResult == null ? -1 : latestResult.getStaleness();
    }

    /** Health bookkeeping for the latest result: is it a new frame (the Limelight's frame timestamp moved). */
    private void trackFrames(LLResult result, long now) {
        if (result == null || result.getStaleness() > HEALTH_FRAME_TIMEOUT_MS) return;
        double ts = result.getTimestamp();
        // ts 0 = not reported: then only the result's age counts.
        if (ts == 0 || ts != lastLlTimestamp) {
            lastLlTimestamp = ts;
            lastNewFrameMs = now;
        }
        pipelineIndex = result.getPipelineIndex();
    }

    @Override
    public void periodic() {
        long nowMs = System.nanoTime() / 1_000_000L;
        connected = limelight.isConnected();
        LLResult result = limelight.getLatestResult();
        latestResult = result;
        trackFrames(result, nowMs);
        if (result == null || !result.isValid() || result.getStaleness() > MAX_RESULT_AGE_MS) {
            frameStatus = !isConnected() ? "NOT CONNECTED" : result == null ? "no result"
                    : !result.isValid() ? "invalid (no targets)" : "stale " + result.getStaleness() + " ms";
            observations = Collections.emptyList();
            if (DebugTelemetry.ENABLED) telemetry.addData("Limelight: tags", isConnected() ? "none" : "NOT CONNECTED");
            return;
        }

        double threshold = HiveTags.upDownThresholdZ();
        // Turret angle when the frame was taken (CAMERA_ON_TURRET).
        double cosT = 1, sinT = 0, axisF = 0, axisL = 0;
        if (CAMERA_ON_TURRET) {
            long nowNs = System.nanoTime() / 1_000_000L;
            long captureMs = nowNs - result.getStaleness()
                    - Math.round(result.getCaptureLatency() + result.getTargetingLatency());
            frameTurretDeg = TurretTracker.angleDegAt(captureMs);
            framePoseUsable = TurretTracker.stillBetween(captureMs - TURRET_STILL_MS, captureMs,
                    TURRET_STILL_TOLERANCE_DEG * Math.abs(LaunchReadinessCommand.turretPositionPerDegree()));
            double t = Math.toRadians(frameTurretDeg);
            cosT = Math.cos(t);
            sinT = Math.sin(t);
            axisF = LaunchSubsystem.TURRET_AXIS_FORWARD_IN;
            axisL = LaunchSubsystem.TURRET_AXIS_LEFT_IN;
        } else {
            frameTurretDeg = 0;
            framePoseUsable = true;
        }
        List<TagObservation> fresh = new ArrayList<>();
        // Up/down votes per HIVE this frame: [alliance][0 = AUDIENCE up, 1 = FAR up]
        int[][] votes = new int[2][2];
        StringBuilder[] view = {new StringBuilder(), new StringBuilder()};
        int hiveTags = 0;
        hiveTagsThisFrame[0] = 0;
        hiveTagsThisFrame[1] = 0;
        int idCount = 0;

        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (idCount < MAX_FRAME_TAG_IDS) frameTagIds[idCount] = id;
            idCount++;
            if (!HiveTags.isHiveTag(id)) continue;
            hiveTags++;
            hiveTagsThisFrame[HiveTags.allianceOf(id) == AllianceColors.RED ? 0 : 1]++;

            Position p = f.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.INCH);
            double forward, left, up;
            if (ROBOT_SPACE_CAMERA_AXES) {
                // Measured 2026-11-19: the target pose in robot space comes back with camera-style axes
                // (x right, y down, z forward), shifted to the robot center.
                forward = p.z;
                left = -p.x;
                up = -p.y;
            } else {
                forward = p.x;
                left = ROBOT_SPACE_Y_IS_LEFT ? p.y : -p.y;
                up = p.z;
            }
            if (CAMERA_ON_TURRET) {
                // Turret frame -> robot frame: rotate by the turret angle, then add the axis offset.
                double f0 = forward, l0 = left;
                forward = axisF + f0 * cosT - l0 * sinT;
                left = axisL + f0 * sinT + l0 * cosT;
            }
            double dist = Math.hypot(forward, left);

            String verdict = dist > MAX_TAG_DISTANCE_IN ? "too far"
                    : Math.abs(up - threshold) < UP_DOWN_MARGIN_IN ? "ambiguous"
                    : up > threshold ? "UP" : "DOWN";
            StringBuilder v = view[HiveTags.allianceOf(id) == AllianceColors.RED ? 0 : 1];
            if (v.length() > 0) v.append(", ");
            v.append(String.format("%d %s z%.1f d%.0f %s", id, HiveTags.cellOf(id), up, dist, verdict));

            if (dist > MAX_TAG_DISTANCE_IN) continue;
            if (Math.abs(up - threshold) < UP_DOWN_MARGIN_IN) continue; // ambiguous, e.g. mid-TIP

            boolean cellUp = up > threshold;
            fresh.add(new TagObservation(id, cellUp, forward, left, up));

            HiveCell cell = HiveTags.cellOf(id);
            HiveCell upCell = cellUp ? cell : HiveState.other(cell);
            votes[HiveTags.allianceOf(id) == AllianceColors.RED ? 0 : 1][upCell == HiveCell.AUDIENCE ? 0 : 1]++;
        }

        observations = fresh;
        frameTimestampMs = result.getControlHubTimeStamp();
        frameStatus = hiveTags + " HIVE tag(s), threshold z" + round1(threshold)
                + (CAMERA_ON_TURRET ? ", turret " + Math.round(frameTurretDeg) + " deg" + (framePoseUsable ? "" : " MOVING") : "");
        long now = nowMs;
        if (idCount > 0) {
            frameTagIdCount = Math.min(idCount, MAX_FRAME_TAG_IDS);
            lastAnyTagMs = now;
        }
        for (int i = 0; i < 2; i++) {
            if (view[i].length() > 0) {
                lastHiveView[i] = view[i].toString();
                lastHiveSeenMs[i] = now;
                lastHiveTagCount[i] = hiveTagsThisFrame[i];
                lastHiveFrameConflict[i] = votes[i][0] > 0 && votes[i][1] > 0;
                lastHiveFrameUpCell[i] = lastHiveFrameConflict[i] ? null
                        : votes[i][0] > 0 ? HiveCell.AUDIENCE : votes[i][1] > 0 ? HiveCell.FAR : null;
            }
        }

        updateHiveState(AllianceColors.RED, votes[0]);
        updateHiveState(AllianceColors.BLUE, votes[1]);

        if (DebugTelemetry.ENABLED) telemetry.addData("Limelight: tags", fresh.size());
        if (!fresh.isEmpty()) {
            TagObservation n = fresh.get(0);
            if (DebugTelemetry.ENABLED) telemetry.addData("Limelight: first tag (fwd, left, up)",
                    n.id + ": " + round1(n.forward) + ", " + round1(n.left) + ", " + round1(n.up));
        }
        if (DebugTelemetry.ENABLED) telemetry.addData("Limelight: up CELL red / blue",
                HiveState.getUpCell(AllianceColors.RED) + " / " + HiveState.getUpCell(AllianceColors.BLUE));
    }

    /** votes[0] = tags saying AUDIENCE is up, votes[1] = FAR is up. Ignores frames where tags disagree. */
    private void updateHiveState(AllianceColors alliance, int[] votes) {
        int i = alliance == AllianceColors.RED ? 0 : 1;
        if (votes[0] == 0 && votes[1] == 0) return;   // HIVE not seen: keep the debounce as is
        if (votes[0] > 0 && votes[1] > 0) {           // conflicting tags: likely mid-TIP
            pendingCount[i] = 0;
            return;
        }

        HiveCell seenUp = votes[0] > 0 ? HiveCell.AUDIENCE : HiveCell.FAR;
        if (seenUp == pendingUpCell[i]) {
            pendingCount[i]++;
        } else {
            pendingUpCell[i] = seenUp;
            pendingCount[i] = 1;
        }

        if (pendingCount[i] >= HIVE_CONFIRM_FRAMES) {
            if (HiveState.getUpCell(alliance) != seenUp) {
                Log.i("LimelightSubsystem", alliance + " HIVE: " + seenUp + " CELL is now up");
            }
            HiveState.setUpCell(alliance, seenUp, System.nanoTime() / 1_000_000L);
        }
    }

    private static double round1(double v) {
        return Math.round(v * 10) / 10.0;
    }
}
