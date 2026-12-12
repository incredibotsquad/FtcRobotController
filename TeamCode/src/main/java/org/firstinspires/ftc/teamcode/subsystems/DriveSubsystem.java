package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.common.DebugTelemetry;

import android.util.Log;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;
import java.util.Map;

/**
 * Drivetrain, run entirely through Pedro Pathing's {@link Follower}.
 *
 * The Follower is the single owner of the drive motors AND the Pinpoint (its PinpointLocalizer,
 * configured in pedro/Constants). OdometrySubsystem reads the pose from here instead of talking to
 * the Pinpoint itself. periodic() calls follower.update() every loop, which reads the Pinpoint and
 * drives the motors for the current mode:
 *   IDLE   - motors at 0 (the state after construction, so nothing moves during INIT)
 *   MANUAL - driver powers from {@link #drive(double, double, double)}
 *   HOLD   - closed-loop hold of a fixed pose (launch hold, below)
 *   FOLLOW - following a path (autonomous)
 *
 * Launch hold: while a launch runs, LaunchBallsCommand calls requestLaunchHold(). DriveRobotCommand
 * then holds the robot's pose with Pedro's hold controller so defenders can't shove it off target,
 * and releases it if the driver moves a stick (breakout). LAUNCH_HOLD_ENABLED = false turns the
 * feature off immediately, including mid-hold, and leaves the driver in manual control.
 *
 * Hold power cap: while the launch hold is active, every drive wheel's power is limited to
 * HOLD_MAX_POWER (see {@link CappedDrivetrain}). Pushing against a defender at full power stalls all
 * four drive motors (~25 A from the battery measured), which helps blow the 20 A main fuse.
 *
 * Hold current cutoff: if the 4 drive motors together draw more than HOLD_CUTOFF_AMPS for
 * HOLD_CUTOFF_MS during the launch hold, the hold is dropped for the rest of that launch (motors to 0,
 * driver back in manual control), the same as a stick breakout. Logged with tag "DriveSubsystem".
 */
@Configurable
public class DriveSubsystem extends SubsystemBase {

    /** Master switch for the launch hold. false = always manual driving. Live in Panels. */
    public static boolean LAUNCH_HOLD_ENABLED = false; // off by default since 2026-11-18

    /**
     * Max drive wheel power (0-1) while the launch hold is active. 1.0 = no cap. Lower = less current
     * when a defender pushes, but the robot gets pushed off its spot more easily. Live in Panels.
     */
    public static double HOLD_MAX_POWER = 0.5;

    /**
     * Drop the launch hold when the 4 drive motors together draw more than this many amps. 0 = off.
     * Live in Panels.
     *
     * This is MOTOR current, not battery current:
     *  - Motor current = current through each motor's own wires, read at its hub port
     *    (DcMotorEx.getCurrent; Pedro's Mecanum.currentAmps() adds up the 4 drive motors). It says how
     *    hard the motors are pushing: more current = more torque. PowerLog prints it per motor
     *    ("frontLeftMotor 6.5 A"); this setting compares against frontLeft + frontRight + backLeft + backRight.
     *  - Hub (battery) current = what the battery feeds into each hub (LynxModule.getCurrent). PowerLog
     *    prints it as "Control Hub ... A", "Expansion Hub 2 ... A" and "hubs total". The 20 A main fuse
     *    only sees this one.
     *
     * Battery current is about (motor power x motor current). At part power the motor driver connects
     * the battery only part of the time, while the motor's current keeps flowing through the driver the
     * whole time, so the battery gives less than the motors read. Measured on our robot:
     *  - holding at low power after a push: motors 6.1 A, battery 1.4 A
     *  - hard push at full power (1.0): motors ~28 A, battery ~26 A
     *
     * With HOLD_MAX_POWER = 0.5 the battery gives about half of this number:
     *  7 A -> ~3.5 A battery, 10 A -> ~5 A, 14 A -> ~7 A.
     * Launch budget for the 20 A fuse: flywheel recovering ~6-8 A + transfer ~2 A + hubs/servos/Limelight
     * ~1 A = ~10-11 A, leaving ~9 A of battery current for the drive.
     * If HOLD_MAX_POWER goes up, the battery share goes up too (at 1.0 it is about the full number), so
     * lower this cutoff when raising the cap.
     */
    public static double HOLD_CUTOFF_AMPS = 14.0;

    /**
     * How long the current must stay above HOLD_CUTOFF_AMPS before the hold is dropped.
     * 0 = drop on the first reading over the limit (one loop, ~10-20 ms, is the fastest software can react).
     */
    public static double HOLD_CUTOFF_MS = 0;

    /**
     * TeleOp drive power scale (0-1) for forward/strafe. 1.0 = unchanged. Scales the final wheel powers:
     * {@link #drive} first normalizes the stick command the way Pedro's Mecanum does (largest wheel at
     * most 1.0), then scales it, so full stick in any direction gives wheel power = this value. (Scaling
     * the raw sticks instead would do nothing for e.g. forward + strafe at full stick, because Mecanum
     * only normalizes when a wheel goes over 1.0.) Lower = slower top speed and softer stops (less
     * tipping). Manual driving only: the launch hold and path following are not affected. Live in Panels.
     */
    public static double DRIVE_POWER_SCALE = 1.0;

    /** Same as DRIVE_POWER_SCALE for the turn (rotation) part of the TeleOp command. 1.0 = unchanged. */
    public static double TURN_POWER_SCALE = 1.0;

    /**
     * TeleOp slew-rate limit on the forward/strafe/turn powers, in power units per second (after the
     * scales above). 0 = off. E.g. 3.0 = 0 to full (or full to 0) in at least 0.33 s. Limits how hard
     * the robot accelerates and, more importantly, how hard it stops when the sticks are released
     * (Pedro's Mecanum brakes the motors at 0 power in manual mode), which is what tips it over.
     * The stop is delayed by up to 1/rate seconds. Live in Panels.
     */
    public static double DRIVE_SLEW_RATE_PER_S = 4; // 2026-12-10 (was 0 = off): full power to stop in at least 0.25 s

    /**
     * Autonomous speed scale (0-1): caps every path's target speed at this fraction of the drive's
     * max achievable velocity (Foresight's maxPathSpeed), applied at the start of every auto
     * (applyAutoPathLimits). 1.0 = no cap (unchanged). A speed cap, not a power cap: Pedro has no max-power
     * setting, and corrections, braking and the end-of-path hold still use full power. Paths that
     * already have a slower speed keep the lower of the two. Set before START (in INIT).
     */
    public static double AUTO_DRIVE_SPEED_SCALE = 1.0;

    /*
     * Autonomous acceleration / deceleration limits (Foresight's maxAccelerationConstraint /
     * maxDecelerationConstraint, in/s^2; 0 = off = Constraint.NONE, which is +Infinity), applied at START
     * of every auto with AUTO_DRIVE_SPEED_SCALE (applyAutoPathLimits) and reset to NONE at the start and
     * end of every auto (resetAutoPathLimits), so they never stay in the shared static
     * Constants.foresightConfig. Only path following reads them (Foresight's coast phase): TeleOp's
     * manual driving and the launch hold (follower.hold) don't, so TeleOp is not affected either way.
     * What Pedro 3.0.2 does with them (from its bytecode, 2026-12-11):
     * AUTO_MAX_DECEL_IN_PER_S2 is for EVERY path; off since 2026-12-12 (was 60: the auto got much slower,
     * start -> GARDEN approach 38 in 1.10 s -> 2.08 s). Only long forward paths get a limit now, per path
     * (AUTO_LONG_PATH_* below).
     *  - decel: the coast phase's target speed is capped at sqrt(2 * decel * d), d = the path SEGMENT's
     *    remaining length after a predicted coast; once that is below top speed, the power drops from
     *    1.0 to the feedforward for the speed that would coast (naturalForwardDeceleration, ~33 in/s^2)
     *    to the segment end, then to 0. Off (NONE), the robot runs at full power until its predicted
     *    braking distance reaches the end and then brakes (reverse power up to maxBrakingPower 0.2):
     *    from ~80 in/s that stop takes ~24 in (~140 in/s^2), which with a turn tipped the robot.
     *    So any value turns on "coast to the end" (about the natural ~33 in/s^2, never harder); the
     *    value sets how early full power ends (82^2 / (2 * decel) of predicted remaining: 56 in at 60).
     *    It works per segment, so a THROUGH crossing (3 segments) also coasts into each lane waypoint
     *    before moving on to the next segment (slower there, gentler).
     *  - accel: the target speed is capped at the MEASURED speed + accel * dt each loop. With Foresight's
     *    feedforward-only coast controller that adds only ~0.02 power per loop, so the robot would barely
     *    speed up (it could crawl or not start). Off by default; test on blocks before using it.
     */
    public static double AUTO_MAX_DECEL_IN_PER_S2 = 0; // 2026-12-12 (was 60 for every path): off, see AUTO_LONG_PATH_*
    public static double AUTO_MAX_ACCEL_IN_PER_S2 = 0; // asked for 80; off because of the crawl above

    /*
     * Long-path deceleration limit (2026-12-12): a forward run at top speed (~80 in/s), e.g. THROUGH from the
     * LEFT side back to the alliance-wall FLOWER, lifted the back wheels in the full-power-then-brake stop;
     * backward (RIGHT -> LEFT THROUGH) was fine. So only a long path that ends driving forward gets
     * Foresight's maxDecelerationConstraint (AUTO_LONG_PATH_DECEL_IN_PER_S2, "coast to the end", see above);
     * every other path keeps AUTO_MAX_DECEL_IN_PER_S2 (off) and stays fast. Decided per path when an auto
     * starts it (longPathDecel): long = total length >= AUTO_LONG_PATH_MIN_IN; forward = at the end of the
     * last segment the robot's heading is within AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG of the direction of
     * travel (AUTO_LONG_PATH_FORWARD_ONLY; false = any direction); not on speed-capped paths (drive-ins).
     * Applied as a Pedro path Modifier on the path's segments (Path.with), so Pedro's PathTracker sets it
     * when that segment starts and puts the previous value back when the segment / path ends (end-of-path
     * hold) or when the auto starts another path / a hold (Follower.clearState -> PathTracker.release):
     * nothing is left for the hold or the next path. Foresight reads the value every loop (coast()).
     * Which segments: Foresight caps the speed by the CURRENT segment's remaining length, so a limit on only
     * the last segment of a THROUGH crossing (~30-40 in) starts too late: the robot enters it at ~80 in/s,
     * coasts ~10 in and still brakes hard from ~75 in/s. The limit therefore covers the last segment plus
     * the ones before it until at least AUTO_LONG_PATH_DECEL_SPAN_IN of path is covered (100 ~ the 103 in
     * the robot coasts from top speed: 82^2 / (2 * 32.6)); 0 = the last segment only. A one-segment path
     * gets it on the whole path. With 100, THROUGH LEFT -> alliance-wall FLOWER (32 + 80 + 39 in) gets it on
     * the lane and the last segment (it coasts down in the lane to the second waypoint, ~0 there, then the
     * last 39 in gently); the first segment stays unlimited. Logged once per path.
     * Default 60 in: every move within one side of the field is under 61 in (the forward ones under 51 in,
     * e.g. start -> GARDEN approach 38 in, which stops fine), every move across the HIVE is 67 in or more.
     */
    public static double AUTO_LONG_PATH_DECEL_IN_PER_S2 = 60; // 0 = off
    public static double AUTO_LONG_PATH_MIN_IN = 60;
    public static boolean AUTO_LONG_PATH_FORWARD_ONLY = true;
    public static double AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG = 45;
    public static double AUTO_LONG_PATH_DECEL_SPAN_IN = 100;
    /**
     * Foresight's brakeAggression (default 1.0 = unchanged) during autos. Pedro 3.0.2 divides the
     * remaining distance by it when it computes the braking command (> 1 = a smaller command, < 1 = a
     * larger one); it doesn't change when braking starts, and the reverse power stays capped at
     * maxBrakingPower (0.2). Must be > 0 (0 or less = 1.0).
     */
    public static double AUTO_BRAKE_AGGRESSION = 1.0;

    /** Below these speeds the robot counts as stationary (used to gate Limelight relocalization). */
    public static double STATIONARY_SPEED_IN_PER_SEC = 1.0;
    public static double STATIONARY_TURN_RAD_PER_SEC = 0.1;

    private final Follower follower;
    private final CappedDrivetrain cappedDrivetrain;
    private final TelemetryManager telemetry;

    private boolean launchHoldRequested = false;
    private boolean launchHoldBrokenOut = false;

    private long holdOverCurrentSinceNs = -1;
    private double lastHoldAmps = 0;

    /** Last manual powers sent (after scaling and slew limiting), for the slew limit. */
    private double lastForward = 0, lastStrafe = 0, lastTurn = 0;
    private long lastDriveNs = -1;

    public DriveSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;
        // Constants.create builds the Mecanum drivetrain + PinpointLocalizer (resets the Pinpoint, ~0.5 s).
        // The Mecanum is wrapped so its power can be capped during the launch hold.
        final CappedDrivetrain[] wrapped = new CappedDrivetrain[1];
        follower = Constants.create(hardwareMap, d -> wrapped[0] = new CappedDrivetrain(d));
        cappedDrivetrain = wrapped[0];
    }

    /** For autonomous path following. */
    public Follower getFollower() {
        return follower;
    }

    // ---------------------------------------------------------------- manual driving

    /**
     * Robot-centric driver control. Pedro convention, powers in [-1, 1]:
     * forward = +front, strafe = +LEFT, turn = +counter-clockwise.
     * Ignored while a launch hold is active. Applies DRIVE_POWER_SCALE / TURN_POWER_SCALE (after
     * normalizing like Pedro's Mecanum, so the scale reaches the wheels) and DRIVE_SLEW_RATE_PER_S.
     */
    public void drive(double forward, double strafe, double turn) {
        // Normalize so the largest wheel power is at most 1.0 (same as Mecanum.applyDrive), then scale.
        double largestWheel = Math.max(Math.max(Math.abs(forward - strafe - turn), Math.abs(forward + strafe + turn)),
                Math.max(Math.abs(forward + strafe - turn), Math.abs(forward - strafe + turn)));
        double n = Math.max(1.0, largestWheel);
        double driveScale = clamp01(DRIVE_POWER_SCALE);
        double turnScale = clamp01(TURN_POWER_SCALE);
        forward = forward / n * driveScale;
        strafe = strafe / n * driveScale;
        turn = turn / n * turnScale;

        long now = System.nanoTime();
        if (DRIVE_SLEW_RATE_PER_S > 0) {
            // Start from 0 after a hold / path / idle or a gap in manual driving (the robot wasn't
            // being driven with the last powers).
            if (!follower.manual() || lastDriveNs < 0 || now - lastDriveNs > 200_000_000L) {
                lastForward = lastStrafe = lastTurn = 0;
                lastDriveNs = now;
            }
            double maxStep = DRIVE_SLEW_RATE_PER_S * (now - lastDriveNs) / 1e9;
            forward = slew(lastForward, forward, maxStep);
            strafe = slew(lastStrafe, strafe, maxStep);
            turn = slew(lastTurn, turn, maxStep);
        }
        lastForward = forward;
        lastStrafe = strafe;
        lastTurn = turn;
        lastDriveNs = now;

        follower.manual(forward, strafe, turn);
    }

    private static double slew(double from, double to, double maxStep) {
        return from + Math.max(-maxStep, Math.min(maxStep, to - from));
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** AUTO_DRIVE_SPEED_SCALE clamped to 0-1. */
    public static double autoSpeedScale() {
        return clamp01(AUTO_DRIVE_SPEED_SCALE);
    }

    /** Value for Foresight's global maxPathSpeed at the start of an auto: NONE unless AUTO_DRIVE_SPEED_SCALE < 1. */
    public static double autoMaxPathSpeed() {
        double s = autoSpeedScale();
        return s >= 1.0 ? com.pedropathing.algorithm.ForesightConfig.Constraint.NONE : s;
    }

    private static double constraintOrNone(double v) {
        return v > 0 ? v : ForesightConfig.Constraint.NONE;
    }

    /**
     * At START of an auto: Foresight's global maxPathSpeed (AUTO_DRIVE_SPEED_SCALE), accel / decel
     * limits and brakeAggression from the settings above. Undo with resetAutoPathLimits().
     */
    public static void applyAutoPathLimits() {
        ForesightConfig c = Constants.foresightConfig;
        c.maxPathSpeed.set(autoMaxPathSpeed());
        c.maxAccelerationConstraint.set(constraintOrNone(AUTO_MAX_ACCEL_IN_PER_S2));
        c.maxDecelerationConstraint.set(constraintOrNone(AUTO_MAX_DECEL_IN_PER_S2));
        c.brakeAggression.set(AUTO_BRAKE_AGGRESSION > 0 ? AUTO_BRAKE_AGGRESSION : 1.0);
    }

    /**
     * Pedro's defaults (NONE / NONE / NONE / 1.0) back in the shared static Constants.foresightConfig:
     * called at the start of every auto (also clears a slow path's cap left over from a run stopped
     * mid-path) and when it ends, so TeleOp and the tuning OpModes never get an auto's limits.
     */
    public static void resetAutoPathLimits() {
        ForesightConfig c = Constants.foresightConfig;
        c.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        c.maxAccelerationConstraint.set(ForesightConfig.Constraint.NONE);
        c.maxDecelerationConstraint.set(ForesightConfig.Constraint.NONE);
        c.brakeAggression.set(1.0);
    }

    /** For each auto's START log line: the values applyAutoPathLimits() set. */
    public static String autoPathLimitsLabel() {
        ForesightConfig c = Constants.foresightConfig;
        return String.format("drive limits: speed scale %.2f, max accel %s, max decel %s, brake aggression %.2f",
                autoSpeedScale(), inPerS2(c.maxAccelerationConstraint.get()), inPerS2(c.maxDecelerationConstraint.get()),
                c.brakeAggression.get())
                + String.format(", long-path decel %s (from %.0f in, %s, over the last %.0f in)",
                inPerS2(constraintOrNone(AUTO_LONG_PATH_DECEL_IN_PER_S2)), AUTO_LONG_PATH_MIN_IN,
                AUTO_LONG_PATH_FORWARD_ONLY ? String.format("forward only, %.0f deg", AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG) : "any direction",
                AUTO_LONG_PATH_DECEL_SPAN_IN);
    }

    /** The AUTO_LONG_PATH_* decision for one path (longPathDecel). */
    public static final class LongPathDecel {
        /** Index of the first segment that gets the limit (it runs to the last one); -1 = not applied. */
        public final int firstSegment;
        /** For the path's log line. */
        public final String label;
        private final double decel;

        private LongPathDecel(int firstSegment, double decel, String label) {
            this.firstSegment = firstSegment;
            this.decel = decel;
            this.label = label;
        }

        public boolean applied() {
            return firstSegment >= 0;
        }

        /** A one-segment path with the limit while it runs (unchanged when not applied). */
        public Path applyTo(Path path) {
            if (firstSegment > 0) throw new IllegalStateException("multi-segment limit: use applyToPiece on each piece");
            return firstSegment == 0 ? path.with(Constants.foresightConfig.maxDecelerationConstraint.at(decel)) : path;
        }

        /** Piece {@code index} of a compound path, with the limit if it is one of the limited segments. */
        public Path applyToPiece(Path piece, int index) {
            return applied() && index >= firstSegment
                    ? piece.with(Constants.foresightConfig.maxDecelerationConstraint.at(decel)) : piece;
        }
    }

    /**
     * Should this auto path get the long-path deceleration limit (AUTO_LONG_PATH_*), and on which
     * segments? {@code path} must already have its final heading interpolation (the end heading is read
     * from it). {@code speedCapped}: the path has its own slower speed (drive-ins), never limited.
     */
    public static LongPathDecel longPathDecel(Path path, boolean speedCapped) {
        double decel = AUTO_LONG_PATH_DECEL_IN_PER_S2;
        if (decel <= 0) return new LongPathDecel(-1, 0, "long-path decel: off (AUTO_LONG_PATH_DECEL_IN_PER_S2 0)");
        if (speedCapped) return new LongPathDecel(-1, 0, "long-path decel: no (speed-capped path)");
        List<PathSegment> segs = path.getSegments();
        int n = segs.size();
        double[] len = new double[n];
        double total = 0;
        for (int i = 0; i < n; i++) {
            len[i] = segs.get(i).curve.length();
            total += len[i];
        }
        PathSegment last = segs.get(n - 1);
        double travel = last.curve.tangent(1.0).theta();
        double heading = last.heading(1.0);
        double apartDeg = Math.abs(Math.toDegrees(Math.atan2(Math.sin(heading - travel), Math.cos(heading - travel))));
        String dir = String.format("travel %.0f°, heading %.0f°, %.0f° apart", wrapDeg(travel), wrapDeg(heading), apartDeg);
        if (total < AUTO_LONG_PATH_MIN_IN) {
            return new LongPathDecel(-1, 0, String.format("long-path decel: no (%.0f in < %.0f in)", total, AUTO_LONG_PATH_MIN_IN));
        }
        boolean forward = apartDeg <= AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG;
        if (AUTO_LONG_PATH_FORWARD_ONLY && !forward) {
            return new LongPathDecel(-1, 0, String.format("long-path decel: no (%.0f in, not forward at the end: %s > %.0f°)",
                    total, dir, AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG));
        }
        int first = n - 1;
        double covered = len[n - 1];
        while (first > 0 && covered < AUTO_LONG_PATH_DECEL_SPAN_IN) {
            first--;
            covered += len[first];
        }
        String where = n == 1 ? "the whole path"
                : first == n - 1 ? String.format("segment %d/%d", n, n)
                : String.format("segments %d-%d/%d", first + 1, n, n);
        return new LongPathDecel(first, decel, String.format("long-path decel: %.0f in/s^2 on %s (last %.0f of %.0f in; %.0f in >= %.0f in, %s, %s)",
                decel, where, covered, total, total, AUTO_LONG_PATH_MIN_IN, forward ? "forward" : "not forward, any direction allowed", dir));
    }

    private static double wrapDeg(double rad) {
        double d = Math.toDegrees(Math.atan2(Math.sin(rad), Math.cos(rad)));
        return d < 0 ? d + 360 : d;
    }

    private static String inPerS2(double v) {
        return Double.isInfinite(v) ? "off" : String.format("%.0f in/s^2", v);
    }

    // ---------------------------------------------------------------- launch hold

    /** Called by LaunchBallsCommand when a launch starts. The hold engages once the sticks are centered. */
    public void requestLaunchHold() {
        launchHoldRequested = true;
        launchHoldBrokenOut = false;
    }

    /** Called by LaunchBallsCommand when the launch ends. Returns to manual control. */
    public void releaseLaunchHold() {
        launchHoldRequested = false;
        launchHoldBrokenOut = false;
        if (follower.holding()) {
            follower.manual(0, 0, 0);
        }
    }

    /** The driver moved a stick during the hold: stay manual for the rest of this launch. */
    public void breakOutOfLaunchHold() {
        if (follower.holding()) {
            Log.i("DriveSubsystem", "Driver broke out of launch hold");
        }
        launchHoldBrokenOut = true;
        follower.manual(0, 0, 0);
    }

    /** True when DriveRobotCommand should be holding instead of driving manually. */
    public boolean shouldHoldForLaunch() {
        return LAUNCH_HOLD_ENABLED && launchHoldRequested && !launchHoldBrokenOut;
    }

    public boolean isHolding() {
        return follower.holding();
    }

    /** Pedro is following a path (not holding, idle or manual). */
    public boolean isFollowingPath() {
        return follower.following();
    }

    /** Starts holding the current pose (no-op if already holding). */
    public void holdCurrentPose() {
        if (!follower.holding()) {
            Pose pose = follower.pose();
            Log.i("DriveSubsystem", "Launch hold engaged at " + pose);
            follower.hold(pose);
        }
    }

    // ---------------------------------------------------------------- pose / motion

    /** Current pose from the Pinpoint (Pedro frame: inches, heading radians). */
    public Pose getPose() {
        return follower.pose();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
        // A held pose from before the reset would make the robot drive to the old coordinates.
        if (follower.holding()) {
            follower.hold(pose);
        }
    }

    public Velocity getVelocity() {
        return follower.velocity();
    }

    /** Used to gate Limelight relocalization. */
    public boolean isEffectivelyStationary() {
        Velocity v = follower.velocity();
        return v.linSpeed() < STATIONARY_SPEED_IN_PER_SEC && Math.abs(v.omega) < STATIONARY_TURN_RAD_PER_SEC;
    }

    @Override
    public void periodic() {
        checkHoldCurrent();

        // Cap only while actually holding for a launch; path following and manual driving stay at full power.
        boolean capHold = shouldHoldForLaunch() && follower.holding();
        cappedDrivetrain.setMaxPower(capHold ? HOLD_MAX_POWER : 1.0);

        follower.update();

        if (org.firstinspires.ftc.teamcode.Incredibot.DRIVE_ONLY_MODE) {
            if (DebugTelemetry.ENABLED) telemetry.addData("MODE", "DRIVE ONLY (turret locked at mid; intake, launcher, gate, Limelight off)");
        }

        if (DebugTelemetry.ENABLED) telemetry.addData("Drive: mode", follower.mode()
                + (shouldHoldForLaunch() ? " (launch hold)" : launchHoldBrokenOut ? " (broke out)" : ""));
        if (DebugTelemetry.ENABLED) telemetry.addData("Drive: max power", cappedDrivetrain.getMaxPower());
        if (DebugTelemetry.ENABLED) telemetry.addData("Drive: hold amps", String.format("%.1f", lastHoldAmps));
    }

    /**
     * During the launch hold, reads the drive motor current (4 extra hub reads per loop, only while
     * holding) and drops the hold if it stays above HOLD_CUTOFF_AMPS for HOLD_CUTOFF_MS.
     */
    private void checkHoldCurrent() {
        if (HOLD_CUTOFF_AMPS <= 0 || !shouldHoldForLaunch() || !follower.holding()) {
            holdOverCurrentSinceNs = -1;
            lastHoldAmps = 0;
            return;
        }
        double amps = cappedDrivetrain.currentAmps();
        lastHoldAmps = amps;
        if (Double.isNaN(amps) || amps <= HOLD_CUTOFF_AMPS) {
            holdOverCurrentSinceNs = -1;
            return;
        }
        long now = System.nanoTime();
        if (holdOverCurrentSinceNs < 0) {
            holdOverCurrentSinceNs = now;
        }
        double overMs = (now - holdOverCurrentSinceNs) / 1e6;
        if (overMs >= HOLD_CUTOFF_MS) {
            Log.w("DriveSubsystem", String.format("Launch hold dropped: drive current %.1f A > %.1f A for %.0f ms",
                    amps, HOLD_CUTOFF_AMPS, overMs));
            holdOverCurrentSinceNs = -1;
            launchHoldBrokenOut = true;
            follower.manual(0, 0, 0);
        }
    }

    /**
     * Wraps Pedro's drivetrain and limits the largest wheel power to maxPower. Mecanum wheel powers are
     * sums and differences of forward/strafe/turn, so scaling all three by the same factor scales every
     * wheel by that factor and keeps the direction of the push.
     */
    static class CappedDrivetrain implements Drivetrain {
        private final Drivetrain inner;
        private double maxPower = 1.0;

        CappedDrivetrain(Drivetrain inner) {
            this.inner = inner;
        }

        void setMaxPower(double maxPower) {
            this.maxPower = Math.max(0.0, Math.min(1.0, maxPower));
        }

        double getMaxPower() {
            return maxPower;
        }

        /** Sum of the 4 drive motors' current in amps (NaN if the drivetrain isn't Pedro's Mecanum). */
        double currentAmps() {
            return inner instanceof Mecanum ? ((Mecanum) inner).currentAmps() : Double.NaN;
        }

        @Override
        public void drive(DrivePowers powers, boolean manual) {
            if (maxPower < 1.0) {
                // Largest wheel power this command would produce (Mecanum normalizes to at most 1.0).
                double f = powers.forward(), s = powers.strafe(), t = powers.turn();
                double largestWheel = Math.max(Math.max(Math.abs(f - s - t), Math.abs(f + s - t)),
                        Math.max(Math.abs(f + s + t), Math.abs(f - s + t)));
                double effective = Math.min(largestWheel, 1.0);
                if (effective > maxPower) {
                    double k = maxPower / effective;
                    powers = new DrivePowers(f * k, s * k, t * k);
                }
            }
            inner.drive(powers, manual);
        }

        @Override
        public double maxScaling(DrivePowers a, DrivePowers b) {
            return inner.maxScaling(a, b);
        }

        @Override
        public void stop() {
            inner.stop();
        }

        @Override
        public void stop(boolean b) {
            inner.stop(b);
        }

        @Override
        public Map<String, Object> debug() {
            return inner.debug();
        }

        @Override
        public double interpolateVelocity(double a, double b, double c) {
            return inner.interpolateVelocity(a, b, c);
        }
    }
}
