package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.common.DebugTelemetry;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;


import org.firstinspires.ftc.teamcode.common.CrossOpModeStorage;
import org.firstinspires.ftc.teamcode.common.LaunchTargets;
import org.firstinspires.ftc.teamcode.common.ShotCurve;
import org.firstinspires.ftc.teamcode.subsystems.LaunchGateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;

/**
 * Default command for the launcher. Every loop it:
 *  1. picks the target CELL (LaunchTargets) from the robot pose,
 *  2. optionally leads the target for shooting while moving,
 *  3. aims the turret (choosing the reachable angle closest to where the turret is now), from the
 *     odometry position fine-tuned by the Limelight when it has clean data (TurretVisionCorrection),
 *  4. runs the flywheel at the RPM for that distance (always, so shots are never waiting on spin-up),
 *  5. reports whether a valid shot exists via LaunchSubsystem.setShotSolutionReady().
 *
 * Firing is NOT done here: LaunchBallsCommand opens the gate on the operator's press and trusts
 * this command to have the launcher ready. isReadyToLaunch() drives the alignment light, so the
 * operator should fire on green.
 *
 * When LaunchSubsystem.isLaunchReadinessLocked() is set, the only change is that the turret is
 * driven to LaunchSubsystem.TURRET_MID and kept there instead of tracking: a fully manual turret
 * mode where the driver aims by turning the robot. The target, flywheel RPM and shot validity are
 * still computed live every loop, but readiness ignores turret aim (no on-target or reachability
 * check). It only waits for the turret to finish the move to TURRET_MID.
 *
 * You need to tune these (all live in Panels):
 * - SHOT_DISTANCES_IN / SHOT_RPMS (+ SHOT_TRANSFER_POWERS, LaunchSubsystem.GAIN_TABLE_*): tuned with FlywheelTuner,
 *   see the tuning guide on SHOT_TRANSFER_POWERS.
 * - TURRET_FORWARD_POSITION: the servo position where the turret points straight forward. It defaults
 *   to TURRET_MID.
 * - TURRET_DIRECTION: flip it to −1 if the turret turns the wrong way.
 * - BALL_SPEED_IN_PER_SEC and MAX_STATIONARY_SHOT_SPEED_IN_PER_SEC.
 *
 */
@Configurable
public class LaunchReadinessCommand extends CommandBase {

    // ------------------------------------------------------------------ shot table
    /**
     * Distance (inches, turret axis to CELL) -> flywheel RPM. Must be the same length, sorted by distance.
     * Values in between follow a smooth curve through the rows (SMOOTH_SHOT_CURVE; straight lines if off).
     * Outside the table the RPM is extrapolated (EXTRAPOLATE_SHOT_RPM), and the shot still counts as ready
     * (no waiting for the robot to get into range).
     */
    // 12 rows (2026-12-11; the 47.1 in row from (60, 12, 90) was replaced by 46.2 in from (30, 24, 90) = RIGHT spot 2,
    // seeded 1448, the old curve's value there);
    // where each row comes from: the comment just above SHOT_DISTANCES_IN.
    // Add rows as more spots are tuned (FlywheelTuner edits rows within ROW_SNAP_IN of the robot).
    /**
     * Aim the turret and look up the shot distance from the turret axis (LaunchSubsystem.TURRET_AXIS_*,
     * 3.62 in behind the robot center) instead of the robot center (2026-12-06). SHOT_DISTANCES_IN are
     * turret-axis distances since then.
     */
    public static boolean AIM_FROM_TURRET_AXIS = true;
    // Turret-axis distances since 2026-12-06: the 47 / 52 rows were tuned as center distances at
    // (60, 8) / (41.875, 8) facing 90 deg, which are 51.1 / 54.2 in from the turret axis.
    // 2026-12-10 (ballistic model, tools/ballistics/shot_model.py):
    //  - 51.1 / 54.2: tuned on the robot 2026-12-08 at (60, 8) / (41.875, 8), unchanged.
    //  - 67.3 / 86.0: tuned 1535 / 1725 at (12, 12) / (132, 12); moved to the middle of the model's scoring
    //    window (1535 sat on its bottom edge, ~1535-1605; 1725 on its top edge, ~1670-1725). TEST against
    //    1535 / 1725 before trusting them in a match.
    //  - 60.0 / 75.0: NEW rows from the model, filling the two widest gaps (13 and 19 in) between tuned rows.
    //  - 32 / 37 / 42 / 47.1 (2026-12-11): NEW close rows, where the drivers actually shoot (35 of 38 TeleOp
    //    launches on 2026-12-10 were at 28-51 in and all got 1460). Tuned at (60, 27.1, 90) / (60, 22.1, 90) /
    //    (60, 17.1, 90) / (60, 12, 90) (= RIGHT spot 1). 32 in is too close for the fixed hood angle (most balls hit
    //    the CELL's bottom edge): shoot from ~37 in or farther; the row stays so the curve keeps falling below 37.
    //  - 80.5 / 90.0 (2026-12-11): NEW far rows (the 75 -> 86 gap, and past 86 for the LEFT start pose at ~89 in).
    //    Tuned 2026-12-11: 80.5 = 1620 at (122.2, 8, 90), 90 = 1670 at (134.1, 8, 90); P / transfer kept from the
    //    75 / 86 rows.
    // Keep SHOT_TRANSFER_POWERS and every LaunchSubsystem.GAIN_TABLE_* array the same rows (one value per row).
    public static double[] SHOT_DISTANCES_IN = {32.0, 37.0, 42.0, 46.2, 51.1, 54.2, 60.0, 67.3, 75.0, 80.5, 86.0, 90.0}; // turret-axis distances
    public static double[] SHOT_RPMS = {1495, 1530, 1540, 1550, 1560, 1565, 1613, 1640, 1720, 1730, 1773, 1780}; // 2026-12-11 new hood (compression 2 + 1 mm at exit, was 2 + 3.7): tuned 37 / 42 / 46.2 / 51.1 / 54.2 / 60 / 67.3 / 75 / 80.5 / 86 / 90 = 1530 / 1540 / 1550 / 1560 / 1565 / 1613 / 1640 / 1720 / 1730 / 1773 / 1780 (FlywheelTuner; 60 at (105.5, 20, 90)), the rest = old x 1.068 (was 1400, 1430, 1440, 1448, 1460, 1460, 1510, 1530, 1610, 1620, 1660, 1670)
    /**
     * Smooth curve through the shot table rows (common/ShotCurve, monotone cubic) instead of straight lines
     * between them (2026-12-10). The curve passes through every row exactly, so tuned rows keep their
     * values; between rows there are no corners, and outside the table the RPM continues along the
     * curve's end slope. Also used for FLIGHT_TIME_S. false = the old straight-line interpolation.
     */
    public static boolean SMOOTH_SHOT_CURVE = true;
    /**
     * Transfer power while feeding the launcher, one value per SHOT_DISTANCES_IN row (same order, same length).
     * Between rows it is interpolated in a straight line; outside the table the end rows hold.
     *
     * WHO USES IT (2026-12-10): the STANDARD feed mode (LaunchFeedMode.STANDARD_USES_SHOT_TABLE, on), which every
     * match starts in. It comes from the shot distance, so LATCH_SHOT_DURING_LAUNCH freezes it from the gate opening. SLOW (fixed
     * LaunchFeedMode.SLOW_TRANSFER_POWER) and RPM_GATED (LaunchBallsCommand.GATED_FEED_POWER) ignore it.
     * Before 2026-12-10 no mode read it, so FlywheelTuner's RT / LT edits did nothing.
     *
     * WHAT IT DOES: the transfer's speed sets the time between balls reaching the flywheel. Each ball pulls the
     * flywheel down (~2-3% at 1500 RPM); if the next ball arrives before it has recovered, every ball after the
     * first leaves a little slower and lands a little lower. Lower power = more time between balls = more even
     * shots, but a slower burst. 21229 Quality Control runs ~0.6 for this reason. Long shots need it most: the
     * scoring window is ~110 RPM wide at 51 in but only ~55 RPM at 86 in (tools/ballistics).
     *
     * =====================================================================================================
     * LAUNCHER TUNING GUIDE (2026-12-10). Do the steps in order; each one assumes the ones before it.
     * Tools: FlywheelBenchTuner and FlywheelTuner (opmodes/tuning, remove @Disabled to use them),
     * Panels, logcat, and tools/ballistics/shot_model.py on a laptop. Panels edits are lost when the app
     * restarts: copy every value you keep into the code (FlywheelTuner: press Y to log all tables).
     * Use a charged battery (12.5-13.5 V) for every step.
     *
     * 1. FEEDFORWARD (kS, kV): FlywheelBenchTuner. Set P = 0 and bang-bang off, then follow
     *    opmodes/tuning/FLYWHEEL_TUNING.md sections 2-5 (kS: lowest power that keeps it turning; kV: Back
     *    averages 1.5 s and rescales). Done when the 1 s average speed is within ~10 RPM of target at both
     *    ~1450 and ~1750 RPM with P = 0. Copy kS / kV into every LaunchSubsystem.GAIN_TABLE_KS / _KV row.
     *    Re-check after any launcher change (wheels, compression, rollers). In FlywheelTuner, gamepad 1 Back
     *    does the same measurement at a gain row: it switches P and bang-bang off by itself, waits
     *    AUTO_KV_SETTLE_MS, averages AUTO_KV_AVERAGE_MS and rescales that row's kV ("Last edit" shows the
     *    result). Stand still and don't fire while it runs (~3 s).
     *
     * 2. RECOVERY (P per gain row): FlywheelTuner at each gain row (GAIN_TABLE_DISTANCES_IN). Fire full
     *    4-ball bursts. Raise P (dpad up, B = step size) until shots 2-4 leave close to shot 1's RPM ("Last
     *    launch" lines, logcat LaunchShot / LaunchTrace), and back off ~30% if the speed wobbles with the gate
     *    closed. The speed is only read in ~43 RPM steps, so a high P makes the power jump at every step: if
     *    Panels' "power" graph jumps around with the gate closed, P is too high.
     *
     * 3. SHOT TABLE (SHOT_RPMS): start from the ballistic model, don't guess.
     *    a. Record shots in a CSV (tools/ballistics/README.md): distance, RPM, hit / high / low or, better,
     *       the measured impact height on a marked board behind a mock CELL. 2-3 distances, a few RPMs each
     *       (table value, +-40, +-80).
     *    b. python3 tools/ballistics/shot_model.py shots.csv  ->  RPM, scoring window and flight time per
     *       distance, plus SHOT_RPMS / FLIGHT_TIME_S lines to paste here.
     *    c. Check rows on the robot with FlywheelTuner: drive within ROW_SNAP_IN (3 in) of a row; the target
     *       locks to that row. A / X = row RPM +- RPM_STEP (25). Aim for the middle of the range that scores,
     *       not the first RPM that goes in. Add the shots to the CSV and refit.
     *    Between rows the RPM follows a smooth curve (SMOOTH_SHOT_CURVE), so rows don't need to be close.
     *
     * 4. TRANSFER POWER (this table), with FlywheelTuner at each shot row, feed mode STANDARD:
     *    a. Start every row at 1.0. Fire 5 full bursts; note where balls 1-4 land (or their exit RPM in the
     *       "Last launch" lines / LaunchShot log).
     *    b. If later balls land lower than ball 1, lower the row with gamepad 1 LT (- TRANSFER_STEP, 0.05) and
     *       fire 5 more. Stop at the highest power where balls 1-4 land together. RT raises it.
     *    c. Don't go below ~0.5: the last ball can stall in the dead zone below the flywheel (the stall guard
     *       only runs in SLOW). Long rows usually need lower power than short rows.
     *    d. Press Y and copy the logged SHOT_TRANSFER_POWERS line into this array.
     *    Changing a row's power changes how fast its balls arrive, so re-check that row's RPM (step 3c) after.
     *
     * 5. FLIGHT TIMES (FLIGHT_TIME_S, moving shots only): from the ballistic model's table (step 3b), or from
     *    real-time video counting frames from the hood exit to the CELL opening. Then MOVING_LATENCY_S (TODO.md).
     *
     * 6. MATCH TRIM (RPM_TRIM_*): not a tuning step. If shots drift during an event (worn balls, odometry
     *    drift), turn RPM_TRIM_ENABLED on in Panels and the operator nudges the RPM in matches. If the same trim
     *    is needed every match, move it into SHOT_RPMS (step 3) and leave the trim at 0.
     * =====================================================================================================
     */
    public static double[] SHOT_TRANSFER_POWERS = {0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8}; // FlywheelTuner 2026-12-10, every row, autos too (was all 1.0 for the SHOOTING_P_MULTIPLIER tests, 2026-12-06)
    private static volatile double currentTransferPower = Double.NaN; // 2026-12-06 after the rebuild: 47 tuned at (60, 8), 52 at (41.875, 8); 66 / 84 still starting points
    /**
     * Outside the table, continue along the table's slope at its end (true: the curve's end slope with
     * SMOOTH_SHOT_CURVE, else the line through the two nearest rows) instead of holding the end RPM (false).
     * The result is limited to MIN_SHOT_RPM..MAX_SHOT_RPM. The floor never goes above the lowest tuned
     * SHOT_RPMS row (rpmForDistance uses min(MIN_SHOT_RPM, lowest row)), so a shot closer than the table
     * never gets more RPM than the closest tuned one.
     */
    public static boolean EXTRAPOLATE_SHOT_RPM = true;
    public static double MIN_SHOT_RPM = 1400; // 2026-12-10 (was 1500, set when the table ran 2600+; above the 1475 / 1485 rows since the 12-08 retune)
    public static double MAX_SHOT_RPM = 2000; // 2026-12-10 (was 4500, from the old ~2600 RPM table; the model's rows top out ~1850 at 105 in)

    /**
     * MATCH RPM TRIM (2026-12-10, off by default): an offset the operator adds to every shot's RPM during TeleOp, for
     * drift the table can't know about (odometry drift, worn POLLEN, a weak battery). Idea from 26000 Theseus.
     *  - Turn on: RPM_TRIM_ENABLED = true in Panels (LaunchReadinessCommand). Values set in Panels stay until the
     *    Robot Controller app restarts, so set it in the pits before the match; Panels itself is not used in the
     *    match (R704). To keep it on for good, change the default here.
     *  - Operator (gamepad 2) dpad up / down: +- RPM_TRIM_STEP RPM, limited to +- RPM_TRIM_MAX. Dpad left: back to 0.
     *    A banner shows the new trim; while it is on, the TeleOp Driver Station shows an "RPM trim" line.
     *  - It resets to 0 at the start of every OpMode (TeleOp and auto), never applies in auto, and is added after
     *    the shot table (and its MIN / MAX clamp), at every distance. Each launch logs it (tag LaunchShot).
     *  - Off: the buttons do nothing and the trim is 0.
     *  - Don't tune the table with a trim set: FlywheelTuner runs the real TeleOp bindings, so press dpad left first.
     */
    public static boolean RPM_TRIM_ENABLED = false;
    public static double RPM_TRIM_STEP = 10;
    public static double RPM_TRIM_MAX = 100;
    private static volatile double rpmTrim = 0;

    /** Operator dpad up / down: changes the trim by {@code steps} x RPM_TRIM_STEP (does nothing while RPM_TRIM_ENABLED is off). */
    public static void adjustRpmTrim(int steps) {
        if (!RPM_TRIM_ENABLED) return;
        double max = Math.abs(RPM_TRIM_MAX);
        rpmTrim = Math.max(-max, Math.min(max, rpmTrim + steps * RPM_TRIM_STEP));
        Log.i("LaunchReadiness", String.format(java.util.Locale.US, "operator RPM trim %+.0f", rpmTrim));
        org.firstinspires.ftc.teamcode.common.DriverBanner.show(String.format(java.util.Locale.US, "RPM TRIM %+.0f", rpmTrim),
                "every shot's RPM " + (rpmTrim == 0 ? "as tuned" : String.format(java.util.Locale.US, "%+.0f", rpmTrim)), "#FFD740");
    }

    /** Operator dpad left, and the start of every OpMode: trim back to 0. */
    public static void resetRpmTrim() {
        boolean was = rpmTrim != 0;
        rpmTrim = 0;
        if (was && RPM_TRIM_ENABLED) {
            Log.i("LaunchReadiness", "operator RPM trim reset to 0");
            org.firstinspires.ftc.teamcode.common.DriverBanner.show("RPM TRIM 0", "every shot's RPM as tuned", "#00E676");
        }
    }

    /** The trim being applied now (0 while RPM_TRIM_ENABLED is off). */
    public static double getRpmTrim() {
        return RPM_TRIM_ENABLED ? rpmTrim : 0;
    }

    /** For the Driver Station. */
    public static String rpmTrimStatus() {
        return RPM_TRIM_ENABLED ? String.format(java.util.Locale.US, "%+.0f RPM (op dpad up/down, left = 0)", rpmTrim) : "off (RPM_TRIM_ENABLED)";
    }
    /**
     * Turret lock also fixes the shot: while LaunchSubsystem.isLaunchReadinessLocked(), the RPM and the
     * flywheel gains come from the table rows at this distance instead of the robot's real distance,
     * so a locked shot is always the same one. 54.2 = the 52 in row's tuning spot (41.875, 8) measured from the turret axis (was 51.0 from the center). NaN = off
     * (locked shots then use the real distance, as before).
     */
    /**
     * Turret locked: true = pause TurretVisionCorrection and clear its correction (restarts from zero on
     * unlock; locked shots then take their distance from pure odometry). Off since 2026-12-10: 0.5 was
     * checked to be straight ahead, so locked frames are good ones and the correction keeps learning.
     */
    public static boolean PAUSE_VISION_CORRECTION_WHEN_LOCKED = false;
    public static double LOCKED_SHOT_DISTANCE_IN = Double.NaN; // 2026-12-10: off, locked shots use the real distance (was 54.2)
    /**
     * FlywheelTuner only: when set (not NaN), the RPM and gains come from this distance instead of the
     * live one, so the target is exactly the row being tuned (the live distance drifts with odometry and
     * the vision correction). FlywheelTuner sets it to the snapped row and clears it; initTeleop /
     * initAuto clear it too.
     */
    public static double TUNING_DISTANCE_OVERRIDE_IN = Double.NaN;
    /**
     * Freeze the shot while the gate is open (2026-12-10). On the first loop with the gate open
     * (LaunchBallsCommand opens it only after its steady-flywheel wait, so the RPM is live while the
     * flywheel settles) the shot distance and the commanded turret position are latched, and kept
     * until the gate closes: the RPM, the flywheel gains and the launch transfer power are looked up
     * from the latched distance (updateFlywheel still runs every loop, and table edits still apply),
     * and the turret is not re-aimed. TurretVisionCorrection keeps updating but no longer moves the
     * shot. Not used with ENABLE_MOVING_SHOT_COMPENSATION (a moving shot needs the live solution).
     * A turret that was unreachable at the latch stays live (nothing to hold). The turret lock state is
     * latched too: operator START during a launch takes effect once the gate closes (it would otherwise
     * park the turret at MID, or start aiming it, mid-burst). false = live, as before.
     */
    public static boolean LATCH_SHOT_DURING_LAUNCH = true;
    private boolean shotLatched = false;
    private boolean latchedTurretLocked = false;
    private double latchedShotDistance = Double.NaN;
    private double latchedTurretPosition = Double.NaN;
    private long latchedAtMs = 0;
    private boolean loggedLockHeld = false;

    /** Out-of-table distance already logged (logs once each time the robot leaves the table range). */
    private boolean loggedOutOfRange = false;

    // ------------------------------------------------------------------ turret geometry
    /** Servo position at which the turret points straight out the front of the robot. */
    public static double TURRET_FORWARD_POSITION = LaunchSubsystem.TURRET_MID;
    /** +1 if increasing servo position turns the turret counter-clockwise (seen from above), else -1. */
    public static double TURRET_DIRECTION = 1.0;
    /**
     * Turret travel correction: multiplies the servo position change per degree of aim.
     * The goBILDA 5-turn servo covers its 1800 deg over a 500-2500 us pulse, but the hub's default
     * servo pulse range is 600-2400 us, so positions 0..1 only reach 90% of that (~1620 deg) and every
     * move falls 10% short without this. 1 / 0.9 = 1.111. Last season's tuned value was 1.1.
     * Tune with TurretAimTest: the error should no longer grow with the turret angle.
     * 1.0 = no correction (old behavior).
     */
    public static double TURRET_SCALING_FACTOR = 1.111; // 2026-12-10: tested in Panels, start-pose shots no longer fall short (was 1)

    /**
     * Servos give no position feedback, so readiness estimates where the turret is: the estimate
     * moves toward the commanded position at TURRET_SERVO_RPM. The turret counts as settled
     * once the estimate is within TURRET_SETTLE_THRESHOLD of the command and has stayed there for
     * TURRET_SETTLE_MS (for the overshoot/wobble at the end of a move). The wait therefore scales
     * with how far the turret has to travel, and a retarget mid-move continues from the estimate.
     */
    public static double TURRET_SETTLE_THRESHOLD = 0.01;
    public static long TURRET_SETTLE_MS = 150;
    /**
     * Servo output shaft speed under load (RPM). The goBILDA 5-turn is ~230 RPM at 6 V unloaded;
     * 200 assumes some loss under the turret's load. 200 RPM = 1200 deg/s = ~0.74 servo position
     * units/s (1200 / 1800 x TURRET_SCALING_FACTOR, see turretSpeedPosPerSec()), so a full
     * TURRET_MIN -> TURRET_MAX move (0.4 since 2026-12-10, ~190 deg of turret) is ~0.55 s.
     * Too high and the light goes green mid-swing.
     * 0 or less = treat moves as instant (only TURRET_SETTLE_MS is waited).
     */
    public static double TURRET_SERVO_RPM = 200;

    /**
     * TURRET_SERVO_RPM converted to servo position units per second. Scaled like the aim math: each
     * position unit is only TOTAL_SERVO_RANGE / TURRET_SCALING_FACTOR degrees of servo travel.
     */
    public static double turretSpeedPosPerSec() {
        return TURRET_SERVO_RPM * 360.0 / 60.0 / LaunchSubsystem.TOTAL_SERVO_RANGE * TURRET_SCALING_FACTOR;
    }

    // ------------------------------------------------------------------ moving shots
    /**
     * Moving shots, toggled by the operator (X). When on, the aim point is the target minus the
     * TURRET's field velocity x flight time (the ball keeps the turret's velocity), iterated
     * MOVING_ITERATIONS times since the flight time depends on the distance; the RPM comes from that
     * virtual distance. Reworked 2026-12-07 after Stealth Robotics' ShotCalculator:
     *  - turret velocity = robot velocity + rotation x turret offset (MOVING_USE_ROTATION);
     *  - flight time from a table by distance (FLIGHT_TIME_*), not one ball speed;
     *  - the pose is predicted MOVING_LATENCY_S ahead (loop, odometry and servo lag);
     *  - velocity and turn rate are smoothed (MOVING_VELOCITY_SMOOTHING).
     * Not offered above MAX_MOVING_SHOT_SPEED_IN_PER_SEC / MAX_MOVING_SHOT_TURN_DEG_PER_SEC.
     */
    public static boolean ENABLE_MOVING_SHOT_COMPENSATION = false;
    /** Only used when FLIGHT_TIME_S is empty: flight time = distance / this. */
    public static double BALL_SPEED_IN_PER_SEC = 190;
    /**
     * Flight time (s, turret to CELL) by distance (in), smooth curve between rows, end rows held. PROVISIONAL
     * (2026-12-10): 60 fps videos from the six shot spots at the retuned RPMs, hood exit to the CELL rim in the
     * image, +-1 frame per end (~0.03 s per ball), medians of the balls that went in:
     *   51.1 in (60, 8)       0.53 s (6 balls)
     *   54.2 in (41.875, 8)   0.48 s (7)        -> 51.1 / 54.2 rows use 0.52 / 0.53 (rising, ~their average)
     *   60.0 in (28.6, 8)     0.52 s (1, weak)  -> 0.56 interpolated
     *   67.3 in (12, 12)      not measurable (CELL out of frame; indicative ~0.63) -> 0.60 interpolated
     *   75.0 in (114.9, 8)    0.62 s (3)
     *   86.0 in (132, 12)     0.68 s (3)
     * A no-drag estimate (ball speed = wheel surface speed, 61 deg launch) gives ~0.52 / 0.62 / 0.69 s at 60 / 75 /
     * 86 in, close to these. Was {0.52, 0.55, 0.73, 0.82} at 51.1 / 54.2 / 67.3 / 86.0 (model near rows, far rows
     * from 2026-12-09 videos at higher RPMs). Re-film 60 and 67.3 (whole CELL opening in frame, camera square to the
     * shot line, 3+ bursts) and more bursts at 75 / 86. Only moving shots (operator X) use these.
     */
    public static double[] FLIGHT_TIME_DISTANCES_IN = {51.1, 54.2, 60.0, 67.3, 75.0, 86.0};
    public static double[] FLIGHT_TIME_S = {0.52, 0.53, 0.56, 0.60, 0.62, 0.68};
    public static int MOVING_ITERATIONS = 5;
    public static boolean MOVING_USE_ROTATION = true;
    /** Predict the turret pose this far ahead (servo lag + loop + odometry delay). Tune: a shot fired while strafing lands behind = raise. */
    public static double MOVING_LATENCY_S = 0.05;
    /** 0..1, weight of each new velocity / turn-rate sample (1 = raw, noisy). */
    public static double MOVING_VELOCITY_SMOOTHING = 0.4;
    public static double MAX_MOVING_SHOT_SPEED_IN_PER_SEC = 40;
    public static double MAX_MOVING_SHOT_TURN_DEG_PER_SEC = 120;
    /** With compensation off, no shot is offered above this robot speed. */
    public static double MAX_STATIONARY_SHOT_SPEED_IN_PER_SEC = 4.0;

    private final LaunchSubsystem launcher;
    private final OdometrySubsystem odometry;
    private final TelemetryManager telemetry;
    private final TurretVisionCorrection visionCorrection;
    /** Gate state for LATCH_SHOT_DURING_LAUNCH; null = never latch. Read only, not a requirement. */
    private final LaunchGateSubsystem gate;

    /** Last commanded turret position. */
    private double lastTurretPosition = Double.NaN;
    /** Where the turret probably is right now (see TURRET_SERVO_RPM). */
    private double estimatedTurretPosition = Double.NaN;
    private long lastEstimateMs = 0;
    /** Smoothed field velocity (in/s) and turn rate (rad/s) of the robot center, for moving shots. */
    private double smoothVx = 0, smoothVy = 0, smoothOmega = 0;
    private double lastHeadingRad = Double.NaN;
    private long lastMotionNs = 0;
    /** When the estimate last arrived at the commanded position. */
    private long turretArrivedAtMs = 0;
    private String notReadyReason = "";
    /** Distance (in) and RPM target from the last execute(), for FlywheelTuner. NaN before the first. */
    private double lastDistanceIn = Double.NaN;
    private double lastRealDistanceIn = Double.NaN;
    private double lastRpmTarget = Double.NaN;
    /** Turret debug: log the first aim decision of each run (logcat tag TurretDebug). */
    private boolean loggedFirstAim = false;
    /**
     * Extra turret angle (deg, CCW +) added to the aim. Always 0 in match code; TurretVisionTuner sets
     * it from the dpad to find how far off the aim is.
     */
    private double aimTrimDeg = 0;
    // Last aim decision, for TurretVisionTuner logging.
    private double lastAimAngleDeg = Double.NaN;      // commanded turret angle incl. trim and wrap
    private double lastOdometryAngleDeg = Double.NaN; // angle from odometry alone (no vision, no trim)
    private Translation2d lastAimFrom, lastAimPoint;
    private double lastCommandedTurret = Double.NaN;

    public LaunchReadinessCommand(LaunchSubsystem launcher, OdometrySubsystem odometry, TelemetryManager telemetry) {
        this(launcher, odometry, null, null, telemetry);
    }

    public LaunchReadinessCommand(LaunchSubsystem launcher, OdometrySubsystem odometry,
                                  LimelightSubsystem limelight, TelemetryManager telemetry) {
        this(launcher, odometry, limelight, null, telemetry);
    }

    /**
     * {@code limelight} may be null (odometry-only aiming). {@code gate} may be null (no shot latch,
     * see LATCH_SHOT_DURING_LAUNCH). Both are read only, so not requirements.
     */
    public LaunchReadinessCommand(LaunchSubsystem launcher, OdometrySubsystem odometry,
                                  LimelightSubsystem limelight, LaunchGateSubsystem gate,
                                  TelemetryManager telemetry) {
        this.launcher = launcher;
        this.gate = gate;
        this.odometry = odometry;
        this.telemetry = telemetry;
        this.visionCorrection = new TurretVisionCorrection(limelight, odometry);
        // Odometry is only read, so it is not a requirement.
        addRequirements(launcher);
    }

    @Override
    public void initialize() {
        currentTransferPower = Double.NaN;
        lastTurretPosition = CrossOpModeStorage.turretPosition;
        estimatedTurretPosition = lastTurretPosition;
        lastEstimateMs = nowMs();
        turretArrivedAtMs = lastEstimateMs;
        loggedFirstAim = false;
        shotLatched = false;
        latchedShotDistance = Double.NaN;
        latchedTurretPosition = Double.NaN;
        inputBad = false;
        haveGoodSolution = false;
        TEST_BAD_POSE = false; // the pit test hook never carries into a match
        loggedAtLimit = false;
        Log.i("TurretDebug", String.format("LaunchReadiness initialize: lastTurretPosition %.3f (from storage)", lastTurretPosition));
    }

    @Override
    public void execute() {
        boolean turretLocked = launcher.isLaunchReadinessLocked();

        // Shot latch: held while the gate is open (see LATCH_SHOT_DURING_LAUNCH).
        boolean latchWanted = LATCH_SHOT_DURING_LAUNCH && !ENABLE_MOVING_SHOT_COMPENSATION
                && gate != null && gate.isGateOpen();
        if (shotLatched && !latchWanted) {
            shotLatched = false;
            Log.i("LaunchShot", String.format(java.util.Locale.US, "shot latch released after %d ms (%s)",
                    nowMs() - latchedAtMs, gate != null && gate.isGateOpen() ? "latch turned off" : "gate closed"));
        }
        if (shotLatched && turretLocked != latchedTurretLocked) {
            // Operator START mid-launch: keep the lock state the launch started with until the gate closes.
            if (!loggedLockHeld) {
                loggedLockHeld = true;
                Log.i("LaunchShot", "turret " + (turretLocked ? "locked" : "unlocked") + " during the launch: applies when the gate closes");
            }
            turretLocked = latchedTurretLocked;
        }

        // ---------------------------------------------------- input checks (bad-pose guard, 2026-12-11)
        // Every value on the way from the pose to the RPM / gains / transfer power / turret position is checked
        // for NaN / infinity before anything is commanded. The first bad one: holdLastSolution() and return.
        Pose2d pose = odometry.getPose();
        if (!odometry.isPoseValid() || !OdometrySubsystem.isFinite(pose) || TEST_BAD_POSE) {
            holdLastSolution(BAD_POSE, turretLocked, pose);
            return;
        }
        Translation2d target = LaunchTargets.getTarget(pose, CrossOpModeStorage.allianceColor);
        if (!isFinite(target)) {
            holdLastSolution(BAD_TARGET, turretLocked, pose);
            return;
        }

        double speed = odometry.getFieldSpeedInchesPerSecond();
        updateMotionEstimate(pose);

        // ---------------------------------------------------- Limelight fine-tuning
        // Odometry position, nudged by the Limelight while it has clean data (else unchanged).
        Translation2d aimFrom = visionCorrection.update(pose, CrossOpModeStorage.allianceColor, turretLocked && PAUSE_VISION_CORRECTION_WHEN_LOCKED);
        if (!isFinite(aimFrom)) {
            holdLastSolution(BAD_AIM_FROM, turretLocked, pose);
            return;
        }
        // The ball leaves from the turret axis, not the robot center.
        Pose2d aimPose = launchPose(new Pose2d(aimFrom, pose.getRotation()));

        // ---------------------------------------------------- lead the target when moving
        Translation2d aimPoint = target;
        if (ENABLE_MOVING_SHOT_COMPENSATION) {
            if (!Double.isFinite(smoothVx) || !Double.isFinite(smoothVy) || !Double.isFinite(smoothOmega)) {
                holdLastSolution(BAD_MOTION, turretLocked, pose);
                return;
            }
            aimPose = predictPose(aimPose, MOVING_LATENCY_S);
            Translation2d v = turretFieldVelocity(aimPose.getHeading());
            // The ball keeps the turret's velocity: aim at the target shifted back by v x flight time.
            // Flight time depends on the distance, which depends on the shift: iterate.
            for (int i = 0; i < Math.max(1, MOVING_ITERATIONS); i++) {
                double flightTime = flightTimeForDistance(aimPose.getTranslation().getDistance(aimPoint));
                aimPoint = target.minus(v.times(flightTime));
            }
            if (!isFinite(aimPoint) || !OdometrySubsystem.isFinite(aimPose)) {
                holdLastSolution(BAD_LEAD, turretLocked, pose);
                return;
            }
        }

        Translation2d distFrom = (TurretVisionCorrection.CORRECT_DISTANCE ? aimPose : launchPose(pose)).getTranslation();
        double dx = aimPoint.getX() - distFrom.getX();
        double dy = aimPoint.getY() - distFrom.getY();
        double distance = Math.hypot(dx, dy);
        if (!Double.isFinite(distance)) {
            holdLastSolution(BAD_DISTANCE, turretLocked, pose);
            return;
        }
        double relativeDeg = normalizeDeg(relativeTurretDeg(aimPose, aimPoint) + aimTrimDeg);
        if (!Double.isFinite(relativeDeg)) {
            holdLastSolution(BAD_ANGLE, turretLocked, pose);
            return;
        }
        // Locked: the real distance like any shot, unless LOCKED_SHOT_DISTANCE_IN is set (then that row's RPM and gains).
        double liveShotDistance = turretLocked && !Double.isNaN(LOCKED_SHOT_DISTANCE_IN) ? LOCKED_SHOT_DISTANCE_IN
                : !Double.isNaN(TUNING_DISTANCE_OVERRIDE_IN) ? TUNING_DISTANCE_OVERRIDE_IN : distance;
        double checkDistance = shotLatched ? latchedShotDistance : liveShotDistance;
        if (!Double.isFinite(checkDistance) || !Double.isFinite(rpmForDistance(checkDistance) + getRpmTrim())) {
            holdLastSolution(BAD_RPM, turretLocked, pose); // e.g. a NaN / infinite table value or override from Panels
            return;
        }
        inputsGoodAgain();
        lastDistanceIn = distance;

        // ---------------------------------------------------- turret
        lastAimFrom = aimFrom;
        lastAimPoint = aimPoint;
        lastOdometryAngleDeg = relativeTurretDeg(launchPose(pose), aimPoint);
        if (turretLocked) {
            // Locked: park the turret at TURRET_MID. Done before choosing the aim position so the
            // wrap (the turret can reach some angles two ways) is chosen relative to TURRET_MID.
            double mid = LaunchSubsystem.TURRET_MID;
            launcher.setTurretPosition(mid);
            lastTurretPosition = mid;
        }

        double turretPosition = chooseTurretPosition(relativeDeg);
        if (shotLatched && !Double.isNaN(latchedTurretPosition)) {
            turretPosition = latchedTurretPosition; // hold the aim from the gate opening
        }
        boolean turretReachable = !Double.isNaN(turretPosition);
        // Unreachable (2026-12-11): park at the limit nearest the aim, so the drivers see which way to turn the robot.
        // Still "turret can't reach" / not possible below.
        double commandedTurret = turretReachable ? turretPosition : limitTurretPosition(relativeDeg);
        lastCommandedTurret = turretLocked ? LaunchSubsystem.TURRET_MID : commandedTurret;
        lastAimAngleDeg = turretReachable ? turretPositionToRelativeDeg(turretPosition) : Double.NaN;

        if (!turretLocked) {
            if (!turretReachable && !loggedAtLimit) {
                loggedAtLimit = true;
                Log.i("LaunchReadiness", String.format(java.util.Locale.US,
                        "turret can't reach %.1f deg: parked at the %s limit %.3f", relativeDeg,
                        commandedTurret == LaunchSubsystem.TURRET_MIN ? "MIN" : "MAX", commandedTurret));
            } else if (turretReachable) {
                loggedAtLimit = false;
            }
            launcher.setTurretPosition(commandedTurret);
            lastTurretPosition = commandedTurret; // the settle estimate tracks the real command, limit included
        }
        boolean turretSettled = updateTurretSettled();
        // LaunchBallsCommand waits for it (WAIT_FOR_TURRET_SETTLED). A turret parked at a limit reports settled, so
        // the move to the limit never delays a launch (the turret must never block a launch).
        launcher.setTurretSettled(turretSettled || (!turretLocked && !turretReachable));

        if (!loggedFirstAim) {
            loggedFirstAim = true;
            Log.i("TurretDebug", String.format(
                    "LaunchReadiness first aim: pose %s | cell %s %s at %s | aimPoint %s | relDeg %.1f | chosen %.3f | locked %b | fwdPos %.3f dir %.0f ratio %.3f min %.2f max %.2f",
                    pose, CrossOpModeStorage.allianceColor, LaunchTargets.getLastSelectedCell(), target, aimPoint,
                    relativeDeg, turretPosition, turretLocked, TURRET_FORWARD_POSITION, TURRET_DIRECTION,
                    LaunchSubsystem.GEAR_RATIO, LaunchSubsystem.TURRET_MIN, LaunchSubsystem.TURRET_MAX));
        }

        // ---------------------------------------------------- flywheel (always running)
        double shotDistance = liveShotDistance;
        if (shotLatched) {
            shotDistance = latchedShotDistance;
        } else if (latchWanted) {
            // First loop with the gate open: latch this loop's (still live) solution.
            shotLatched = true;
            latchedAtMs = nowMs();
            latchedShotDistance = shotDistance;
            latchedTurretLocked = turretLocked;
            loggedLockHeld = false;
            latchedTurretPosition = turretLocked ? Double.NaN : turretPosition; // locked: parked at MID anyway
            Log.i("LaunchShot", String.format(java.util.Locale.US,
                    "shot latched: distance %.1f in (live %.1f), %.0f RPM, turret %s, transfer %.2f | %s",
                    shotDistance, distance, rpmForDistance(shotDistance),
                    turretLocked ? "LOCKED at MID" : Double.isNaN(turretPosition)
                            ? String.format(java.util.Locale.US, "unreachable (stays live, at the limit %.3f)", commandedTurret)
                            : String.format(java.util.Locale.US, "%.3f", turretPosition),
                    transferPowerForDistance(shotDistance), visionCorrection.describeForLog()));
        }
        lastDistanceIn = shotDistance;
        lastRealDistanceIn = distance; // FlywheelTuner picks the row from this one
        double rpm = rpmForDistance(shotDistance) + getRpmTrim(); // operator trim: 0 unless RPM_TRIM_ENABLED
        lastRpmTarget = rpm;
        launcher.updateFlywheel(rpm, shotDistance);
        currentTransferPower = transferPowerForDistance(shotDistance);
        // The last good solution, held while an input is bad (holdLastSolution).
        haveGoodSolution = true;
        goodRpm = rpm;
        goodShotDistance = shotDistance;
        goodTransferPower = currentTransferPower;

        // ---------------------------------------------------- shot validity
        // Outside the table: rpmForDistance() already snapped to the end RPM; shoot with it.
        boolean inRange = distance >= SHOT_DISTANCES_IN[0]
                && distance <= SHOT_DISTANCES_IN[SHOT_DISTANCES_IN.length - 1];
        if (!inRange && !loggedOutOfRange) {
            Log.i("LaunchReadiness", String.format("distance %.1f in is outside the shot table (%.0f-%.0f): %.0f RPM (" + (EXTRAPOLATE_SHOT_RPM ? "extrapolated" : "end row") + ")",
                    distance, SHOT_DISTANCES_IN[0], SHOT_DISTANCES_IN[SHOT_DISTANCES_IN.length - 1], rpm));
        }
        loggedOutOfRange = !inRange;
        boolean slowEnough = ENABLE_MOVING_SHOT_COMPENSATION || speed <= MAX_STATIONARY_SHOT_SPEED_IN_PER_SEC;

        // Locked = manual turret: where the turret points is the driver's job, so aim isn't checked.
        boolean turretAimOk = turretLocked || turretReachable;

        if (!turretAimOk) notReadyReason = "turret can't reach";
        else if (!slowEnough) notReadyReason = "moving too fast";
        else if (ENABLE_MOVING_SHOT_COMPENSATION && (speed > MAX_MOVING_SHOT_SPEED_IN_PER_SEC
                || Math.abs(Math.toDegrees(smoothOmega)) > MAX_MOVING_SHOT_TURN_DEG_PER_SEC)) notReadyReason = "moving shot: too fast";
        else if (!turretSettled) notReadyReason = "turret settling";
        else notReadyReason = "";

        boolean solutionValid = notReadyReason.isEmpty();
        launcher.setShotSolutionReady(solutionValid);
        launcher.setShotPossible(turretAimOk);

        // ---------------------------------------------------- telemetry
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Target cell", CrossOpModeStorage.allianceColor + " " + LaunchTargets.getLastSelectedCell());
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Distance (in)", Math.round(distance * 10) / 10.0
                + (inRange ? "" : EXTRAPOLATE_SHOT_RPM ? " (outside table, extrapolated)" : " (outside table, end RPM)"));
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Turret angle (deg)", Math.round(relativeDeg));
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Turret aim from", visionCorrection.status());
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Turret position", turretLocked ? LaunchSubsystem.TURRET_MID + " (LOCKED)"
                : turretReachable ? String.valueOf(turretPosition) : commandedTurret + " (at the limit, can't reach)");
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: RPM target / actual", Math.round(rpm) + " / " + Math.round(launcher.getCurrentFlywheelRPM())
                + (shotLatched ? String.format(java.util.Locale.US, " (LATCHED at %.1f in)", shotDistance)
                : shotDistance != distance ? " (fixed " + Math.round(shotDistance * 10) / 10.0 + " in row)" : ""));
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Solution", solutionValid ? "READY" : notReadyReason);
    }

    // ------------------------------------------------------------------ bad-pose guard (2026-12-11)
    /** Bad shot inputs are logged (tag LaunchShot) at most once per this many ms; a bad stretch logs once. */
    public static long BAD_INPUT_LOG_MS = 1000;
    /**
     * Pit test hook: true (in Panels, while an OpMode runs) treats the pose as bad, so the hold can be seen (LaunchShot
     * log, "bad input" on the DS with DebugTelemetry, flywheel holding its RPM). Cleared at every OpMode start.
     */
    public static boolean TEST_BAD_POSE = false;
    // Which input was bad: also the not-ready reason (constants, so no per-loop string building).
    private static final String BAD_POSE = "bad input: odometry pose not finite";
    private static final String BAD_TARGET = "bad input: target CELL position not finite";
    private static final String BAD_AIM_FROM = "bad input: Limelight-corrected position not finite";
    private static final String BAD_MOTION = "bad input: moving-shot velocity / turn rate not finite";
    private static final String BAD_LEAD = "bad input: moving-shot lead not finite";
    private static final String BAD_DISTANCE = "bad input: shot distance not finite";
    private static final String BAD_ANGLE = "bad input: turret angle not finite";
    private static final String BAD_RPM = "bad input: shot RPM / distance override not finite";
    private boolean inputBad = false;
    private boolean badStretchLogged = false;
    private long badSinceMs = 0;
    private long lastBadLogMs = Long.MIN_VALUE / 2;
    private int badStretchesNotLogged = 0;
    /** Last good shot solution (RPM, gains distance, transfer power); the turret's is lastTurretPosition. */
    private boolean haveGoodSolution = false;
    private double goodRpm = Double.NaN, goodShotDistance = Double.NaN, goodTransferPower = Double.NaN;
    /** "parked at the limit" already logged for this unreachable stretch. */
    private boolean loggedAtLimit = false;

    /** Hysteresis for the unreachable-aim limit (deg): stay at the current limit unless the other one is this much closer. */
    public static double UNREACHABLE_LIMIT_SWITCH_DEG = 10;

    private static boolean isFinite(Translation2d t) {
        return t != null && Double.isFinite(t.getX()) && Double.isFinite(t.getY());
    }

    /** True while a shot input is NaN / infinite and the last good solution is held. */
    public boolean isHoldingForBadInput() {
        return inputBad;
    }

    /**
     * A shot input is NaN / infinite: hold the last good solution instead of computing one. The flywheel keeps the
     * last good RPM and gain row (before the first one: its current target), the transfer power stays the last good
     * one (before the first: NaN, so the feed uses its fallback), and the turret is not commanded (stays where it
     * is; locked = TURRET_MID as always). Not ready and not possible while it lasts. Nothing here waits: the
     * launch's own fire-anyway timeouts are unchanged.
     */
    private void holdLastSolution(String bad, boolean turretLocked, Pose2d pose) {
        long now = nowMs();
        if (!inputBad) {
            inputBad = true;
            badSinceMs = now;
            badStretchLogged = now - lastBadLogMs >= BAD_INPUT_LOG_MS;
            if (badStretchLogged) {
                lastBadLogMs = now;
                Log.w("LaunchShot", String.format(java.util.Locale.US,
                        "%s (pose %s, odometry %s): holding the last shot: %s%s", bad, pose,
                        odometry.isPoseValid() ? "valid" : "INVALID",
                        haveGoodSolution ? String.format(java.util.Locale.US, "%.0f RPM at %.1f in, transfer %.2f, turret %.3f",
                                goodRpm, goodShotDistance, goodTransferPower, lastTurretPosition)
                                : String.format(java.util.Locale.US, "none yet: flywheel at its target %.0f RPM, turret stays at %.3f",
                                launcher.getTargetRPM(), lastTurretPosition),
                        badStretchesNotLogged > 0 ? " (" + badStretchesNotLogged + " short bad stretches not logged)" : ""));
                badStretchesNotLogged = 0;
            } else {
                badStretchesNotLogged++;
            }
        }
        if (turretLocked) {
            launcher.setTurretPosition(LaunchSubsystem.TURRET_MID); // the lock doesn't need the pose
            lastTurretPosition = LaunchSubsystem.TURRET_MID;
        }
        if (haveGoodSolution) {
            launcher.updateFlywheel(goodRpm, goodShotDistance);
            currentTransferPower = goodTransferPower;
        } else {
            launcher.updateFlywheel(launcher.getTargetRPM()); // idle (0) or whatever it was set to
        }
        launcher.setTurretSettled(updateTurretSettled());
        notReadyReason = bad;
        launcher.setShotSolutionReady(false);
        launcher.setShotPossible(false);
        if (DebugTelemetry.ENABLED) telemetry.addData("Launch: Solution", bad);
    }

    /** All inputs good this loop: ends a bad stretch (logged if its start was). */
    private void inputsGoodAgain() {
        if (!inputBad) return;
        inputBad = false;
        if (badStretchLogged) {
            Log.i("LaunchShot", String.format(java.util.Locale.US, "shot inputs good again after %d ms", nowMs() - badSinceMs));
        }
    }

    /**
     * Unreachable aim: the limit (TURRET_MIN or TURRET_MAX) whose angle is nearest the aim angle, i.e. the one the aim
     * is past. Already at a limit, it stays there unless the other is UNREACHABLE_LIMIT_SWITCH_DEG closer (a target
     * straight behind the robot would otherwise flip the turret between the two limits).
     */
    private double limitTurretPosition(double relativeDeg) {
        double min = LaunchSubsystem.TURRET_MIN, max = LaunchSubsystem.TURRET_MAX;
        double dMin = Math.abs(normalizeDeg(relativeDeg - turretPositionToRelativeDeg(min)));
        double dMax = Math.abs(normalizeDeg(relativeDeg - turretPositionToRelativeDeg(max)));
        double h = Math.max(0, UNREACHABLE_LIMIT_SWITCH_DEG);
        if (lastTurretPosition == min) return dMax < dMin - h ? max : min;
        if (lastTurretPosition == max) return dMin < dMax - h ? min : max;
        return dMin <= dMax ? min : max;
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    /** Robot-to-aim-point distance (in) used for the last RPM / gain lookup. NaN before the first loop. */
    /** The live distance to the target (before the locked / tuning-override shot distance). */
    public double getLastRealDistanceIn() {
        return lastRealDistanceIn;
    }

    public double getLastDistanceIn() {
        return lastDistanceIn;
    }

    /** RPM target from the shot table on the last loop. NaN before the first loop. */
    public double getLastRpmTarget() {
        return lastRpmTarget;
    }

    public void setAimTrimDeg(double deg) {
        aimTrimDeg = deg;
    }

    public double getAimTrimDeg() {
        return aimTrimDeg;
    }

    /** Commanded turret angle (deg, CCW from robot forward, wrap included, trim included). NaN if unreachable. */
    public double getLastAimAngleDeg() {
        return lastAimAngleDeg;
    }

    /** Turret angle odometry alone would give (no Limelight correction, no trim), in (-180, 180]. */
    public double getLastOdometryAngleDeg() {
        return lastOdometryAngleDeg;
    }

    public Translation2d getLastAimFrom() {
        return lastAimFrom;
    }

    public Translation2d getLastAimPoint() {
        return lastAimPoint;
    }

    /** Servo position commanded on the last loop (TURRET_MID when locked; the nearest limit if unreachable, since 2026-12-11). */
    public double getLastCommandedTurret() {
        return lastCommandedTurret;
    }

    public TurretVisionCorrection getVisionCorrection() {
        return visionCorrection;
    }

    /** Limelight turret fine-tuning state, for telemetry. */
    public String getVisionStatus() {
        return visionCorrection.status();
    }

    /** True while LATCH_SHOT_DURING_LAUNCH holds the shot (gate open). */
    public boolean isShotLatched() {
        return shotLatched;
    }

    public String getNotReadyReason() {
        return notReadyReason;
    }

    // ------------------------------------------------------------------ helpers

    /**
     * The turret travels more than 360 degrees, so an angle may be reachable two ways.
     * Returns the reachable servo position closest to the current one, or NaN if none.
     */
    private double chooseTurretPosition(double relativeDeg) {
        return chooseTurretPosition(relativeDeg,
                Double.isNaN(lastTurretPosition) ? TURRET_FORWARD_POSITION : lastTurretPosition);
    }

    /**
     * Where the ball leaves from for a robot-center pose: the turret axis (LaunchSubsystem.TURRET_AXIS_*,
     * rotated by the heading), or the center itself if AIM_FROM_TURRET_AXIS is off. Same heading.
     */
    public static Pose2d launchPose(Pose2d center) {
        if (!AIM_FROM_TURRET_AXIS) return center;
        double h = center.getHeading(), c = Math.cos(h), s = Math.sin(h);
        double f = LaunchSubsystem.TURRET_AXIS_FORWARD_IN, l = LaunchSubsystem.TURRET_AXIS_LEFT_IN;
        return new Pose2d(center.getX() + f * c - l * s, center.getY() + f * s + l * c, center.getRotation());
    }

    /** Smooths the odometry velocity and estimates the turn rate (heading change per loop). */
    private void updateMotionEstimate(Pose2d pose) {
        long now = System.nanoTime();
        double a = Math.max(0, Math.min(1, MOVING_VELOCITY_SMOOTHING));
        Translation2d v = odometry.getFieldVelocity();
        double h = pose.getHeading();
        // Bad-pose guard: a NaN would stay in the smoothed values forever, so skip it (and clear any that got in).
        if (!Double.isFinite(smoothVx) || !Double.isFinite(smoothVy) || !Double.isFinite(smoothOmega)) {
            smoothVx = smoothVy = smoothOmega = 0;
        }
        if (v == null || !Double.isFinite(v.getX()) || !Double.isFinite(v.getY()) || !Double.isFinite(h)) {
            lastHeadingRad = Double.NaN; // restart the turn rate on the next good pose
            return;
        }
        smoothVx += a * (v.getX() - smoothVx);
        smoothVy += a * (v.getY() - smoothVy);
        if (!Double.isNaN(lastHeadingRad) && lastMotionNs != 0 && now > lastMotionNs) {
            double dh = Math.toRadians(normalizeDeg(Math.toDegrees(h - lastHeadingRad)));
            double dt = (now - lastMotionNs) / 1e9;
            double omega = Math.abs(dh) > Math.PI / 2 ? smoothOmega : dh / dt; // a big jump is a pose reset
            smoothOmega += a * (omega - smoothOmega);
        }
        lastHeadingRad = h;
        lastMotionNs = now;
    }

    /** Field velocity of the turret axis: robot velocity + omega x (turret offset rotated by the heading). */
    private Translation2d turretFieldVelocity(double headingRad) {
        if (!MOVING_USE_ROTATION || !AIM_FROM_TURRET_AXIS) return new Translation2d(smoothVx, smoothVy);
        double c = Math.cos(headingRad), sn = Math.sin(headingRad);
        double f = LaunchSubsystem.TURRET_AXIS_FORWARD_IN, l = LaunchSubsystem.TURRET_AXIS_LEFT_IN;
        double offX = f * c - l * sn, offY = f * sn + l * c;
        return new Translation2d(smoothVx - smoothOmega * offY, smoothVy + smoothOmega * offX);
    }

    /** {@code p} (the turret pose) moved {@code dt} seconds ahead with the current velocity and turn rate. */
    private Pose2d predictPose(Pose2d p, double dt) {
        if (dt <= 0) return p;
        Translation2d v = turretFieldVelocity(p.getHeading());
        return new Pose2d(p.getX() + v.getX() * dt, p.getY() + v.getY() * dt,
                new com.arcrobotics.ftclib.geometry.Rotation2d(p.getHeading() + smoothOmega * dt));
    }

    /** Flight time for a distance: FLIGHT_TIME_S interpolated (end rows held), or distance / BALL_SPEED_IN_PER_SEC. */
    public static double flightTimeForDistance(double distance) {
        int n = Math.min(FLIGHT_TIME_DISTANCES_IN.length, FLIGHT_TIME_S.length);
        if (n == 0) return BALL_SPEED_IN_PER_SEC > 0 ? distance / BALL_SPEED_IN_PER_SEC : 0;
        if (SMOOTH_SHOT_CURVE) return ShotCurve.value(FLIGHT_TIME_DISTANCES_IN, FLIGHT_TIME_S, n, distance, false); // end rows held
        if (distance <= FLIGHT_TIME_DISTANCES_IN[0]) return FLIGHT_TIME_S[0];
        for (int i = 1; i < n; i++) {
            if (distance <= FLIGHT_TIME_DISTANCES_IN[i]) {
                double t = (distance - FLIGHT_TIME_DISTANCES_IN[i - 1]) / (FLIGHT_TIME_DISTANCES_IN[i] - FLIGHT_TIME_DISTANCES_IN[i - 1]);
                return FLIGHT_TIME_S[i - 1] + t * (FLIGHT_TIME_S[i] - FLIGHT_TIME_S[i - 1]);
            }
        }
        return FLIGHT_TIME_S[n - 1];
    }

    /** Smoothed robot turn rate (deg/s) and turret-axis speed (in/s), for telemetry / tuners. */
    public double getTurnRateDegPerSec() {
        return Math.toDegrees(smoothOmega);
    }

    /** Servo position change per degree of turret rotation (CCW positive when TURRET_DIRECTION = +1). */
    public static double turretPositionPerDegree() {
        return TURRET_DIRECTION * LaunchSubsystem.GEAR_RATIO / LaunchSubsystem.TOTAL_SERVO_RANGE * TURRET_SCALING_FACTOR;
    }

    /**
     * Angle (deg, CCW from robot forward, in (-180, 180]) the turret must point to face {@code aimPoint}.
     */
    public static double relativeTurretDeg(Pose2d pose, Translation2d aimPoint) {
        double dx = aimPoint.getX() - pose.getX();
        double dy = aimPoint.getY() - pose.getY();
        double bearingDeg = Math.toDegrees(Math.atan2(dy, dx));
        return normalizeDeg(bearingDeg - Math.toDegrees(pose.getHeading()));
    }

    /** Inverse of the aiming math: turret angle (deg, CCW from robot forward) for a servo position. */
    public static double turretPositionToRelativeDeg(double position) {
        return (position - TURRET_FORWARD_POSITION) / turretPositionPerDegree();
    }

    /**
     * Pure version of the turret choice: the reachable servo position for {@code relativeDeg}
     * closest to {@code current}, or NaN if no wrap lands inside [TURRET_MIN, TURRET_MAX].
     */
    public static double chooseTurretPosition(double relativeDeg, double current) {
        double perDegree = turretPositionPerDegree();

        double best = Double.NaN;
        for (int wrap = -1; wrap <= 1; wrap++) {
            double candidate = TURRET_FORWARD_POSITION + (relativeDeg + 360.0 * wrap) * perDegree;
            if (candidate < LaunchSubsystem.TURRET_MIN || candidate > LaunchSubsystem.TURRET_MAX) continue;
            if (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current)) {
                best = candidate;
            }
        }
        return best;
    }

    /**
     * Moves the turret position estimate toward the last command at TURRET_SERVO_RPM and
     * returns true once it has arrived and TURRET_SETTLE_MS has passed since arriving.
     */
    private boolean updateTurretSettled() {
        long now = nowMs();
        double dtSec = (now - lastEstimateMs) / 1000.0;
        lastEstimateMs = now;

        if (Double.isNaN(lastTurretPosition)) return false;
        if (Double.isNaN(estimatedTurretPosition)) estimatedTurretPosition = lastTurretPosition;

        double error = lastTurretPosition - estimatedTurretPosition;
        double speed = turretSpeedPosPerSec();
        double step = speed * dtSec;
        if (speed <= 0 || Math.abs(error) <= step) {
            estimatedTurretPosition = lastTurretPosition;
        } else {
            estimatedTurretPosition += Math.signum(error) * step;
        }

        boolean arrived = Math.abs(lastTurretPosition - estimatedTurretPosition) <= TURRET_SETTLE_THRESHOLD;
        if (!arrived) turretArrivedAtMs = now; // still travelling: the settle clock starts on arrival
        return arrived && now - turretArrivedAtMs >= TURRET_SETTLE_MS;
    }

    /** Estimated current turret servo position (for telemetry / tests). */
    public double getEstimatedTurretPosition() {
        return estimatedTurretPosition;
    }

    /** Launch transfer power from SHOT_TRANSFER_POWERS for the last shot distance; NaN if this command isn't running. */
    public static double getShotTransferPower() {
        return currentTransferPower;
    }

    /** SHOT_TRANSFER_POWERS interpolated between rows, end rows held; NaN if the table is empty. */
    public static double transferPowerForDistance(double distance) {
        int n = Math.min(SHOT_DISTANCES_IN.length, SHOT_TRANSFER_POWERS.length);
        if (n == 0 || Double.isNaN(distance)) return n == 0 ? Double.NaN : SHOT_TRANSFER_POWERS[0];
        if (distance <= SHOT_DISTANCES_IN[0]) return SHOT_TRANSFER_POWERS[0];
        for (int i = 1; i < n; i++) {
            if (distance <= SHOT_DISTANCES_IN[i]) {
                double t = (distance - SHOT_DISTANCES_IN[i - 1]) / (SHOT_DISTANCES_IN[i] - SHOT_DISTANCES_IN[i - 1]);
                return SHOT_TRANSFER_POWERS[i - 1] + t * (SHOT_TRANSFER_POWERS[i] - SHOT_TRANSFER_POWERS[i - 1]);
            }
        }
        return SHOT_TRANSFER_POWERS[n - 1];
    }

    /** Extrapolation floor: MIN_SHOT_RPM, but never above the lowest tuned row (first n rows of SHOT_RPMS). */
    private static double shotRpmFloor(int n) {
        double lowestRow = Double.MAX_VALUE;
        for (int i = 0; i < n; i++) lowestRow = Math.min(lowestRow, SHOT_RPMS[i]);
        return Math.min(MIN_SHOT_RPM, lowestRow);
    }

    /**
     * Extrapolation must never run backwards (2026-12-10): closer than the table the RPM may only go down from the
     * first row, farther than it only up from the last row. If the end rows slope the wrong way (e.g. 51.1 in at
     * 1475 and 54.2 in at 1460, within tuning noise), the end row's RPM is held instead.
     */
    private static double holdEndIfBackwards(double distance, double rpm, int n) {
        if (distance < SHOT_DISTANCES_IN[0]) return Math.min(rpm, SHOT_RPMS[0]);
        if (distance > SHOT_DISTANCES_IN[n - 1]) return Math.max(rpm, SHOT_RPMS[n - 1]);
        return rpm;
    }

    /**
     * Shot table RPM for a distance: the smooth curve through the rows (SMOOTH_SHOT_CURVE) or straight
     * lines between them. Outside the table: extrapolated (EXTRAPOLATE_SHOT_RPM, limited to
     * MIN/MAX_SHOT_RPM) or the end RPM.
     */
    static double rpmForDistance(double distance) {
        int n = Math.min(SHOT_DISTANCES_IN.length, SHOT_RPMS.length);
        if (n == 0) return 0;
        if (SMOOTH_SHOT_CURVE) {
            boolean outside = distance < SHOT_DISTANCES_IN[0] || distance > SHOT_DISTANCES_IN[n - 1];
            double rpm = ShotCurve.value(SHOT_DISTANCES_IN, SHOT_RPMS, n, distance, EXTRAPOLATE_SHOT_RPM);
            return outside && EXTRAPOLATE_SHOT_RPM ? Math.max(shotRpmFloor(n), Math.min(MAX_SHOT_RPM, holdEndIfBackwards(distance, rpm, n))) : rpm;
        }
        if (EXTRAPOLATE_SHOT_RPM && n >= 2 && (distance < SHOT_DISTANCES_IN[0] || distance > SHOT_DISTANCES_IN[n - 1])) {
            int a = distance < SHOT_DISTANCES_IN[0] ? 0 : n - 2;
            double span = SHOT_DISTANCES_IN[a + 1] - SHOT_DISTANCES_IN[a];
            double slope = span > 0 ? (SHOT_RPMS[a + 1] - SHOT_RPMS[a]) / span : 0;
            double rpm = SHOT_RPMS[a] + (distance - SHOT_DISTANCES_IN[a]) * slope;
            return Math.max(shotRpmFloor(n), Math.min(MAX_SHOT_RPM, holdEndIfBackwards(distance, rpm, n)));
        }
        if (distance <= SHOT_DISTANCES_IN[0]) return SHOT_RPMS[0];
        for (int i = 1; i < n; i++) {
            if (distance <= SHOT_DISTANCES_IN[i]) {
                double t = (distance - SHOT_DISTANCES_IN[i - 1]) / (SHOT_DISTANCES_IN[i] - SHOT_DISTANCES_IN[i - 1]);
                return SHOT_RPMS[i - 1] + t * (SHOT_RPMS[i] - SHOT_RPMS[i - 1]);
            }
        }
        return SHOT_RPMS[n - 1];
    }

    public static double normalizeDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }
}
