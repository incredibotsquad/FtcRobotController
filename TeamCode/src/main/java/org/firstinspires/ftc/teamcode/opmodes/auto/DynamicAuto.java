package org.firstinspires.ftc.teamcode.opmodes.auto;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Incredibot;
import org.firstinspires.ftc.teamcode.commands.LaunchBallsCommand;
import org.firstinspires.ftc.teamcode.commands.TurretVisionCorrection;
import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.common.CrossOpModeStorage;
import org.firstinspires.ftc.teamcode.common.HiveCell;
import org.firstinspires.ftc.teamcode.common.HiveState;
import org.firstinspires.ftc.teamcode.common.LaunchTargets;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

import java.util.ArrayList;
import java.util.List;

/**
 * Cycle autonomous: launch, intake, come back, launch again, moving to the next launch point only
 * once the Limelight has seen the current CELL TIP. Configured on the Driver Station in INIT
 * ({@link AutoPlan}): alliance, start side, a sequence of launch points and a sequence of intake
 * points, each reached by a straight line or a spline.
 *
 * LEFT / RIGHT (start, launch points, CELLS, park) are as seen by the drivers from behind their
 * alliance wall ({@link Side}), so the same plan means the same thing for red and blue: RIGHT is
 * red's audience-wall side, and blue's matching side (physically the far wall). Only LB / RB
 * changes between alliances. GARDEN and FLOWERS are named per alliance already.
 *
 * The cycle:
 *  0. LAUNCH_FROM_START (default on): launch the preloads from the start pose into the first launch
 *     point's CELL (waiting for it to be up), then go to step 3. Coming back to the first launch
 *     point after that intake point runs the TIP check, as if the robot had launched there (also when
 *     it was the only intake point: FINAL_LAUNCH_AT_LEFT_SPOT_3 doesn't apply to that trip).
 *  1. Drive to the current launch point (the first one, with the 4 preloads, if not LAUNCH_FROM_START).
 *  2. At the launch point:
 *     - its CELL is up (HiveState, kept current by the Limelight): launch (LaunchBallsCommand at
 *       once, as TeleOp's RB; WAIT_BEFORE_LAUNCH true = first wait for the launcher to be ready,
 *       up to READY_TIMEOUT_MS);
 *     - its CELL is down and we have already launched here: the HIVE tipped, so the current launch
 *       point is done; go to step 1 with the next launch point;
 *     - its CELL is down and we haven't launched here yet: wait for it to come up.
 *  3. After a launch, drive to the next intake point, intake (bar down if the point needs it) until
 *     full or GARDEN_WAIT_MS (FLOWER_WAIT_MS at a FLOWER). If the bar is down, back straight out to
 *     the approach pose; at a FLOWER then push back in FLOWER_PUSH_IN_IN (bar down, intake running,
 *     unless the count reads 4) so the bar pushes the ball trapped behind it into the intake, and hold
 *     FLOWER_PUSH_IN_HOLD_MS; at the GARDEN also rock forward and back ROCK_COUNT times (0 by default;
 *     bar still down, so the bar keeps the elements in front of the intake while they get pulled
 *     in); then raise it. Then go back to the current launch point (step 2). The GARDEN currently
 *     uses no bar (Poses.GARDEN_NEEDS_BAR false): it drives in and stays (holding) at the intake
 *     pose for GARDEN_WAIT_MS (500), leaving early once full; no rocking (ROCK_COUNT 0; set it > 0
 *     in Panels to rock from the intake pose again: back ROCK_DISTANCE_IN, forward again, stopping
 *     as soon as the count reads 4); no back-out.
 *     With 0 artifacts it never heads for a launch point (REFILL_BEFORE_LAUNCH): it goes to the
 *     closest unused intake point first.
 * With FINAL_LAUNCH_AT_LEFT_SPOT_3, the trip after the LAST intake point goes to LEFT spot 3
 * (straight line) for the final launch instead of the current launch point, but only when the robot
 * is on the LEFT side then (e.g. after the rear-wall FLOWER); no HiveState check before going, the
 * usual first-visit check runs there. On the RIGHT side (GARDEN, alliance-wall FLOWER) it never
 * heads for LEFT spot 3 (a partner may be parked in the LOADING ZONE there): it goes back to the
 * current launch point as after any other intake point (2026-12-11).
 * When a sequence runs out (no next launch or intake point), the robot parks.
 *
 * Park: the OpMode keeps its own AUTO_LENGTH_S clock from START. In the last PARK_WINDOW_S
 * seconds (PARK_WINDOW_THROUGH_S with THROUGH from the RIGHT side: that park goes through the HIVE
 * lane) parking trumps launching (2026-12-11): it starts no new launch and drives to no launch point,
 * it goes to the LOADING ZONE. A launch already running (LAUNCHING) finishes first, then it parks.
 * An intake in progress stops (backing out first if the bar is down); waits at a launch point (for
 * the CELL, the launcher, the settle, the TIP check) and plan delays end there too.
 *
 * INIT controls (gamepad 1 or 2); nothing is commanded until START (G304.H / G403). At START the
 * intake bar is commanded up and held there except at intake points that need it:
 *   LB / RB          - alliance RED / BLUE
 *   Dpad up / down   - start on the RIGHT (red: audience wall) / LEFT (red: far wall)
 *   L / R stick press - park at the LEFT / RIGHT end of the LOADING ZONE
 *   Left stick up/down  - delay after START, +/- 0.5 s
 *   Right stick up/down - delay after the LAST point of the sequence being edited, +/- 0.5 s
 *                         (launch point: waits after each launch there; intake point: after intaking)
 *   L / R trigger    - between launch points across the HIVE, go AROUND it / THROUGH it
 *                      (spline through Poses.RED_CONTROL_AROUND_HIVE_AUDIENCE/_FAR, nearer-to-start
 *                      first (since 2026-12-11) / one path of straight lines via the HIVE lane
 *                      waypoints Poses.RED_THROUGH_HIVE_WAYPOINT_AUDIENCE / _FAR, own side's first,
 *                      no stop at them (since 2026-12-11);
 *                      replaces the leg's own line/spline for that move only)
 *   Y                - switch between editing the LAUNCH and the INTAKE sequence
 *   Dpad left/right  - choose a point
 *   A / X            - append it, reached by a straight LINE / a SPLINE
 *   Back             - remove the last point of the sequence being edited
 *   B                - clear the sequence being edited
 */
@Configurable
@Autonomous(name = "DynamicAuto", group = "Autonomous", preselectTeleOp = "IncredibotsMecanumDrive")
public class DynamicAuto extends LinearOpMode {

    // ---------------------------------------------------------------- tunables (Panels)
    public static double AUTO_LENGTH_S = 30;
    /** Park when this little time is left: parking trumps launching (only a launch already running finishes first). */
    public static double PARK_WINDOW_S = 3;
    /**
     * Park window instead of PARK_WINDOW_S when THROUGH is chosen in INIT and the park pose is on the
     * other side (both park poses are on the LEFT half, so: on the RIGHT side). Those parks go through
     * the HIVE lane: 144-192 in on paper (RIGHT spot 1 -> LEFT park 144, RIGHT spot 2 155, wall FLOWER
     * 164-172, GARDEN 184-192) vs 69-125 in AROUND, which PARK_WINDOW_S 3 s was set for. At ~45 in/s
     * average (82 in/s top speed, minus speeding up and braking) the longest takes ~4.3 s; 5 s leaves a
     * little margin (2026-12-11).
     */
    public static double PARK_WINDOW_THROUGH_S = 5;
    public static boolean PARK_WITH_SPLINE = false;

    /**
     * Autos launch like TeleOp (2026-12-12, all autos: DynamicAuto, LeftWallAuto / NoFlower, Right3Tip):
     * false = once the auto's strategy says "launch here now" (CELL up, TIP check passed, LeftWallAuto's
     * HIVE_UP_SETTLE_MS over, park window not reached), LaunchBallsCommand is scheduled at once, as
     * TeleOp's RB does; its own waits (steady flywheel, turret settled) are the only ones. true = the
     * old pre-launch wait (2026-11 .. 2026-12-11): isReadyToLaunch() up to READY_TIMEOUT_MS, the settle
     * check (SETTLE_BEFORE_LAUNCH ...) and the vision correction wait
     * (TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO), then LaunchBallsCommand with skipTurretWait()
     * (the auto had already waited for the turret estimate).
     */
    public static boolean WAIT_BEFORE_LAUNCH = false;
    /** WAIT_BEFORE_LAUNCH only: longest wait for LaunchSubsystem.isReadyToLaunch() once the CELL is up; then it fires anyway. */
    public static long READY_TIMEOUT_MS = 1500;
    /**
     * WAIT_BEFORE_LAUNCH only. Settle before launching (2026-11-20): the robot was still moving 1-3 in when a launch started,
     * which can shake artifacts out. A launch also waits until the pose has stayed within
     * SETTLE_MAX_MOVE_IN and SETTLE_MAX_TURN_DEG for SETTLE_MS (SettleCheck), giving up after
     * SETTLE_TIMEOUT_MS. READY_TIMEOUT_MS still fires anyway. Also used by LeftWallAuto.
     */
    public static boolean SETTLE_BEFORE_LAUNCH = true;
    public static double SETTLE_MAX_MOVE_IN = 0.5;
    public static double SETTLE_MAX_TURN_DEG = 1.0;
    public static long SETTLE_MS = 150;
    public static long SETTLE_TIMEOUT_MS = 1000;
    /** Back at a launch point we've already launched from: look at the HIVE this long before deciding if it tipped. */
    public static long TIP_CHECK_MS = 300;
    /**
     * Back at a launch point we've already launched from, the TIP decision needs a Limelight reading
     * of our HIVE taken after arriving (HiveState is only the last known state). Wait up to this
     * long for one.
     */
    public static long TIP_CHECK_TIMEOUT_MS = 500;
    /**
     * The TIP check also accepts a Limelight reading of our HIVE taken up to this long BEFORE
     * arriving (e.g. on the drive in, when the tags are often in view and drop out at the spot).
     * 0 = only readings taken after arriving.
     */
    public static long TIP_READING_MAX_AGE_MS = 1000;
    /**
     * No fresh reading by TIP_CHECK_TIMEOUT_MS: true = launch anyway (the CELL may have tipped),
     * false = treat the CELL as tipped and move on to the next launch point (or park if it was the
     * last one). Default false: launching at a CELL that may be down risks a G417 violation.
     */
    public static boolean LAUNCH_IF_TIP_UNCONFIRMED = false;

    /**
     * At the GARDEN the robot stays (holding) at the intake pose this long, or until full and done
     * intaking, then finishes the intake point (rocking first only if ROCK_COUNT > 0). Replaces
     * INTAKE_TIMEOUT_MS (1200), which only the GARDEN used. FLOWERS use FLOWER_WAIT_MS.
     */
    public static long GARDEN_WAIT_MS = 1000; // 2026-12-10 (was 500)
    public static long BAR_LOWER_TIMEOUT_MS = 600;

    /** A path counts as done once this close to its end (or when Pedro says it's done). */
    public static double PATH_END_TOLERANCE_IN = 2.0;
    /** Ignore "done" for this long after starting a path (lets the follower latch onto it). */
    public static long PATH_MIN_MS = 250;
    /**
     * Give up on a path after this long (e.g. blocked by another robot). A THROUGH crossing is one path
     * of up to 3 straight segments: it gets PATH_TIMEOUT_MS per segment (the same total as when each
     * segment was its own path).
     */
    public static long PATH_TIMEOUT_MS = 5000;
    /**
     * THROUGH: the robot (or the target) counts as already in the HIVE lane, so the lane waypoint on its
     * end is skipped (in line, or behind it), when it is within this of the line through the two
     * waypoints (Poses.RED_THROUGH_HIVE_WAYPOINT_*). 6 in covers RIGHT spot 1 / LEFT spot 1 (x 60) and
     * the RIGHT start (x 64).
     */
    public static double THROUGH_LANE_TOLERANCE_IN = 6.0;
    /**
     * THROUGH heading (since 2026-12-11, after a tip): the lane heading is 90 or 270 deg, whichever is
     * nearer the TARGET heading (a 0 / 180 target: the one nearer the start heading). The robot does the
     * big turn on the first segment, while it is still slow, completing it over this fraction of the way
     * to the first lane waypoint (or to where it passes it, if it starts in the lane), so heading lag is
     * caught up before the lane. 0.9 keeps the paper clearance from the HIVE frame at 4.0 in or more on
     * that segment (lower fractions turn the robot nearer the frame end from the alliance-wall FLOWER).
     * Was: lane heading nearest the start heading, so e.g. RIGHT spot 2 (90) -> LEFT spot 2 (270) spun
     * 180 deg at the far end while braking at full speed, and tipped. A robot that starts in the lane
     * already past the first waypoint keeps the old rule (no room to turn before the HIVE).
     */
    public static double THROUGH_ENTRY_TURN_FRACTION = 0.9;
    /**
     * THROUGH heading: the robot keeps the lane heading under the HIVE (6.6 in from the frame each side;
     * turned 45 deg it would be 2.7 in), then turns to the target heading (at most 90 deg with the rule
     * above) over this fraction of the last segment, from the second waypoint (completed before the
     * target, so it doesn't turn in place there).
     */
    public static double THROUGH_EXIT_TURN_FRACTION = 0.75;
    /**
     * After the park path, stop holding the park pose (zero power, motors in brake) once Pedro says
     * the path is done or PARK_RELEASE_MS after arriving, whichever is first. false = hold until the
     * OpMode ends (jiggles against the wall). Also used by LeftWallAuto and Right3Tip. With HOLD_POSITION
     * false (the default since 2026-12-12) the park path already ends stopped and braked; this then only
     * ends a park path Pedro hasn't finished (within PATH_END_TOLERANCE_IN) after PARK_RELEASE_MS.
     */
    public static boolean RELEASE_HOLD_AFTER_PARK = true;
    public static long PARK_RELEASE_MS = 500;
    /** Closer than this, just hold the target pose instead of building a path. */
    public static double MIN_PATH_LENGTH_IN = 1.0;
    /**
     * Speed for the straight drive from an intake point's approach pose into the intake pose, as a
     * fraction of the drive's tuned top forward speed (Constants.foresightConfig
     * maxAchievableForwardVelocity). 1 = no limit.
     */
    public static double INTAKE_DRIVE_IN_SPEED_FRACTION = 0.4;
    /** Same, for the GARDEN only (approach -> intake along the audience wall); the FLOWERS use the one above. 2026-12-09 (was 0.4). */
    public static double GARDEN_DRIVE_IN_SPEED_FRACTION = 0.4; // 0.22 briefly on 2026-12-09, back to 0.4 on 2026-12-10
    /**
     * At an intake point's approach pose, turn in place until facing the approach heading within
     * this before lowering the bar and driving in (e.g. after a path whose heading ended off).
     * Gives up after PATH_TIMEOUT_MS.
     */
    public static double INTAKE_APPROACH_HEADING_TOLERANCE_DEG = 10;

    /**
     * After backing out of an intake point with the bar down: rock forward (toward the intake pose)
     * and back to the approach pose this many times before raising the bar. Without the bar (the
     * GARDEN today): rock back and forward from the intake pose this many times after GARDEN_WAIT_MS.
     * 0 = no rocking (default since 2026-12-09, was 2: the robot just waits GARDEN_WAIT_MS).
     */
    public static int ROCK_COUNT = 0;
    /**
     * FLOWERS don't rock: the bar funnels the POLLEN into the intake, so the robot stays at the
     * FLOWER (intake pose) this long, or until full, instead of GARDEN_WAIT_MS. Then it backs out
     * to the approach pose and raises the bar.
     */
    public static long FLOWER_WAIT_MS = 2000; // 2026-12-10 (was 1200)
    /**
     * How far forward each rock goes. Rocks run along one field axis only: X when the robot faces
     * 0/180 deg, Y when it faces 90/270 (heading snapped to the nearest 90), from where the robot
     * stopped after backing out, so the other coordinate never changes.
     */
    public static double ROCK_DISTANCE_IN = 4.0;
    /** Rock speed as a fraction of the drive's top forward speed, like INTAKE_DRIVE_IN_SPEED_FRACTION. */
    public static double ROCK_SPEED_FRACTION = 0.4;
    /** A rock leg counts as done this close to its end (smaller than PATH_END_TOLERANCE_IN; the legs are short). */
    public static double ROCK_END_TOLERANCE_IN = 0.75;
    /**
     * Driving into an intake point or rocking: the leg counts as done once the robot has moved slower
     * than STALL_SPEED_IN_PER_SEC for STALL_MS (pushing against the wall, the POLLEN or a FLOWER), not
     * just at the path's end. The GARDEN intake pose is past the wall on purpose, so without this the
     * drive-in pushed for the whole PATH_TIMEOUT_MS (5 s) before intaking / rocking. Also used by
     * LeftWallAuto.
     */
    public static double STALL_SPEED_IN_PER_SEC = 2.0;
    /**
     * Backing out of an intake point with the bar down: the back-out counts as done this far from the
     * approach pose, so the next path starts while the robot is still moving instead of after it has
     * slowed to a stop at the approach pose (that stop looked like a wait at the FLOWER). The bar is
     * clear of the FLOWER by then. Also used by LeftWallAuto.
     */
    public static double BACK_OUT_END_TOLERANCE_IN = 6.0;
    public static long STALL_MS = 300;

    /**
     * FLOWER push-in (2026-12-12): after the bar-down back-out at a FLOWER, one ball often sat between
     * the robot and the bar and was left behind when the bar went up. So, before raising the bar, the
     * robot drives FORWARD this far (from where the back-out ended, along the approach -> intake line,
     * toward the FLOWER) with the bar still down and the intake running, so the bar pushes that ball
     * into the intake roller; then it stays FLOWER_PUSH_IN_HOLD_MS and raises the bar as before.
     * Skipped when the count already reads 4 (full: the intake motor is stopped and a push could bring
     * a 5th to the entry beam), and in the park window (the back-out then parks as before). Ends early
     * on full (the hold is skipped too, so it never pushes against SmartIntakeCommand's FULL eject),
     * on a stall (STALL_SPEED_IN_PER_SEC / STALL_MS, as the drive-ins), at the path end (within
     * ROCK_END_TOLERANCE_IN) or after FLOWER_PUSH_IN_TIMEOUT_MS. 0 = off. Used by every auto that
     * intakes at a FLOWER: DynamicAuto (both FLOWERS), LeftWallAuto, Right3Tip. Logged as "FLOWER push-in".
     */
    public static double FLOWER_PUSH_IN_IN = 2.5;
    /** Push-in speed as a fraction of the drive's top forward speed (like INTAKE_DRIVE_IN_SPEED_FRACTION): slow. */
    public static double FLOWER_PUSH_IN_SPEED_FRACTION = 0.3;
    /** Stay at the end of the push-in this long (bar down, intake running) before raising the bar. 0 = none. */
    public static long FLOWER_PUSH_IN_HOLD_MS = 200;
    /** Give up on the push-in drive after this long (the hold still runs). */
    public static long FLOWER_PUSH_IN_TIMEOUT_MS = 1500;

    /**
     * true = after the LAST intake point in the plan, the final launch is at LEFT spot 3
     * (Poses.RED_LAUNCH_FAR_CELL_3), reached by a straight line with linear heading, instead of
     * going back to the plan's current launch point, ONLY when the robot is on the LEFT side when the
     * last intake point is done (e.g. the rear-wall FLOWER); no HiveState check before going. Launches
     * there only if the LEFT CELL is up, like any first visit; then parks. On the RIGHT side (GARDEN,
     * alliance-wall FLOWER) it never goes there (a partner may be parked in the LOADING ZONE): back to
     * the plan's current launch point, normal TIP check (2026-12-11). false = always the plan's launch point.
     */
    public static boolean FINAL_LAUNCH_AT_LEFT_SPOT_3 = true;
    /**
     * true (2026-12-09) = launch the preloads from the start pose: after the start delay the robot
     * stays put, aims at the FIRST launch point's CELL and launches once that CELL is up (waits for it
     * otherwise, like a first visit). Then it goes to the first intake point and comes back to the
     * first launch point, where it already counts as launched-from, so it runs the TIP check there;
     * from then on the cycle is unchanged. The first launch point's plan delay runs after the start
     * launch too. false = drive to the first launch point with the preloads as before.
     */
    public static boolean LAUNCH_FROM_START = true;
    /**
     * LEFT spot 3 is partly inside the LOADING ZONE, so parking from there is no move at all: when
     * the auto would park while the robot is within LEFT_SPOT_3_PARK_RADIUS_IN of it, it just holds
     * and is done (2026-11-20). false = drive to the plan's park pose as before.
     */
    public static boolean LEFT_SPOT_3_COUNTS_AS_PARK = true;
    public static double LEFT_SPOT_3_PARK_RADIUS_IN = 6.0;
    /**
     * Never drive to a launch point empty (2026-11-20): when the robot would head for a launch point
     * with 0 artifacts (an intake point that picked nothing up, or moving on after a TIP), it goes
     * to the CLOSEST unused intake point first, then on to that launch point. With no intake point
     * left it parks. false = follow the plan order regardless.
     */
    public static boolean REFILL_BEFORE_LAUNCH = true;
    /**
     * All autos (DynamicAuto, LeftWallAuto / NoFlower, Right3Tip). false (since 2026-12-12, as TeleOp,
     * which doesn't hold while launching: DriveSubsystem.LAUNCH_HOLD_ENABLED off): no Pedro hold. A path
     * end stops with the motors braked (Follower.holdEnd off; Pedro's IDLE = Mecanum stop, brake with
     * manualBrakeMode, its default) and every "hold here" (start launch, plan delays, FLOWER push-in end,
     * park at LEFT spot 3, ...) stops instead. Only the turn in place at an intake approach pose still
     * uses Pedro's hold (no other way to turn in place), and it stops once the heading is reached. true
     * = Pedro holds the pose at every path end and wherever the auto stays put (as on 2026-11-07). Until
     * 2026-12-12 beginMatch() set holdEnd back to true, so false only changed the explicit holds (tried
     * on 2026-11-20 for the wobble; it didn't fix it).
     */
    public static boolean HOLD_POSITION = false;
    /**
     * GARDEN only (2026-12-12): Pedro still holds the end of the GARDEN drive-in path (the intake pose is 1.5 in
     * past the alliance wall, so the hold keeps pushing the robot into the corner for the corner POLLEN during
     * GARDEN_WAIT_MS), even with HOLD_POSITION false. Every other path follows HOLD_POSITION. Also used by Right3Tip.
     */
    public static boolean GARDEN_HOLD_AT_INTAKE = true;
    /**
     * true = show informational telemetry: the subsystems' readouts (drive, odometry, intake,
     * launcher, Limelight) in INIT and during the run, plus the run status (state, points, time
     * left). false = INIT shows only the plan editor, and the run shows nothing. The log
     * (tag DynamicAuto) is written either way.
     */
    public static boolean SHOW_TELEMETRY = false;

    private static final String TAG = "DynamicAuto";

    private enum State {
        DRIVE_TO_LAUNCH, AT_LAUNCH, LAUNCHING,
        DRIVE_TO_INTAKE, LOWER_BAR, DRIVE_INTO_INTAKE, INTAKING, BACK_OUT_OF_INTAKE,
        FLOWER_PUSH_IN, FLOWER_PUSH_IN_HOLD,
        ROCK_FORWARD, ROCK_BACK,
        WAIT, DRIVE_TO_PARK, DONE
    }

    private enum Editing { LAUNCH, INTAKE }

    // ---------------------------------------------------------------- run state
    private Incredibot robot;
    private LimelightHealth llHealth;
    private Follower follower;
    private Poses poses;
    private boolean mechanisms;

    private List<AutoPlan.Leg<LaunchPoint>> launchLegs;
    private List<AutoPlan.Leg<IntakePoint>> intakeLegs;
    private int launchIndex = 0;
    private int intakeIndex = 0;
    /** We have launched from the current launch point at least once. */
    private boolean launchedHere = false;
    /** AT_LAUNCH / LAUNCHING are at the start pose (LAUNCH_FROM_START), not at a launch point. */
    private boolean atStartLaunch = false;
    /** After the start launch: the next trip from an intake point goes to the first launch point (TIP check), never LEFT spot 3. */
    private boolean returnToFirstLaunch = false;

    private State state = State.DONE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean followingPath = false;
    /** The next path started is the GARDEN drive-in: hold its end (GARDEN_HOLD_AT_INTAKE). */
    private boolean gardenHoldNextPath = false;
    /** Segments in the path being followed (a THROUGH crossing has up to 3); "within tolerance" only counts on the last. */
    private int pathSegments = 1;
    /** The current path's timeout: PATH_TIMEOUT_MS per segment. */
    private long pathTimeoutMs = PATH_TIMEOUT_MS;
    /** DRIVE_TO_INTAKE: stateTimer time the path ended and the turn in place at the approach began. */
    private double turnStartMs = 0;
    private final SettleCheck settle = new SettleCheck();
    /** Wait for the Limelight aim correction before a launch (TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO). */
    private final TurretVisionCorrection.LaunchWait correctionWait = new TurretVisionCorrection.LaunchWait();
    private long cellUpSinceMs = -1;
    /** nowMs() when the robot reached the current launch point. */
    private long arrivedAtLaunchMs = 0;
    /** The TIP check at this visit has been decided (so the logs and waits run once). */
    private boolean tipChecked = false;
    private boolean barDown = false;
    /** Rocks finished at the current intake point. */
    private int rocksDone = 0;
    /** Where rocking starts and returns to (pose after backing out, heading snapped to 90 deg). */
    private Pose rockBase;
    /** Rocking from the intake pose (GARDEN without the bar) rather than from the approach pose. */
    private boolean rockFromIntake = false;
    /** stateTimer time the robot became slower than STALL_SPEED_IN_PER_SEC this state, or -1. */
    private double slowSinceMs = -1;
    /** FLOWER push-in: artifact count and nowMs() at its start, and how the last one went (DS). */
    private int pushInCountBefore = 0;
    private long pushInStartMs = 0;
    private String lastPushIn = "-";
    private LaunchBallsCommand launchCommand;
    private boolean parkStarted = false;
    private boolean parkHoldReleased = false;
    /** The end-of-auto bar lowering has been commanded. */
    /** WAIT state: how long, and what to do after. */
    private long waitMs = 0;
    private Runnable afterWait;
    private String status = "";
    /** Last status / up CELL written to the log, so waiting states log once, not every loop. */
    private String loggedStatus = "";
    private HiveCell loggedUpCell = null;

    @Override
    public void runOpMode() {
        DriveSubsystem.resetAutoPathLimits(); // also clears a slow path's cap left over from a run stopped mid-path
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        robot = new Incredibot(hardwareMap, panels);
        llHealth = new LimelightHealth(robot.limelightSubsystem);
        follower = robot.driveSubsystem.getFollower();
        follower.holdEnd.set(HOLD_POSITION); // this OpMode's follower only (a new one each OpMode)
        mechanisms = !Incredibot.DRIVE_ONLY_MODE;

        configureDuringInit(panels);
        if (isStopRequested()) return;

        // Global path speed cap (NONE unless DriveSubsystem.AUTO_DRIVE_SPEED_SCALE < 1) and accel / decel
        // limits / brake aggression (DriveSubsystem.AUTO_MAX_*), read at START.
        DriveSubsystem.applyAutoPathLimits();
        try {
            beginMatch();
            while (opModeIsActive() && !isStopRequested()) {
                CommandScheduler.getInstance().run();
                dropSubsystemTelemetry(panels);
                if (mechanisms) { // DRIVE_ONLY_MODE: the Limelight isn't registered after START
                    String llChange = llHealth.changeLogLine(AutoPlan.alliance);
                    if (llChange != null) log(llChange);
                }
                update();
                showStatus(panels);
            }
        } finally {
            DriveSubsystem.resetAutoPathLimits(); // never leave the auto's limits in the shared config
        }
        CommandScheduler.getInstance().reset();
    }

    // ================================================================ INIT: plan editing

    private void configureDuringInit(TelemetryManager panels) {
        Editing editing = Editing.LAUNCH;
        int launchChoice = 0;
        int intakeChoice = 0;
        LaunchPoint[] launchOptions = LaunchPoint.values();
        IntakePoint[] intakeOptions = IntakePoint.values();

        while (opModeInInit()) {
            if (pressed(Button.LB)) AutoPlan.alliance = AllianceColors.RED;
            if (pressed(Button.RB)) AutoPlan.alliance = AllianceColors.BLUE;
            if (pressed(Button.DPAD_UP)) AutoPlan.startSide = Side.RIGHT;
            if (pressed(Button.DPAD_DOWN)) AutoPlan.startSide = Side.LEFT;
            if (pressed(Button.LEFT_STICK)) AutoPlan.parkSide = Side.LEFT;
            if (pressed(Button.RIGHT_STICK)) AutoPlan.parkSide = Side.RIGHT;
            AutoPlan.startDelayMs = AutoPlan.clampDelay(AutoPlan.startDelayMs + stickSteps(true) * AutoPlan.DELAY_STEP_MS);
            int lastDelaySteps = stickSteps(false);
            if (triggerPressed(true)) AutoPlan.hiveRouteAround = true;
            if (triggerPressed(false)) AutoPlan.hiveRouteAround = false;
            if (pressed(Button.Y)) editing = editing == Editing.LAUNCH ? Editing.INTAKE : Editing.LAUNCH;

            int step = (pressed(Button.DPAD_RIGHT) ? 1 : 0) - (pressed(Button.DPAD_LEFT) ? 1 : 0);
            boolean addLine = pressed(Button.A);
            boolean addSpline = pressed(Button.X);
            boolean removeLast = pressed(Button.BACK);
            boolean clear = pressed(Button.B);

            if (editing == Editing.LAUNCH) {
                launchChoice = Math.floorMod(launchChoice + step, launchOptions.length);
                if (addLine || addSpline) AutoPlan.addLaunch(launchOptions[launchChoice], addSpline);
                if (removeLast) AutoPlan.removeLast(AutoPlan.launchPoints);
                AutoPlan.adjustLastDelay(AutoPlan.launchPoints, lastDelaySteps);
                if (clear) AutoPlan.launchPoints.clear();
            } else {
                intakeChoice = Math.floorMod(intakeChoice + step, intakeOptions.length);
                if (addLine || addSpline) AutoPlan.addIntake(intakeOptions[intakeChoice], addSpline);
                if (removeLast) AutoPlan.removeLast(AutoPlan.intakePoints);
                AutoPlan.adjustLastDelay(AutoPlan.intakePoints, lastDelaySteps);
                if (clear) AutoPlan.intakePoints.clear();
            }

            CommandScheduler.getInstance().run(); // subsystem periodic() only (lights, pose); nothing moves
            dropSubsystemTelemetry(panels);

            boolean red = AutoPlan.isRed();
            String choice = editing == Editing.LAUNCH
                    ? launchOptions[launchChoice].label()
                    : describe(intakeOptions[intakeChoice], red);
            panels.addLine("=== DYNAMIC AUTO (cycle) ===");
            panels.addLine(llHealth.line(AutoPlan.alliance)); // follows the alliance choice
            if (!mechanisms) panels.addLine("DRIVE_ONLY_MODE: paths only, no launching or bar");
            panels.addData("Alliance (LB red / RB blue)", AutoPlan.alliance);
            panels.addData("Start (dpad up RIGHT / down LEFT)", AutoPlan.startSide);
            panels.addData("Start delay (left stick up/down)", String.format("%.1f s", AutoPlan.startDelayMs / 1000.0));
            panels.addData("Park (L/R stick press)", AutoPlan.parkLabel());
            panels.addLine("LEFT / RIGHT: as seen by the drivers, from behind your alliance wall");
            panels.addData("Launch-to-launch (L/R trigger)", AutoPlan.hiveRouteLabel());
            panels.addData("Park window (parks, no new launch)", AutoPlan.hiveRouteAround ? String.format("%.1f s", PARK_WINDOW_S)
                    : String.format("%.1f s, %.1f s from the RIGHT side (THROUGH)", PARK_WINDOW_S, PARK_WINDOW_THROUGH_S));
            panels.addData("Up CELL at start", sideName(startUpCell()));
            panels.addData("Preloads launched from", LAUNCH_FROM_START ? "the start pose (LAUNCH_FROM_START)"
                    : "the first launch point");
            panels.addData("Final launch (after last intake)", FINAL_LAUNCH_AT_LEFT_SPOT_3
                    ? LaunchPoint.LEFT_SPOT_3.label() + " if on the LEFT side, else plan's launch point" : "plan's launch point");
            panels.addLine("-------------------------------");
            panels.addData("Editing (Y)", editing);
            panels.addData("Point (dpad L/R)", choice);
            panels.addLine("A = add (line), X = add (spline), Back = remove last, B = clear");
            panels.addLine("Right stick up/down = delay after the last point");
            panels.addLine("------ LAUNCH points ------");
            listLaunch(panels);
            panels.addLine("------ INTAKE points ------");
            listIntake(panels, red);
            String warning = planWarning();
            if (!warning.isEmpty()) panels.addLine(">> " + warning);
            panels.update(telemetry);
        }
    }

    private void listLaunch(TelemetryManager panels) {
        if (AutoPlan.launchPoints.isEmpty()) panels.addLine("(none)");
        for (int i = 0; i < AutoPlan.launchPoints.size(); i++) {
            AutoPlan.Leg<LaunchPoint> leg = AutoPlan.launchPoints.get(i);
            panels.addLine((i + 1) + ". " + leg.point.label() + " [" + leg.moveLabel() + "]");
        }
    }

    private void listIntake(TelemetryManager panels, boolean red) {
        if (AutoPlan.intakePoints.isEmpty()) panels.addLine("(none)");
        for (int i = 0; i < AutoPlan.intakePoints.size(); i++) {
            AutoPlan.Leg<IntakePoint> leg = AutoPlan.intakePoints.get(i);
            panels.addLine((i + 1) + ". " + describe(leg.point, red) + " [" + leg.moveLabel() + "]");
        }
    }

    private static String describe(IntakePoint p, boolean red) {
        return p.label(red) + (p.needsBar() ? " (bar)" : "");
    }

    private static String planWarning() {
        if (AutoPlan.launchPoints.isEmpty()) return "No launch points: the robot will only park.";
        if (AutoPlan.launchPoints.get(0).point.cell(AutoPlan.isRed()) != startUpCell()) {
            return "First launch CELL is down at the start: the robot waits there until it is up.";
        }
        return "";
    }

    /** A physical CELL (HiveState / LaunchTargets) as the driver's LEFT / RIGHT. */
    private static String sideName(HiveCell cell) {
        return Side.of(cell, AutoPlan.isRed()).toString();
    }

    /** The up CELL of our HIVE as LEFT / RIGHT. */
    private static String upSide() {
        return sideName(HiveState.getUpCell(AutoPlan.alliance));
    }

    private static HiveCell startUpCell() {
        return AutoPlan.isRed() ? HiveState.RED_START_UP_CELL : HiveState.BLUE_START_UP_CELL;
    }

    // ================================================================ START

    private void beginMatch() {
        boolean red = AutoPlan.isRed();
        CrossOpModeStorage.allianceColor = AutoPlan.alliance; // TeleOp aims at our HIVE afterwards
        poses = new Poses(red);
        launchLegs = new ArrayList<>(AutoPlan.launchPoints);
        intakeLegs = new ArrayList<>(AutoPlan.intakePoints);

        robot.initialize(Incredibot.OpModeType.AUTO, null, null); // preload count 4, HiveState reset
        follower.holdEnd.set(HOLD_POSITION); // was always true here, so HOLD_POSITION false was ignored (fixed 2026-12-12)

        // Hold the intake bar up from START; it stays up except while at an intake point that
        // needs it. Not done in INIT: the bar servos stay unpowered until START.
        if (mechanisms) robot.intakeBarSubsystem.raise();

        Pose start = poses.start(AutoPlan.startSide);
        robot.odometrySubsystem.resetPose(start.x(), start.y(), Math.toDegrees(start.heading()));

        matchTimer.reset();
        log("START " + AutoPlan.alliance + ", start " + AutoPlan.startSide + ", start pose " + fmt(start)
                + ", up CELL " + upSide() + " (physical " + HiveState.getUpCell(AutoPlan.alliance) + ")"
                + String.format(", start delay %.1f s", AutoPlan.startDelayMs / 1000.0)
                + ", park " + AutoPlan.parkLabel() + ", launch-to-launch " + AutoPlan.hiveRouteLabel()
                + ", park window " + (AutoPlan.hiveRouteAround ? PARK_WINDOW_S + " s"
                        : PARK_WINDOW_S + " s (" + PARK_WINDOW_THROUGH_S + " s from the RIGHT side, PARK_WINDOW_THROUGH_S)")
                + ", mechanisms " + (mechanisms ? "on" : "off (DRIVE_ONLY_MODE)")
                + ", " + DriveSubsystem.autoPathLimitsLabel());
        log("PLAN launch: " + launchPlanText() + " | intake: " + intakePlanText(red));
        log("Limelight at START: " + llHealth.logLine(AutoPlan.alliance));
        loggedUpCell = HiveState.getUpCell(AutoPlan.alliance);
        if (launchLegs.isEmpty()) {
            setState(State.DONE, "no launch points: waiting to park");
        } else {
            waitThen(AutoPlan.startDelayMs, "after START",
                    LAUNCH_FROM_START && mechanisms ? this::launchFromStart : this::driveToLaunchPoint);
        }
    }

    // ================================================================ cycle

    private void update() {
        HiveCell upCell = HiveState.getUpCell(AutoPlan.alliance);
        if (upCell != loggedUpCell) {
            log("HIVE up CELL changed " + (loggedUpCell == null ? "?" : sideName(loggedUpCell)) + " -> "
                    + sideName(upCell) + " (Limelight)");
            loggedUpCell = upCell;
        }

        // Parking trumps launching (2026-12-11): in the park window nothing new starts. Only a launch
        // already running (LAUNCHING) and the bar-down back-out finish first; both park when done.
        if (!parkStarted && parkTime() && state != State.LAUNCHING && state != State.BACK_OUT_OF_INTAKE) {
            parkNow();
            return;
        }

        switch (state) {
            case DRIVE_TO_LAUNCH:
                if (pathDone()) {
                    cellUpSinceMs = -1;
                    arrivedAtLaunchMs = nowMs();
                    tipChecked = false;
                    setState(State.AT_LAUNCH, "arrived at " + currentLaunch().point.label()
                            + (launchedHere ? ", already launched here: will check for a TIP" : ", first visit"));
                }
                break;

            case AT_LAUNCH:
                updateAtLaunchPoint();
                break;

            case LAUNCHING:
                if (!launchCommand.isScheduled()) {
                    robot.applyLaunchRelocalizeNow(); // before the next path is built from follower.pose()
                    // From the start pose this counts as launching at the first launch point: the next
                    // visit there (after the first intake point) runs the TIP check.
                    launchedHere = true;
                    String where = atStartLaunch ? "the start pose" : currentLaunch().point.label();
                    if (atStartLaunch) returnToFirstLaunch = true;
                    atStartLaunch = false;
                    log("launch finished after " + ms(stateTimer) + " at " + where + ", "
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts left");
                    if (parkTime()) startPark("park window reached during the launch (" + parkWindowLabel() + ")");
                    else waitThen(currentLaunch().delayMs, "after launching at " + where,
                            this::driveToIntakePoint);
                }
                break;

            case DRIVE_TO_INTAKE:
                if (followingPath && !pathDone()) break;
                if (followingPath) turnStartMs = stateTimer.milliseconds(); // the turn timeout starts now, not at the path start
                followingPath = false; // path over (stopped, or Pedro holds its end pose with HOLD_POSITION): turn in place if needed
                if (approachHeadingReached()) {
                    if (mechanisms && currentIntake().point.needsBar()) {
                        robot.intakeBarSubsystem.lower();
                        barDown = true;
                        setState(State.LOWER_BAR, "at approach, " + currentIntake().point + " needs the bar: lowering it");
                    } else {
                        driveIntoIntakePoint();
                    }
                }
                break;

            case LOWER_BAR:
                if (robot.intakeBarSubsystem.isAtTarget() || stateTimer.milliseconds() >= BAR_LOWER_TIMEOUT_MS) {
                    log("bar " + (robot.intakeBarSubsystem.isAtTarget() ? "down" : "lower timed out (BAR_LOWER_TIMEOUT_MS)")
                            + " after " + ms(stateTimer));
                    driveIntoIntakePoint();
                }
                break;

            case DRIVE_INTO_INTAKE:
                // At a FLOWER, a full count while still driving in ends the drive-in: INTAKING sees full
                // on the next loop and leaves straight away (it used to push on until the path ended).
                if (isFlower(currentIntake().point) && robot.intakeSubsystem.isFull()) {
                    log("full (" + robot.intakeSubsystem.getArtifactCount() + ") while driving into the FLOWER");
                    setState(State.INTAKING, "full during the drive-in: leaving the FLOWER");
                } else if (pathDone() || stalled()) setState(State.INTAKING, "at intake pose, intaking"
                        + (isFlower(currentIntake().point) ? " (FLOWER: waiting up to " + FLOWER_WAIT_MS + " ms)" : "") + " ("
                        + robot.intakeSubsystem.getArtifactCount() + " artifacts)");
                break;

            case INTAKING:
                boolean flower = isFlower(currentIntake().point);
                long intakeTimeoutMs = flower ? FLOWER_WAIT_MS : GARDEN_WAIT_MS;
                // At a FLOWER, move on as soon as the count reads full (the 4th is in the gap; the PACK run
                // finishes while the robot backs out). At the GARDEN wait for the PACK run too.
                boolean full = flower ? robot.intakeSubsystem.isFull() : robot.intakeSubsystem.isFullAndDoneIntaking();
                if (full || stateTimer.milliseconds() >= intakeTimeoutMs) {
                    log("intake done: " + (full ? "full"
                            : flower ? "FLOWER wait over (FLOWER_WAIT_MS)" : "GARDEN wait over (GARDEN_WAIT_MS)")
                            + " after " + ms(stateTimer) + ", "
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts");
                    if (barDown) {
                        // Back straight out to the approach pose with the bar still down, then raise it.
                        driveTo(poses.intakeApproach(currentIntake().point), null, false);
                        setState(State.BACK_OUT_OF_INTAKE, "bar is down: backing out to the approach pose");
                    } else if (!flower && !full && ROCK_COUNT > 0) {
                        // GARDEN without the bar: the robot is at the intake pose against the wall, so each
                        // rock goes back ROCK_DISTANCE_IN and forward to the intake pose again.
                        startRocking(true);
                    } else {
                        if (!flower) log("no rocking: " + (full ? "full" : "ROCK_COUNT is 0"));
                        finishIntakePoint();
                    }
                }
                break;

            case BACK_OUT_OF_INTAKE:
                if (pathDone(BACK_OUT_END_TOLERANCE_IN)) {
                    rocksDone = 0;
                    if (parkTime()) {
                        startPark("park window: backed out of " + currentIntake().point.label(AutoPlan.isRed())
                                + " (" + parkWindowLabel() + ")");
                        break;
                    }
                    if (isFlower(currentIntake().point)) {
                        // FLOWERS don't rock: push the ball trapped behind the bar in, then bar up, on to the launch point
                        if (!startFlowerPushIn()) finishIntakePoint();
                        break;
                    }
                    if (ROCK_COUNT <= 0 || robot.intakeSubsystem.isFull()) {
                        if (ROCK_COUNT > 0) log("full (" + robot.intakeSubsystem.getArtifactCount() + "): skipping the rocking");
                        finishIntakePoint();
                        break;
                    }
                    startRocking(false);
                }
                break;

            case FLOWER_PUSH_IN: {
                String end = flowerPushInEnd();
                if (end != null) {
                    holdHere(follower.pose());
                    followingPath = false;
                    if (robot.intakeSubsystem.isFull() || FLOWER_PUSH_IN_HOLD_MS <= 0) endFlowerPushIn(end);
                    else setState(State.FLOWER_PUSH_IN_HOLD, "FLOWER push-in " + end + ": holding "
                            + FLOWER_PUSH_IN_HOLD_MS + " ms, bar down, intake running ("
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts)");
                }
                break;
            }

            case FLOWER_PUSH_IN_HOLD:
                if (robot.intakeSubsystem.isFull()) endFlowerPushIn("full during the hold");
                else if (stateTimer.milliseconds() >= FLOWER_PUSH_IN_HOLD_MS) endFlowerPushIn("held " + FLOWER_PUSH_IN_HOLD_MS + " ms");
                break;

            case ROCK_FORWARD:
                if (stopRockingIfFull()) break;
                if (pathDone(ROCK_END_TOLERANCE_IN) || stalled()) {
                    if (rockFromIntake) rockDone(); // forward is the second leg of a rock from the intake pose
                    else rockBack();
                }
                break;

            case ROCK_BACK:
                if (stopRockingIfFull()) break;
                if (pathDone(ROCK_END_TOLERANCE_IN) || stalled()) {
                    if (rockFromIntake) rockForward();
                    else rockDone();
                }
                break;

            case WAIT:
                if (stateTimer.milliseconds() >= waitMs) {
                    Runnable next = afterWait;
                    afterWait = null;
                    log("delay done after " + ms(stateTimer));
                    next.run();
                }
                break;

            case DRIVE_TO_PARK:
                if (pathDone()) {
                    setState(State.DONE, "parked at " + String.format("%.1f s", matchTimer.seconds()));
                }
                break;

            case DONE:
                // Parked: stop holding. Pedro's end-of-path hold would keep correcting toward the park
                // pose until the OpMode ends, and it jiggled there (a park pose ~1 in off the wall, after a
                // full auto's odometry drift, pushed into the wall). Zero power + brake instead.
                if (parkStarted && !parkHoldReleased && RELEASE_HOLD_AFTER_PARK
                        && (!follower.isBusy() || stateTimer.milliseconds() >= PARK_RELEASE_MS)) {
                    follower.manual(0, 0, 0);
                    parkHoldReleased = true;
                    log("parked: hold released (zero power, brake) | pose " + fmt(follower.pose()));
                }
                break;
        }
    }

    private void updateAtLaunchPoint() {
        HiveCell cell = currentLaunch().point.cell(AutoPlan.isRed());

        // Back after intaking: give the Limelight a moment on the HIVE before deciding.
        // HiveState only holds the last confirmed reading; require one taken since arriving here.
        boolean cellUp = HiveState.getUpCell(AutoPlan.alliance) == cell;
        if (launchedHere && !tipChecked) {
            if (stateTimer.milliseconds() < TIP_CHECK_MS) {
                setStatus("checking " + sideName(cell) + " CELL for a TIP (TIP_CHECK_MS " + TIP_CHECK_MS + ")");
                return;
            }
            long lastReadingMs = HiveState.getLastUpdateMs(AutoPlan.alliance);
            boolean fresh = lastReadingMs > 0 && lastReadingMs >= arrivedAtLaunchMs - TIP_READING_MAX_AGE_MS;
            if (!fresh && stateTimer.milliseconds() < TIP_CHECK_TIMEOUT_MS) {
                setStatus("no Limelight reading of our HIVE since " + TIP_READING_MAX_AGE_MS
                        + " ms before arriving, waiting (TIP_CHECK_TIMEOUT_MS " + TIP_CHECK_TIMEOUT_MS + ")");
                return;
            }
            tipChecked = true;
            String seen = robot.limelightSubsystem.describeHive(AutoPlan.alliance);
            if (fresh) {
                long ageMs = nowMs() - lastReadingMs;
                log("TIP check: Limelight confirms " + upSide() + " CELL up -> "
                        + (cellUp ? "not tipped" : "tipped") + " (reading " + ageMs + " ms old"
                        + (lastReadingMs < arrivedAtLaunchMs ? ", from before arriving" : "") + ") | " + seen);
            } else {
                Log.w(TAG, String.format("[%5.2fs] TIP check UNCONFIRMED: no Limelight reading of the %s HIVE in %d ms, %s | %s",
                        matchTimer.seconds(), AutoPlan.alliance, TIP_CHECK_TIMEOUT_MS,
                        LAUNCH_IF_TIP_UNCONFIRMED ? "launching anyway (LAUNCH_IF_TIP_UNCONFIRMED)" : "assuming it tipped",
                        seen));
                if (!LAUNCH_IF_TIP_UNCONFIRMED) cellUp = false;
            }
        }

        if (cellUp && !WAIT_BEFORE_LAUNCH) {
            startLaunch(robot.launchSubsystem.isReadyToLaunch()); // as TeleOp's RB: LaunchBallsCommand does the waiting
        } else if (cellUp) {
            if (cellUpSinceMs < 0) {
                cellUpSinceMs = nowMs();
                settle.reset();
                correctionWait.reset();
            }
            boolean settled = settle.update(follower.pose(), nowMs());
            boolean ready = robot.launchSubsystem.isReadyToLaunch();
            // Then the Limelight aim correction (bounded by CORRECTION_WAIT_TIMEOUT_MS; READY_TIMEOUT_MS still fires anyway).
            boolean correctionDone = ready && settled && correctionWait.update(visionCorrection(), AutoPlan.alliance, nowMs());
            if (correctionDone || nowMs() - cellUpSinceMs >= READY_TIMEOUT_MS) {
                log("  settle: " + settle.describe(nowMs()));
                log("  vision correction wait: " + correctionWait.outcome(nowMs()));
                startLaunch(ready);
            } else if (!ready) {
                setStatus(sideName(cell) + " CELL is up, waiting for launcher" + (robot.launchReadinessCommand == null ? ""
                        : " (" + robot.launchReadinessCommand.getNotReadyReason() + ")"));
            } else if (!settled) {
                setStatus(sideName(cell) + " CELL is up, launcher ready, waiting for the robot to settle (" + settle.describe(nowMs()) + ")");
            } else {
                setStatus(sideName(cell) + " CELL is up, launcher ready, " + correctionWait.status(visionCorrection(), nowMs()));
            }
        } else if (launchedHere) {
            log(sideName(cell) + " CELL is down after launching here: HIVE tipped, done with launch point "
                    + (launchIndex + 1) + "/" + launchLegs.size());
            launchIndex++;
            launchedHere = false;
            if (launchIndex >= launchLegs.size()) startPark("no launch points left in the plan");
            else if (!refillFirst("moving on after the TIP")) driveToNextLaunchPoint(cell);
        } else {
            cellUpSinceMs = -1;
            setStatus("first visit and " + sideName(cell) + " CELL is down (up CELL " + upSide()
                    + "): waiting for it to be up");
        }
    }

    private void startLaunch(boolean ready) {
        launchCommand = newLaunchCommand(robot);
        launchCommand.schedule();
        String why = currentLaunch().point.side + " CELL is up, " + launcherNote(robot, ready);
        setState(State.LAUNCHING, "launching at " + (atStartLaunch ? "the start pose" : currentLaunch().point.label())
                + ": " + why);
    }

    /**
     * LAUNCH_FROM_START: launch the preloads where the robot starts, into the first launch point's
     * CELL. AT_LAUNCH then works as on a first visit (wait for the CELL to be up, then launch);
     * LAUNCHING marks the first launch point as launched-from.
     */
    private void launchFromStart() {
        AutoPlan.Leg<LaunchPoint> first = currentLaunch();
        HiveCell cell = first.point.cell(AutoPlan.isRed());
        LaunchTargets.setForcedCell(cell);
        holdHere(follower.pose());
        followingPath = false;
        atStartLaunch = true;
        launchedHere = false;
        cellUpSinceMs = -1;
        arrivedAtLaunchMs = nowMs();
        tipChecked = false;
        setState(State.AT_LAUNCH, "launching the preloads from the start pose into the " + sideName(cell)
                + " CELL (first launch point " + first.point.label() + ", LAUNCH_FROM_START)");
    }

    /**
     * From the launch point just finished (its CELL {@code fromCell}) to the next one: across the HIVE
     * (other side) by the INIT AROUND / THROUGH choice, same side by the leg's own line/spline
     * (driveToLaunchPoint's side rule).
     */
    private void driveToNextLaunchPoint(HiveCell fromCell) {
        log("  from the " + sideName(fromCell) + " CELL's launch point to " + currentLaunch().point.label());
        driveToLaunchPoint();
    }

    /**
     * To the current launch point. If the robot is on the other side of the field (Side, by field
     * half), go across the HIVE by the INIT AROUND / THROUGH choice; same side: the leg's own
     * line/spline.
     */
    private void driveToLaunchPoint() {
        AutoPlan.Leg<LaunchPoint> leg = currentLaunch();
        LaunchTargets.setForcedCell(leg.point.cell(AutoPlan.isRed())); // turret aims at it on the way
        if (sideOf(follower.pose()) != leg.point.side) {
            String how = driveAcrossHive(poses.launch(leg.point));
            setState(State.DRIVE_TO_LAUNCH, "to launch point " + (launchIndex + 1) + "/" + launchLegs.size() + " "
                    + leg.point.label() + " from the " + sideOf(follower.pose()) + " side, " + how
                    + (launchedHere ? ", back after intaking" : ""));
            return;
        }
        driveTo(poses.launch(leg.point), poses.launchControl(leg.point), leg.spline);
        setState(State.DRIVE_TO_LAUNCH, "to launch point " + (launchIndex + 1) + "/" + launchLegs.size() + " "
                + leg.point.label() + " [" + leg.moveLabel() + "]" + (launchedHere ? ", back after intaking" : ""));
    }

    private void driveToIntakePoint() {
        if (intakeIndex >= intakeLegs.size()) {
            startPark("no intake points left in the plan");
            return;
        }
        AutoPlan.Leg<IntakePoint> leg = currentIntake();
        Pose approach = poses.intakeApproach(leg.point);
        if (sideOf(follower.pose()) != sideOf(approach)) {
            String how = driveAcrossHive(approach);
            setState(State.DRIVE_TO_INTAKE, "to intake point " + (intakeIndex + 1) + "/" + intakeLegs.size() + " "
                    + describe(leg.point, AutoPlan.isRed()) + " approach from the " + sideOf(follower.pose()) + " side, " + how);
            return;
        }
        driveTo(poses.intakeApproach(leg.point), poses.intakeControl(leg.point), leg.spline);
        setState(State.DRIVE_TO_INTAKE, "to intake point " + (intakeIndex + 1) + "/" + intakeLegs.size() + " "
                + describe(leg.point, AutoPlan.isRed()) + " approach [" + leg.moveLabel() + "]");
    }

    /**
     * True once the robot faces the current intake point's approach heading (within
     * INTAKE_APPROACH_HEADING_TOLERANCE_DEG), or it has turned in place for PATH_TIMEOUT_MS after the
     * path ended (since 2026-12-11; it was PATH_TIMEOUT_MS from the path start, which a long THROUGH
     * path would mostly use up). It holds the approach pose (Pedro) meanwhile, so it turns in place; the hold ends with the turn (HOLD_POSITION false).
     */
    private boolean approachHeadingReached() {
        Pose approach = poses.intakeApproach(currentIntake().point);
        double d = approach.heading() - follower.pose().heading();
        double errDeg = Math.abs(Math.toDegrees(Math.atan2(Math.sin(d), Math.cos(d))));
        if (errDeg <= INTAKE_APPROACH_HEADING_TOLERANCE_DEG) {
            if (!HOLD_POSITION && follower.holding()) follower.stop(); // the turn's hold ends here
            return true;
        }
        if (stateTimer.milliseconds() - turnStartMs > PATH_TIMEOUT_MS) {
            Log.w(TAG, String.format("[%5.2fs]   TURN TIMEOUT at the approach pose: %.0f deg off, going on",
                    matchTimer.seconds(), errDeg));
            return true;
        }
        if (!follower.holding()) follower.hold(approach); // e.g. path timed out: hold here and turn
        setStatus(String.format("at the approach, turning to %.0f deg (%.0f deg off)",
                Math.toDegrees(approach.heading()), errDeg));
        return false;
    }

    private void driveIntoIntakePoint() {
        double speed = isFlower(currentIntake().point) ? INTAKE_DRIVE_IN_SPEED_FRACTION : GARDEN_DRIVE_IN_SPEED_FRACTION;
        gardenHoldNextPath = currentIntake().point == IntakePoint.GARDEN && GARDEN_HOLD_AT_INTAKE;
        driveTo(poses.intake(currentIntake().point), null, false, speed);
        setState(State.DRIVE_INTO_INTAKE, "driving straight in at " + speed + " speed");
    }

    /**
     * Starts rocking from where the robot is (heading snapped to the nearest 90). fromIntake = at the
     * intake pose (GARDEN without the bar): each rock goes back ROCK_DISTANCE_IN, then forward to here.
     * Otherwise (backed out to the approach pose with the bar down): forward ROCK_DISTANCE_IN, then back.
     */
    private void startRocking(boolean fromIntake) {
        rocksDone = 0;
        rockFromIntake = fromIntake;
        Pose p = follower.pose();
        double snapped = Math.toRadians(90.0 * Math.round(Math.toDegrees(p.heading()) / 90.0));
        rockBase = new Pose(p.x(), p.y(), snapped);
        if (fromIntake) rockBack();
        else rockForward();
    }

    /** Rock base moved {@code distance} along the snapped heading: exactly +/-X (0/180) or +/-Y (90/270). */
    private Pose rockOffset(double distance) {
        double h = rockBase.heading();
        return new Pose(rockBase.x() + Math.round(Math.cos(h)) * distance,
                rockBase.y() + Math.round(Math.sin(h)) * distance, h);
    }

    private String rockAxis() {
        return Math.round(Math.cos(rockBase.heading())) != 0 ? "X" : "Y";
    }

    /** Forward leg: from the approach pose ROCK_DISTANCE_IN toward the intake, or back to the intake pose. */
    private void rockForward() {
        driveTo(rockFromIntake ? rockBase : rockOffset(ROCK_DISTANCE_IN), null, false, rockSpeed());
        setState(State.ROCK_FORWARD, String.format("rock %d/%d forward %s along %s%s", rocksDone + 1, ROCK_COUNT,
                rockFromIntake ? "to the intake pose" : String.format("%.1f in", ROCK_DISTANCE_IN), rockAxis(),
                barDown ? ", bar down" : ""));
    }

    /** Back leg: back to the approach pose, or ROCK_DISTANCE_IN back from the intake pose. */
    private void rockBack() {
        driveTo(rockFromIntake ? rockOffset(-ROCK_DISTANCE_IN) : rockBase, null, false, rockSpeed());
        setState(State.ROCK_BACK, String.format("rock %d/%d back %s along %s", rocksDone + 1, ROCK_COUNT,
                rockFromIntake ? String.format("%.1f in from the intake pose", ROCK_DISTANCE_IN) : "to the approach pose",
                rockAxis()));
    }

    /** One rock finished: the next one, or done with this intake point. */
    private void rockDone() {
        rocksDone++;
        if (rocksDone < ROCK_COUNT) {
            if (rockFromIntake) rockBack();
            else rockForward();
        } else {
            log("rocked " + rocksDone + " times, " + robot.intakeSubsystem.getArtifactCount() + " artifacts");
            finishIntakePoint();
        }
    }

    /** Full mid-rock: stop rocking right where the robot is and finish the intake point. */
    private boolean stopRockingIfFull() {
        if (!robot.intakeSubsystem.isFull()) return false;
        log("full (" + robot.intakeSubsystem.getArtifactCount() + ") during rock " + (rocksDone + 1) + "/" + ROCK_COUNT
                + " " + (state == State.ROCK_FORWARD ? "forward" : "back") + ": stopping the rocking");
        holdHere(follower.pose());
        followingPath = false;
        finishIntakePoint();
        return true;
    }

    private static boolean isFlower(IntakePoint p) {
        return p != IntakePoint.GARDEN;
    }

    // ---------------------------------------------------------------- FLOWER push-in (FLOWER_PUSH_IN_*)

    /**
     * Why the FLOWER push-in is skipped (logged), or null to run it. Shared by the autos that intake at
     * a FLOWER (DynamicAuto, LeftWallAuto, Right3Tip).
     */
    static String flowerPushInSkipReason(boolean barDown, boolean full, boolean parkWindow) {
        if (FLOWER_PUSH_IN_IN <= 0) return "off (FLOWER_PUSH_IN_IN " + FLOWER_PUSH_IN_IN + ")";
        if (!barDown) return "bar is not down";
        if (full) return "count reads 4 (full)";
        if (parkWindow) return "park window";
        return null;
    }

    /**
     * Push-in target: {@code from} moved FLOWER_PUSH_IN_IN along the approach -> intake direction
     * (toward the FLOWER), facing the intake heading.
     */
    static Pose flowerPushInTarget(Pose from, Pose approach, Pose intake) {
        double dx = intake.x() - approach.x(), dy = intake.y() - approach.y();
        double len = Math.hypot(dx, dy);
        if (len < 1e-6) { // no approach line: along the intake heading
            dx = Math.cos(intake.heading());
            dy = Math.sin(intake.heading());
            len = 1;
        }
        return new Pose(from.x() + dx / len * FLOWER_PUSH_IN_IN, from.y() + dy / len * FLOWER_PUSH_IN_IN, intake.heading());
    }

    /** Starts the push-in after the bar-down back-out at a FLOWER; false (logged) if it is skipped. */
    private boolean startFlowerPushIn() {
        IntakePoint p = currentIntake().point;
        String skip = flowerPushInSkipReason(barDown, robot.intakeSubsystem.isFull(), parkTime());
        if (skip != null) {
            lastPushIn = "skipped (" + skip + ")";
            log("FLOWER push-in at " + p.label(AutoPlan.isRed()) + " skipped: " + skip);
            return false;
        }
        pushInCountBefore = robot.intakeSubsystem.getArtifactCount();
        pushInStartMs = nowMs();
        Pose target = flowerPushInTarget(follower.pose(), poses.intakeApproach(p), poses.intake(p));
        log(String.format("FLOWER push-in start at %s: %.1f in forward at %.2f speed, bar down, intake running, %d artifacts",
                p.label(AutoPlan.isRed()), FLOWER_PUSH_IN_IN, FLOWER_PUSH_IN_SPEED_FRACTION, pushInCountBefore));
        driveTo(target, null, false, FLOWER_PUSH_IN_SPEED_FRACTION);
        setState(State.FLOWER_PUSH_IN, String.format("FLOWER push-in: %.1f in forward, bar down, intake running (%d artifacts)",
                FLOWER_PUSH_IN_IN, pushInCountBefore));
        return true;
    }

    /** How the push-in drive ended (full / path done / stalled / timeout), or null while it runs. */
    private String flowerPushInEnd() {
        if (robot.intakeSubsystem.isFull()) return "ended: full";
        if (pathDone(ROCK_END_TOLERANCE_IN)) return "done";
        if (stalled()) return "stalled";
        if (stateTimer.milliseconds() >= FLOWER_PUSH_IN_TIMEOUT_MS) return "timed out (FLOWER_PUSH_IN_TIMEOUT_MS)";
        return null;
    }

    /** Push-in over (or cut short): log it, then the usual end of the intake point (bar up, on). */
    private void endFlowerPushIn(String how) {
        int after = robot.intakeSubsystem.getArtifactCount();
        lastPushIn = String.format("%s, %d -> %d artifacts, %d ms", how, pushInCountBefore, after, nowMs() - pushInStartMs);
        log("FLOWER push-in end: " + lastPushIn + ", pose " + fmt(follower.pose()));
        finishIntakePoint();
    }

    private static double rockSpeed() {
        return ROCK_SPEED_FRACTION;
    }

    /** Done at this intake point: bar up, then back to the same launch point to check for a TIP. */
    private void finishIntakePoint() {
        log("done with intake point " + (intakeIndex + 1) + "/" + intakeLegs.size() + (barDown ? ", raising bar" : ""));
        raiseBar();
        long delay = currentIntake().delayMs;
        String what = "after intake point " + (intakeIndex + 1);
        intakeIndex++;
        boolean lastIntake = intakeIndex >= intakeLegs.size();
        // Back from the first intake point after the start launch: always the first launch point (for
        // the TIP check), even if that was the last intake point (no LEFT spot 3 detour).
        boolean toFirstLaunch = returnToFirstLaunch;
        returnToFirstLaunch = false;
        waitThen(delay, what, () -> {
            if (refillFirst("intake point " + intakeIndex + " picked nothing up")) {
                returnToFirstLaunch = toFirstLaunch; // still owed: the refill point's trip goes there instead
                return;
            }
            if (lastIntake && FINAL_LAUNCH_AT_LEFT_SPOT_3 && !toFirstLaunch) {
                // Only from the LEFT side: from the RIGHT the trip would cross toward the LOADING ZONE,
                // where an alliance partner may be parked.
                if (sideOf(follower.pose()) == Side.LEFT) {
                    log("final launch at LEFT spot 3 (on the LEFT side)");
                    driveToFinalLaunchPoint();
                } else {
                    log("last intake on the RIGHT side: back to " + currentLaunch().point.label() + ", no LEFT spot 3");
                    driveToLaunchPoint();
                }
            } else {
                driveToLaunchPoint();
            }
        });
    }

    /**
     * REFILL_BEFORE_LAUNCH: with 0 artifacts, go to the closest unused intake point instead of a
     * launch point (it is moved up to be the next intake point; after it the usual return to the
     * current launch point follows). No intake point left: park. Returns true if it took over.
     */
    private boolean refillFirst(String why) {
        if (!REFILL_BEFORE_LAUNCH || !mechanisms || robot.intakeSubsystem.getArtifactCount() > 0) return false;
        if (intakeIndex >= intakeLegs.size()) {
            startPark("no artifacts and no intake points left (" + why + ")");
            return true;
        }
        Pose here = follower.pose();
        int best = intakeIndex;
        double bestDist = Double.MAX_VALUE;
        for (int i = intakeIndex; i < intakeLegs.size(); i++) {
            Pose a = poses.intakeApproach(intakeLegs.get(i).point);
            double d = Math.hypot(a.x() - here.x(), a.y() - here.y());
            if (d < bestDist) {
                bestDist = d;
                best = i;
            }
        }
        if (best != intakeIndex) intakeLegs.add(intakeIndex, intakeLegs.remove(best));
        log(String.format("0 artifacts (%s): to the closest unused intake point, %s (%.0f in away), before launch point %s",
                why, describe(currentIntake().point, AutoPlan.isRed()), bestDist,
                launchIndex < launchLegs.size() ? currentLaunch().point.label() : "-"));
        driveToIntakePoint();
        return true;
    }

    /**
     * After the last intake point, on the LEFT side only (finishIntakePoint): the final launch is at
     * LEFT spot 3. Added to the end of this run's launch sequence as a straight-line leg (linear
     * heading, see driveThrough) and made the current launch point, so the usual arrive / CELL-up /
     * launch / park logic runs there. Same side, so driveToLaunchPoint drives the leg's straight line
     * (the THROUGH and frame-route branches for the RIGHT side were removed on 2026-12-11).
     */
    private void driveToFinalLaunchPoint() {
        launchLegs.add(new AutoPlan.Leg<>(LaunchPoint.LEFT_SPOT_3, false));
        launchIndex = launchLegs.size() - 1;
        launchedHere = false;
        log("last intake point done: final launch at " + LaunchPoint.LEFT_SPOT_3.label() + " "
                + fmt(poses.launch(LaunchPoint.LEFT_SPOT_3)) + " (FINAL_LAUNCH_AT_LEFT_SPOT_3)");
        driveToLaunchPoint();
    }

    /** Holds still for {@code ms} (a plan delay), then runs {@code next}. ms 0 runs it now. */
    private void waitThen(long ms, String what, Runnable next) {
        if (ms <= 0) {
            next.run();
            return;
        }
        holdHere(follower.pose());
        followingPath = false;
        waitMs = ms;
        afterWait = next;
        setState(State.WAIT, String.format("waiting %.1f s (delay %s)", ms / 1000.0, what));
    }

    /** "Stay here": Pedro's hold with HOLD_POSITION, else stop with the motors braked. */
    private void holdHere(Pose p) {
        if (HOLD_POSITION) follower.hold(p);
        else follower.stop();
    }

    private void startPark(String reason) {
        if (parkStarted) { // every caller checks parkStarted / parks once; this only guards against a second park path
            Log.w(TAG, "startPark called again (" + reason + "), already parking");
            return;
        }
        parkStarted = true;
        atStartLaunch = false;
        raiseBar();
        Pose spot3 = poses.launch(LaunchPoint.LEFT_SPOT_3);
        Pose here = follower.pose();
        double fromSpot3 = Math.hypot(here.x() - spot3.x(), here.y() - spot3.y());
        if (LEFT_SPOT_3_COUNTS_AS_PARK && fromSpot3 <= LEFT_SPOT_3_PARK_RADIUS_IN) {
            holdHere(here);
            followingPath = false;
            setState(State.DONE, String.format("parked at LEFT spot 3 (%.1f in from it, partly in the LOADING ZONE), no park move: %s",
                    fromSpot3, reason));
            return;
        }
        Pose park = poses.park(AutoPlan.parkSide);
        if (sideOf(here) != sideOf(park)) {
            String how = driveAcrossHive(park);
            setState(State.DRIVE_TO_PARK, "parking " + AutoPlan.parkLabel() + " from the " + sideOf(here) + " side, " + how + ": " + reason);
            return;
        }
        driveTo(park, poses.parkControl(AutoPlan.parkSide), PARK_WITH_SPLINE);
        setState(State.DRIVE_TO_PARK, "parking " + AutoPlan.parkLabel() + ": " + reason);
    }

    /** The driver's side the pose is on, by field half (RIGHT = Poses.onAudienceHalf: red y < 72, blue y > 72). */
    private Side sideOf(Pose p) {
        return poses.onAudienceHalf(p) ? Side.RIGHT : Side.LEFT;
    }

    /**
     * From here across the HIVE to {@code target} on the other side, by the INIT choice: AROUND = one
     * spline through the two control points Poses.RED_CONTROL_AROUND_HIVE_AUDIENCE / _FAR (nearer-to-start
     * first, Poses.hiveAroundControls; since 2026-12-11, was one point {24, 72}); THROUGH = one path of
     * straight lines through the HIVE lane (driveThroughLane). Both are a single path that only stops at
     * the target. Returns a label for the log.
     */
    private String driveAcrossHive(Pose target) {
        Pose here = follower.pose();
        if (AutoPlan.hiveRouteAround) {
            driveThrough(target, poses.hiveAroundControls(here), true, 1.0);
            return "AROUND the HIVE";
        }
        return driveThroughLane(target);
    }

    /**
     * THROUGH (since 2026-12-11): one Pedro path of straight lines from here via the HIVE lane waypoints
     * to {@code target}, built by HiveCrossing.through (shared with Right3Tip since 2026-12-11; the
     * waypoint skipping and heading profile are described there). Was separate paths via RIGHT spot 1
     * and LEFT spot 1, each ending in a stop (2026-12-10).
     */
    private String driveThroughLane(Pose target) {
        HiveCrossing.Through t = HiveCrossing.through(poses, follower.pose(), target);
        if (t.path == null) {
            log(t.logLine);
            holdHere(target);
            followingPath = false;
            return t.label;
        }
        follow(t.path, t.segments);
        log(t.logLine);
        return t.label;
    }

    private void raiseBar() {
        if (barDown) {
            robot.intakeBarSubsystem.raise();
            barDown = false;
        }
    }

    /**
     * Park window reached (parking trumps launching, 2026-12-11): whatever the robot is doing (except
     * LAUNCHING and the bar-down back-out, which update() lets finish), stop and park. An intake with
     * the bar down backs out to the approach pose first (BACK_OUT_OF_INTAKE parks when it's done);
     * everything else (driving to / waiting at a launch point, driving to an intake point, the bar
     * lowering at the approach pose, rocking, a plan delay, DONE before parking) parks now.
     */
    private void parkNow() {
        String left = String.format("%.1f s left (%s)", AUTO_LENGTH_S - matchTimer.seconds(), parkWindowLabel());
        switch (state) {
            case DRIVE_INTO_INTAKE:
            case INTAKING:
                if (barDown) {
                    log("park window, " + left + ": stopping the intake, backing out (bar down) to park");
                    driveTo(poses.intakeApproach(currentIntake().point), null, false);
                    setState(State.BACK_OUT_OF_INTAKE, "park window: bar is down, backing out to the approach pose, then park");
                    return;
                }
                startPark("park window, " + left + ": intake stopped, " + robot.intakeSubsystem.getArtifactCount() + " artifacts");
                return;
            case ROCK_FORWARD:
            case ROCK_BACK:
                holdHere(follower.pose());
                followingPath = false;
                startPark("park window, " + left + ": rocking stopped");
                return;
            case FLOWER_PUSH_IN:
            case FLOWER_PUSH_IN_HOLD:
                // Already backed out (the bar is clear of the FLOWER): stop the push-in, bar up (startPark), park.
                holdHere(follower.pose());
                followingPath = false;
                int after = robot.intakeSubsystem.getArtifactCount();
                lastPushIn = String.format("cut short by the park window, %d -> %d artifacts, %d ms",
                        pushInCountBefore, after, nowMs() - pushInStartMs);
                log("FLOWER push-in end: " + lastPushIn);
                startPark("park window, " + left + ": FLOWER push-in stopped, " + after + " artifacts");
                return;
            case AT_LAUNCH:
                startPark("park window, " + left + ": no launch (parking trumps launching), was " + status);
                return;
            case DRIVE_TO_LAUNCH:
                startPark("park window, " + left + ": not going on to " + currentLaunch().point.label()
                        + " (parking trumps launching), " + robot.intakeSubsystem.getArtifactCount() + " artifacts");
                return;
            default:
                startPark("park window, " + left + ": " + state);
        }
    }

    private boolean parkTime() {
        return matchTimer.seconds() >= AUTO_LENGTH_S - parkWindowS();
    }

    /**
     * The park window for where the robot is now: PARK_WINDOW_THROUGH_S when THROUGH is chosen and the
     * park pose is on the other side (both are on the LEFT half: the robot is on the RIGHT side), as the
     * park then goes through the HIVE lane; PARK_WINDOW_S otherwise.
     */
    private double parkWindowS() {
        return parkGoesThroughLane() ? PARK_WINDOW_THROUGH_S : PARK_WINDOW_S;
    }

    private boolean parkGoesThroughLane() {
        return !AutoPlan.hiveRouteAround && sideOf(follower.pose()) != sideOf(poses.park(AutoPlan.parkSide));
    }

    private String parkWindowLabel() {
        return parkGoesThroughLane() ? "PARK_WINDOW_THROUGH_S " + PARK_WINDOW_THROUGH_S : "PARK_WINDOW_S " + PARK_WINDOW_S;
    }

    private AutoPlan.Leg<LaunchPoint> currentLaunch() {
        return launchLegs.get(launchIndex);
    }

    private AutoPlan.Leg<IntakePoint> currentIntake() {
        return intakeLegs.get(intakeIndex);
    }

    private void setState(State next, String why) {
        log(state + " -> " + next + ": " + why + " | pose " + fmt(follower.pose()) + ", "
                + robot.intakeSubsystem.getArtifactCount() + " artifacts, up CELL " + upSide());
        state = next;
        status = why;
        loggedStatus = why;
        stateTimer.reset();
        slowSinceMs = -1;
        turnStartMs = 0;
    }

    /** Status inside a state (e.g. what it's waiting for); logged only when it changes. */
    private void setStatus(String s) {
        status = s;
        if (!s.equals(loggedStatus)) {
            log("  " + state + ": " + s);
            loggedStatus = s;
        }
    }

    /** All lines share the "DynamicAuto" tag and start with the match time. */
    /**
     * The auto's launch, shared by every auto: LaunchBallsCommand as TeleOp's RB builds it (with its turret
     * wait). WAIT_BEFORE_LAUNCH: skipTurretWait(), as the auto already waited for isReadyToLaunch().
     */
    static LaunchBallsCommand newLaunchCommand(Incredibot robot) {
        LaunchBallsCommand c = new LaunchBallsCommand(robot.launchGateSubsystem, robot.intakeSubsystem,
                robot.driveSubsystem, robot.intakeBarSubsystem, robot.launchSubsystem);
        return WAIT_BEFORE_LAUNCH ? c.skipTurretWait() : c;
    }

    /** The launcher part of the auto's "launching" log line ({@code ready} = isReadyToLaunch() at the launch). */
    static String launcherNote(Incredibot robot, boolean ready) {
        String reason = robot.launchReadinessCommand == null ? "?" : robot.launchReadinessCommand.getNotReadyReason();
        if (!WAIT_BEFORE_LAUNCH) {
            return "launching at once (as TeleOp RB, WAIT_BEFORE_LAUNCH off), launcher "
                    + (ready ? "ready" : "not ready yet (" + reason + "): LaunchBallsCommand waits for the flywheel / turret");
        }
        return "launcher " + (ready ? "ready" : "NOT ready after READY_TIMEOUT_MS " + READY_TIMEOUT_MS
                + ", firing anyway (" + reason + ")");
    }

    /** The launcher's vision correction, or null (drive-only mode). */
    private TurretVisionCorrection visionCorrection() {
        return robot.launchReadinessCommand == null ? null : robot.launchReadinessCommand.getVisionCorrection();
    }

    private void log(String msg) {
        Log.i(TAG, String.format("[%5.2fs] %s", matchTimer.seconds(), msg));
    }

    private static String fmt(Pose p) {
        return String.format("(%.1f, %.1f, %.0f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static String ms(ElapsedTime t) {
        return String.format("%.0f ms", t.milliseconds());
    }

    private String launchPlanText() {
        if (launchLegs.isEmpty()) return "(none)";
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < launchLegs.size(); i++) {
            if (i > 0) b.append(", ");
            b.append(i + 1).append(". ").append(launchLegs.get(i).point.label())
                    .append(" [").append(launchLegs.get(i).moveLabel()).append("]");
        }
        return b.toString();
    }

    private String intakePlanText(boolean red) {
        if (intakeLegs.isEmpty()) return "(none)";
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < intakeLegs.size(); i++) {
            if (i > 0) b.append(", ");
            b.append(i + 1).append(". ").append(describe(intakeLegs.get(i).point, red))
                    .append(" [").append(intakeLegs.get(i).moveLabel()).append("]");
        }
        return b.toString();
    }

    // ================================================================ paths

    /**
     * Drives from where the robot is now to {@code target}: a straight line, or a spline bending
     * through {@code control}. Heading turns linearly to the target heading. The end: stop + brake (HOLD_POSITION false) or Pedro hold.
     */
    private void driveTo(Pose target, Pose control, boolean spline) {
        driveTo(target, control, spline, 1.0);
    }

    /**
     * Same, with the path's target speed capped at {@code speedFraction} of the drive's max
     * achievable velocity for this path only. Pedro's maxPathSpeed is that fraction (Foresight uses
     * min(v, maxPathSpeed * maxAchievableVelocity)), not in/s. 1 = no limit.
     */
    private void driveTo(Pose target, Pose control, boolean spline, double speedFraction) {
        driveThrough(target, control == null ? new Pose[0] : new Pose[] {control}, spline, speedFraction);
    }

    /** Same, with any number of spline control points (in travel order). */
    private void driveThrough(Pose target, Pose[] controls, boolean spline, double speedFraction) {
        Pose start = follower.pose();
        if (start.distance(target) < MIN_PATH_LENGTH_IN) {
            log("  already within " + MIN_PATH_LENGTH_IN + " in of " + fmt(target) + ": holding, no path");
            holdHere(target);
            followingPath = false;
            return;
        }
        boolean curve = spline && controls.length > 0;
        Path path;
        if (curve) {
            Pose[] pts = new Pose[controls.length + 2];
            pts[0] = start;
            System.arraycopy(controls, 0, pts, 1, controls.length);
            pts[pts.length - 1] = target;
            path = Paths.curve(pts);
        } else {
            path = Paths.line(start, target);
        }
        path = path.linear(start, target);
        boolean limited = speedFraction > 0 && speedFraction < 1;
        if (limited) {
            // Applied while this path runs, reverted afterwards.
            path = path.with(Constants.foresightConfig.maxPathSpeed.at(Math.min(speedFraction, DriveSubsystem.autoSpeedScale())));
        }
        // Long forward paths only: Foresight's decel limit while this path runs (DriveSubsystem.AUTO_LONG_PATH_*).
        DriveSubsystem.LongPathDecel decel = DriveSubsystem.longPathDecel(path, limited);
        path = decel.applyTo(path);
        follow(path, 1);
        log("  path " + (curve ? "spline" + (controls.length > 1 ? " (" + controls.length + " control points)" : "") : "line")
                + " " + fmt(start) + " -> " + fmt(target)
                + String.format(", %.1f in", start.distance(target))
                + (limited ? String.format(", max %.2f of top speed", speedFraction) : "")
                + ", " + decel.label);
    }

    /** Starts {@code path} ({@code segments} straight / curved pieces); PATH_TIMEOUT_MS per segment. */
    private void follow(Path path, int segments) {
        // HOLD_POSITION for every path, except the GARDEN drive-in (GARDEN_HOLD_AT_INTAKE).
        follower.holdEnd.set(HOLD_POSITION || gardenHoldNextPath);
        if (gardenHoldNextPath) log("  GARDEN drive-in: Pedro holds the intake pose at the end (GARDEN_HOLD_AT_INTAKE)");
        gardenHoldNextPath = false;
        follower.follow(path);
        followingPath = true;
        pathSegments = Math.max(1, segments);
        pathTimeoutMs = PATH_TIMEOUT_MS * pathSegments;
    }

    private boolean pathDone() {
        return pathDone(PATH_END_TOLERANCE_IN);
    }

    /**
     * True once the robot has been slower than STALL_SPEED_IN_PER_SEC for STALL_MS this state (after
     * PATH_MIN_MS, so it has had time to start moving): stuck against the wall or a FLOWER.
     */
    private boolean stalled() {
        double t = stateTimer.milliseconds();
        if (t < PATH_MIN_MS || follower.velocity().linSpeed() >= STALL_SPEED_IN_PER_SEC) {
            slowSinceMs = -1;
            return false;
        }
        if (slowSinceMs < 0) slowSinceMs = t;
        if (t - slowSinceMs < STALL_MS) return false;
        log("  stalled (under " + STALL_SPEED_IN_PER_SEC + " in/s for " + STALL_MS + " ms) in " + state + " after "
                + ms(stateTimer) + String.format(", %.1f in short", follower.remainingDistance()) + ", pose " + fmt(follower.pose()));
        return true;
    }

    private boolean pathDone(double endToleranceIn) {
        if (!followingPath) return true;
        double t = stateTimer.milliseconds();
        if (t < PATH_MIN_MS) return false;
        // remainingDistance() is the current segment's: on a multi-segment (THROUGH) path, only the last counts.
        boolean lastSegment = follower.pathIndex() < 0 || follower.pathIndex() >= pathSegments - 1;
        if (!follower.isBusy() || (lastSegment && follower.remainingDistance() < endToleranceIn)) {
            log("  path done (" + (!follower.isBusy() ? "follower finished" : "within " + endToleranceIn + " in of the end")
                    + ") in " + ms(stateTimer) + ", pose " + fmt(follower.pose()));
            return true;
        }
        if (t > pathTimeoutMs) {
            Log.w(TAG, String.format("[%5.2fs]   PATH TIMEOUT in %s after %d ms (segment %d/%d), %.1f in short of the segment end, pose %s",
                    matchTimer.seconds(), state, pathTimeoutMs, follower.pathIndex() + 1, pathSegments,
                    follower.remainingDistance(), fmt(follower.pose())));
            return true;
        }
        return false;
    }

    // ================================================================ telemetry

    /** Unless SHOW_TELEMETRY, discards the lines the subsystems' periodic() just added. */
    private static void dropSubsystemTelemetry(TelemetryManager panels) {
        if (!SHOW_TELEMETRY) panels.setLines(new ArrayList<>());
    }

    private void showStatus(TelemetryManager panels) {
        if (!SHOW_TELEMETRY) {
            panels.update(telemetry); // clears the screen
            return;
        }
        boolean red = AutoPlan.isRed();
        panels.addData("Time left (s)", String.format("%.1f", Math.max(0, AUTO_LENGTH_S - matchTimer.seconds())));
        panels.addData("Park window (s)", String.format("%.1f", parkWindowS()) + (parkGoesThroughLane() ? " (THROUGH, RIGHT side)" : ""));
        panels.addData("State", state + ": " + status);
        panels.addData("Launch point", launchLegs.isEmpty() ? "-"
                : launchIndex >= launchLegs.size() ? "done"
                : (launchIndex + 1) + "/" + launchLegs.size() + " " + currentLaunch().point.label()
                + (launchedHere ? " (launched here)" : ""));
        panels.addData("Intake point", intakeIndex >= intakeLegs.size() ? "done"
                : (intakeIndex + 1) + "/" + intakeLegs.size() + " " + currentIntake().point.label(red));
        panels.addData("Up CELL (Limelight)", upSide());
        panels.addData("Artifacts", robot.intakeSubsystem.getArtifactCount());
        panels.addData("Last FLOWER push-in", lastPushIn);
        panels.update(telemetry);
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    // ================================================================ input: either gamepad, edge-triggered

    private enum Button { LB, RB, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT, A, B, X, Y, BACK, LEFT_STICK, RIGHT_STICK }

    private final boolean[] triggerWasDown = new boolean[2];
    private final int[] stickWasDir = new int[2];

    /**
     * Edge-triggered flick of either gamepad's left (true) or right (false) stick: +1 when pushed
     * up past half, -1 down, else 0.
     */
    private int stickSteps(boolean left) {
        double y = left ? pickStronger(gamepad1.left_stick_y, gamepad2.left_stick_y)
                : pickStronger(gamepad1.right_stick_y, gamepad2.right_stick_y);
        int dir = y < -0.5 ? 1 : y > 0.5 ? -1 : 0; // stick y is negative when pushed up
        int i = left ? 0 : 1;
        int step = dir != stickWasDir[i] ? dir : 0;
        stickWasDir[i] = dir;
        return step;
    }

    private static double pickStronger(double a, double b) {
        return Math.abs(a) >= Math.abs(b) ? a : b;
    }

    /** Edge-triggered press of either gamepad's left (true) or right (false) trigger. */
    private boolean triggerPressed(boolean left) {
        boolean down = (left ? Math.max(gamepad1.left_trigger, gamepad2.left_trigger)
                : Math.max(gamepad1.right_trigger, gamepad2.right_trigger)) > 0.5;
        int i = left ? 0 : 1;
        boolean pressed = down && !triggerWasDown[i];
        triggerWasDown[i] = down;
        return pressed;
    }

    private boolean pressed(Button b) {
        // Bitwise | so both gamepads' edge flags are consumed every loop.
        switch (b) {
            case LB: return gamepad1.leftBumperWasPressed() | gamepad2.leftBumperWasPressed();
            case RB: return gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed();
            case DPAD_UP: return gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
            case DPAD_DOWN: return gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
            case DPAD_LEFT: return gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
            case DPAD_RIGHT: return gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
            case A: return gamepad1.aWasPressed() | gamepad2.aWasPressed();
            case B: return gamepad1.bWasPressed() | gamepad2.bWasPressed();
            case X: return gamepad1.xWasPressed() | gamepad2.xWasPressed();
            case Y: return gamepad1.yWasPressed() | gamepad2.yWasPressed();
            case LEFT_STICK: return gamepad1.leftStickButtonWasPressed() | gamepad2.leftStickButtonWasPressed();
            case RIGHT_STICK: return gamepad1.rightStickButtonWasPressed() | gamepad2.rightStickButtonWasPressed();
            default: return gamepad1.backWasPressed() | gamepad2.backWasPressed();
        }
    }
}
