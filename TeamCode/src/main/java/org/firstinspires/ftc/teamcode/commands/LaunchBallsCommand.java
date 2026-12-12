package org.firstinspires.ftc.teamcode.commands;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeBarSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchGateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchSubsystem;
import org.firstinspires.ftc.teamcode.common.LaunchFeedMode;

import java.util.Locale;

/**
 * One-press "empty the robot" shot. Schedule with whenPressed().
 *
 * LaunchReadinessCommand keeps the flywheel at speed and the turret on target the whole time.
 * The press starts the steady-flywheel wait (WAIT_FOR_STEADY_FLYWHEEL; a flywheel already steady
 * before the press counts) and, with the kick, the transfer reverse at the same moment.
 *
 * Completion comes from IntakeSubsystem's slot sensors (2026-12 transfer): the launch ends once every
 * slot sensor and the entry beam are clear for CLEAR_MS (count set to 0), or at MAX_FIRE_MS (count set to
 * at least 1 if balls are still seen). A ball that falls back is simply still seen.
 *
 * Kick (KICK_ENABLED, OFF since 2026-12-06; the code is kept): on the press the transfer runs in REVERSE
 * with the gate still closed (REVERSE_BEFORE_GATE) for KICK_REVERSE_MS_BY_COUNT, the intake motor
 * forward to hold the stack in; the gate opens GATE_OPEN_DELAY_MS into the reverse once the flywheel is
 * steady; then the transfer feeds forward (waiting MIN_GATE_LEAD_MS after the gate if it opened late).
 * Off: the gate opens and the transfer feeds forward, nothing else.
 * Feed modes (LaunchFeedMode.DEFAULT_MODE, no button since 2026-12-11): INDEXED (default since 2026-12-11, see INDEXED_FEED_ENABLED) feeds
 * one ball at a time: the next ball waits at sensor 4 until the flywheel has recovered. STANDARD, RPM_GATED and SLOW
 * run the transfer continuously (RPM_GATED pauses it on a dip).
 * The transfer and intake are driven through IntakeSubsystem's launch overrides, which
 * SmartIntakeCommand applies.
 *
 * Requires only the gate. LaunchReadinessCommand (launcher) keeps aiming and spinning the
 * flywheel during the burst, and SmartIntakeCommand (intake) keeps running the transfer.
 * When this ends, CloseGateCommand (gate default) takes over.
 *
 * Intake bar: on the press the bar is commanded up and the launch starts right away (no wait for
 * it to finish moving). It is kept raised for the whole launch, so an operator toggle mid-launch is
 * undone; afterwards it stays up until the operator lowers it. The bar is not a requirement, so
 * pressing the bar button never cancels a launch.
 *
 * Launch hold: for the whole command it asks DriveSubsystem to hold the
 * robot's pose against defense. DriveRobotCommand does the holding and lets the driver break out
 * with the sticks; a breakout does NOT stop the launch. Turned off by DriveSubsystem.LAUNCH_HOLD_ENABLED.
 * The drive is not a requirement, so DriveRobotCommand keeps running.
 */
@Configurable
public class LaunchBallsCommand extends CommandBase {

    /**
     * Wait for a steady flywheel before opening the gate (added 2026-11-18): both motors within
     * STEADY_TOLERANCE_RPM of the target, not in bang-bang, for STEADY_MS. Gives up after
     * MAX_STEADY_WAIT_MS and fires anyway (logged), so a launch is never blocked for long.
     * Every launch also logs the flywheel speed at the gate opening and at each exit (tag LaunchShot).
     */
    public static boolean WAIT_FOR_STEADY_FLYWHEEL = true;
    public static double STEADY_TOLERANCE_RPM = 40; // 2026-12-10 (was 50, briefly 30); not below ~25: the speed reads in ~43 RPM steps
    public static long STEADY_MS = 150;
    /**
     * Windowed steady check (2026-12-11, LaunchSubsystem.trackSteady): steady once the last STEADY_MS of readings of
     * the two-motor average have a mean error within STEADY_TOLERANCE_RPM, no single reading more than
     * STEADY_MAX_SAMPLE_ERROR_FACTOR x the tolerance off, and the two motors never more than
     * STEADY_MAX_MOTOR_MISMATCH_RPM apart (and no bang-bang). The speed is read in ~43 RPM steps, so the old rule
     * (every reading of each motor within the tolerance) gave up on ~26% of launches with a mean error of -5 RPM
     * (2026-12-10 logs). LaunchSubsystem.isFlywheelAtSpeed() (TARGET_RPM_TOLERANCE, autos) uses the same window mean.
     * false = the old rule.
     */
    public static boolean STEADY_USE_WINDOW_AVERAGE = true;
    public static double STEADY_MAX_SAMPLE_ERROR_FACTOR = 2.0;
    public static double STEADY_MAX_MOTOR_MISMATCH_RPM = 90;
    public static long MAX_STEADY_WAIT_MS = 1000;
    /**
     * The gate also waits for the turret to have reached its aim (2026-12-10; LaunchSubsystem
     * isTurretSettled(), LaunchReadinessCommand's estimate), so the first balls don't leave while the
     * turret is still swinging (TeleOp used to open on a steady flywheel alone; the autos already wait
     * for isReadyToLaunch()). Gives up after MAX_TURRET_WAIT_MS (from the press) and fires anyway
     * (logged). Skipped with moving-shot compensation (the aim keeps changing). false = as before.
     * The autos skipped it per launch with skipTurretWait() (2026-12-11): they already waited for
     * isReadyToLaunch(), which includes the same turret estimate, up to DynamicAuto.READY_TIMEOUT_MS.
     * Since 2026-12-12 they launch like TeleOp and keep this wait (skipTurretWait() only with
     * DynamicAuto.WAIT_BEFORE_LAUNCH true).
     */
    public static boolean WAIT_FOR_TURRET_SETTLED = true;
    public static long MAX_TURRET_WAIT_MS = 1000;
    private boolean loggedTurretGiveUp = false;
    /** Set by skipTurretWait(): this launch doesn't wait for the turret (the caller already did). */
    private boolean turretWaitSkippedByCaller = false;

    /** Keep the gate open this long after the count reads 0 (and the entry is clear), so the last one clears the flywheel. */
    public static long CLEAR_MS = 500;
    /**
     * Plain feed (kick off): the transfer waits this long after the gate is commanded open, so the first
     * ball doesn't push into a gate still swinging (seen on video 2026-12-06). 0 = feed at once.
     */
    public static long GATE_TRAVEL_MS = 150;
    /**
     * PRE-STACK (2026-12-06): on the press, with the gate still closed, run the transfer at
     * PRESTACK_POWER to push every ball up against the gate, so each launch starts with the top ball in
     * the same place. It ends when the transfer stalls (slower than PRESTACK_STALL_TPS for
     * PRESTACK_STALL_MS, after PRESTACK_MIN_MS) or at PRESTACK_MAX_MS; the transfer then stops, the gate
     * opens (once the flywheel is steady), waits GATE_TRAVEL_MS and the feed starts. Plain feed only
     * (not with the kick). Logged: ticks moved, end speed, why it ended.
     */
    public static boolean PRESTACK_ENABLED = true; // on with the SHOOTING_P_MULTIPLIER tests (2026-12-06)
    public static double PRESTACK_POWER = 1.0;
    public static long PRESTACK_MIN_MS = 100;
    public static long PRESTACK_MAX_MS = 250; // was 400: the tubing slips instead of stalling, so it always ran the full time (2026-12-06)
    public static double PRESTACK_STALL_TPS = 300;
    public static long PRESTACK_STALL_MS = 60;
    /** Transfer stopped this long before the gate may open (lets the stack stop pressing). */
    public static long PRESTACK_SETTLE_MS = 50;

    /**
     * FIRST-BALL BOOST (2026-12-06, plain feed): the feed starts at BOOST_POWER and drops to the shot
     * row's transfer power (LaunchReadinessCommand.SHOT_TRANSFER_POWERS) once the first ball has left
     * (sensor 4 clears, or fewer slot sensors see a ball than at the feed start), or after
     * FIRST_BALL_MAX_MS. The first ball starts from a stack pressed against the gate and needs the push;
     * the lower power only spaces balls 2-4 for flywheel recovery.
     * STALL GUARD: at the row power, a transfer slower than STALL_TPS for STALL_MS with balls still in
     * goes back to BOOST_POWER until a ball leaves (or STALL_BOOST_MAX_MS). Logged.
     */
    public static boolean FIRST_BALL_BOOST_ENABLED = false; // off since 2026-12-06; only read with LaunchFeedMode.ENABLED false (else the feed mode decides)
    /**
     * RPM-GATED FEED (2026-12-06): the flywheel decides when the next ball goes. The transfer runs at
     * GATED_FEED_POWER while the flywheel (average of both motors) is within GATED_STOP_TOLERANCE_RPM
     * of the target, stops (brake) as soon as a ball pulls it below that, and resumes once it is back
     * within GATED_RESUME_TOLERANCE_RPM. Every ball then meets the same RPM, whatever the transfer slip.
     * Replaces the first-ball boost, the row's transfer power and the stall guard while on. Needs the
     * launcher. A summary (holds, time held) is logged at the end of each launch.
     */
    public static boolean RPM_GATED_FEED_ENABLED = false; // off since 2026-12-06; only read with LaunchFeedMode.ENABLED false (else the feed mode decides)
    public static double GATED_FEED_POWER = 1.0;
    public static double GATED_STOP_TOLERANCE_RPM = 60; // the velocity reads in ~43 RPM steps: 40 would stop on one low reading at steady speed
    public static double GATED_RESUME_TOLERANCE_RPM = 25;
    /**
     * The flywheel must stay within GATED_RESUME_TOLERANCE_RPM for this long (every loop) before the
     * feed resumes, so the next ball meets a settled flywheel, not one still climbing or overshooting,
     * and one noisy reading (the speed reads in ~43 RPM steps) can't restart it. 0 = resume on the first
     * reading (as before, 2026-12-07).
     */
    public static long GATED_RESUME_STEADY_MS = 100;
    /**
     * Resume on the average (2026-12-11): the feed resumes once the last GATED_RESUME_STEADY_MS of readings of the
     * two-motor average have a mean within GATED_RESUME_TOLERANCE_RPM of the target (above it is fine) and none is
     * more than GATED_STOP_TOLERANCE_RPM low. The average reads in ~21 RPM steps at steady speed (e.g. -46 / -23 /
     * +40 per motor), so the old rule (every reading within -25 for 100 ms) restarted on single readings and held
     * longer than the recovery. The stop stays on single readings (a ball's dip is 200+ RPM). false = the old rule.
     */
    public static boolean GATED_RESUME_USE_AVERAGE = true;

    /**
     * INDEXED FEED (2026-12-11, LaunchFeedMode.INDEXED, the default mode): one ball at a time, so every ball meets a
     * recovered flywheel. Per ball:
     *  1. FEED: the transfer runs at INDEXED_FEED_POWER (firm, so the ball crosses the dead zone into the flywheel;
     *     0.5-0.6 left the last ball behind).
     *  2. CONTACT: the ball is in the flywheel once the SLOWER motor reads INDEXED_CONTACT_DROP_RPM below its reading
     *     at the release (or the target, if lower). A ball costs ~140-240 RPM, so the dip is the most direct signal.
     *  3. STOP (brake) once the contact is seen and sensor 4 (top) sees the NEXT ball: a clear -> ball edge at sensor
     *     4 no earlier than INDEXED_EDGE_BEFORE_DIP_MS before the contact was seen, or (balls touching, no gap seen)
     *     sensor 4 still blocked INDEXED_TOUCHING_AFTER_DIP_MS after the contact with at least
     *     INDEXED_TOUCHING_MIN_TICKS of transfer travel since the release. At most INDEXED_MAX_STOPS stops per launch.
     *  4. RELEASE the held ball once the slower motor is within INDEXED_RESUME_TOLERANCE_RPM of the target and
     *     INDEXED_MIN_GAP_MS have passed since the contact, or after INDEXED_MAX_WAIT_MS held (fires anyway, logged).
     * No stop after the last ball (no next ball reaches sensor 4): the transfer keeps feeding until CLEAR_MS clear.
     * No contact seen = no stop, so the feed can only fall back to a plain feed at INDEXED_FEED_POWER, never block.
     * Why these signals (2026-12-11 logs, 17 launches): sensor 3 never cycles during a burst (it stays "ball" until
     * the very end: its clear sits right at the threshold), so only sensor 4 sees each ball. At sensor 4 the next
     * ball's edge comes 20-146 ms (median 44) after the previous ball cleared, and the slower motor was already
     * 77-342 RPM (median 170) low at that edge in 32/32 cases, i.e. the previous ball was in the wheel. The ball
     * then blocks sensor 4 for 40-179 ms (median 72) before it reaches the wheel: the room to brake. 5/17 launches
     * had a false sensor-4 clear -> ball pair 21-55 ms after the feed start, 57-80 ms BEFORE ball 1's dip: hence the
     * dip requirement and INDEXED_EDGE_BEFORE_DIP_MS. Replaying this stop rule on those 17 launches, the first stop
     * fires on a sensor-4 edge in 17/17, 46-114 ms (median 65) before that ball would have cleared sensor 4 (about
     * when it reaches the wheel) at full feed: the braking room. Ticks alone don't work: one ball pitch measured 149-384 ticks
     * (median ~245) in the intake runs, and the tubing slips on the stack.
     * Logged per ball (tag LaunchShot): release time, why and how long it was held, slower motor at the release,
     * contact time, the low point after the contact, and how the next ball was stopped.
     */
    public static boolean INDEXED_FEED_ENABLED = false; // only read with LaunchFeedMode.ENABLED false (else the feed mode decides)
    /** Transfer power while feeding (NaN = the shot row's SHOT_TRANSFER_POWERS). */
    public static double INDEXED_FEED_POWER = 1.0;
    /** Contact: the slower motor this far below min(its reading at the release, target). Readings step ~43 RPM: 80 = 2 steps. */
    public static double INDEXED_CONTACT_DROP_RPM = 80;
    /** A sensor-4 ball edge this long before the contact was seen still counts as the next ball (the edge can come first). */
    public static long INDEXED_EDGE_BEFORE_DIP_MS = 40;
    /**
     * Touching balls (no sensor-4 gap seen): stop once sensor 4 has stayed blocked this long after the contact ...
     * Not below ~75: sensor 4 still saw the ball going in for up to 73 ms after its dip was seen (2026-12-11 logs).
     */
    public static long INDEXED_TOUCHING_AFTER_DIP_MS = 80;
    /** ... and the transfer has moved at least this far since the release (one pitch is ~150-380 ticks). */
    public static int INDEXED_TOUCHING_MIN_TICKS = 120;
    /** Release: slower motor within this of the target (it reads in ~43 RPM steps, and can sit ~25-43 low at steady speed). */
    public static double INDEXED_RESUME_TOLERANCE_RPM = 45;
    /** Release no sooner than this after the previous ball's contact was seen. */
    public static long INDEXED_MIN_GAP_MS = 150;
    /** Release anyway after holding this long (logged as a timeout). */
    public static long INDEXED_MAX_WAIT_MS = 400;
    /** At most this many stops per launch (4 balls = 3); after that it just feeds. */
    public static int INDEXED_MAX_STOPS = 3;

    public static double BOOST_POWER = 0.75; // was 1.0 (2026-12-06)
    public static long FIRST_BALL_MAX_MS = 400;
    public static boolean STALL_GUARD_ENABLED = false; // off since 2026-12-06; only read with LaunchFeedMode.ENABLED false (else the feed mode decides)
    public static double STALL_TPS = 150;
    public static long STALL_MS = 300;
    public static long STALL_BOOST_MAX_MS = 500;

    /** Hard cap on how long the gate stays open. */
    public static long MAX_FIRE_MS = 3000; // was 1500: at 0.5-0.6 transfer power 4 balls took longer (2026-12-06)

    /**
     * Debug: logs the flywheel RPM, count and transfer sensors every loop of each launch (tag LaunchTrace,
     * a few lines at the end of the launch). Off: it formats a string every loop.
     */
    public static boolean LOG_RPM_TRACE = false; // off for competition (2026-12-12; was on for the 2026-12 flywheel tests); turn on in Panels for a practice run


    /** Reverse-then-forward run-up at the start of every launch. false = straight forward feed (default since 2026-12-06). */
    public static boolean KICK_ENABLED = false;
    /**
     * Start the kick's reverse on the press with the gate still closed (2026-11-19). The top
     * artifact rests (and spins) against the closed gate; a gate swinging open while an artifact
     * presses on it can catch in the artifact's holes and jam the launch. false = the old order
     * (gate opens and the reverse starts in the same loop).
     */
    public static boolean REVERSE_BEFORE_GATE = true;
    /** REVERSE_BEFORE_GATE: open the gate this long into the reverse (if the flywheel is steady by then). */
    public static long GATE_OPEN_DELAY_MS = 60;
    /**
     * REVERSE_BEFORE_GATE: the forward feed starts no sooner than this after the gate was commanded
     * open, so it can't push the artifact into a gate still moving. Only waits when the gate opened
     * late (flywheel not steady in time); normally the reverse is long enough. 0 = never wait.
     */
    public static long MIN_GATE_LEAD_MS = 100;
    /**
     * Reverse time (ms) by artifacts loaded at the press: index 0 = 1 artifact ... index 3 = 4.
     * More artifacts = shorter, since the bottom one is close to falling out the intake.
     * PLACEHOLDERS except the 1-artifact value (the old single-ball kick time): tune on the robot.
     */
    public static long[] KICK_REVERSE_MS_BY_COUNT = {500, 350, 275, 200};
    /** Reverse transfer power during the kick (positive number; applied as reverse). */
    public static double KICK_REVERSE_POWER = 1.0;
    /** Intake motor power during the kick (forward, holds artifacts in). */
    public static double KICK_INTAKE_POWER = 1.0;
    /** Keep the intake running this long after the transfer switches to forward. */
    public static long KICK_INTAKE_EXTRA_MS = 250;


    private enum State { WAIT_STEADY, FIRING, DONE }

    /** Why the last launch ended (read by test OpModes; doesn't change behavior). */
    public enum EndReason { RUNNING, NOTHING_LOADED, EMPTY, MAX_FIRE_MS, INTERRUPTED }

    private EndReason endReason = EndReason.RUNNING;

    private final LaunchGateSubsystem gate;
    private final IntakeSubsystem intake;
    private final DriveSubsystem drive;
    private final IntakeBarSubsystem bar;
    /** null = no steady-flywheel wait and no speed logging. */
    private final LaunchSubsystem launcher;
    private long waitStartMs;
    private long steadySinceMs;
    private long gateOpenMs;
    private int lastCount;
    private double minRpm;
    private final StringBuilder rpmTrace = new StringBuilder();
    private final StringBuilder shotLog = new StringBuilder();

    private State state;
    private long stateStartMs;
    private long emptySinceMs;

    private int countAtStart;
    /** Kick logic for this launch (latched at the press so a Panels toggle mid-launch can't half-apply). */
    private boolean kickActive;
    /** Pre-stack running (gate closed, transfer pushing up), and when it started / ended. */
    private boolean prestacking;
    private long prestackStartMs, prestackEndMs = -1, prestackStallSinceMs;
    private int prestackStartTicks;
    /** Boost: active, when it started, the reference sensor state, and the stall guard timers. */
    private boolean boosting, stallBoost, feedStarted;
    private long boostStartMs, slowSinceMs;
    private int boostRefCount;
    private boolean boostRefTop;
    private int stallBoosts;
    /** LaunchFeedMode choices latched at the press. */
    private boolean useGatedFeed, useFirstBallBoost, useStallGuard;
    private double boostPower;
    /** RPM-gated feed: currently held, holds this launch, total and current hold start. */
    private boolean gatedHolding;
    private int gatedHolds;
    private long gatedHeldMs, gatedHoldStartMs, gatedResumeSinceMs = -1;
    /** GATED_RESUME_USE_AVERAGE: readings (time, two-motor average minus target) since the hold started, last GATED_RESUME_STEADY_MS. */
    private static final int GATED_WINDOW_MAX = 64;
    private final long[] gatedWinMs = new long[GATED_WINDOW_MAX];
    private final double[] gatedWinErr = new double[GATED_WINDOW_MAX];
    private int gatedWinStart, gatedWinCount;

    /** Indexed feed (latched at the press) and its per-ball state. */
    private boolean useIndexedFeed;
    private boolean idxHolding, idxStopped, idxContact, idxS4Was, idxOvershoot, idxBallPending;
    private int idxBall, idxStops, idxTimeouts, idxReleaseTicks, idxStopTicks;
    private long idxReleaseMs, idxReleaseHeldMs, idxContactMs, idxStopMs, idxLastBallEdgeMs, idxLastClearMs, idxHeldTotalMs;
    private double idxRef, idxLow, idxReleaseRpm, idxReleaseErr;
    private String idxReleaseWhy = "", idxStopHow = "";

    // Kick
    private boolean reversing;
    private long reverseMs;
    private long kickPhaseStartMs;   // start of the reverse, then start of the forward drive
    /** REVERSE_BEFORE_GATE for this launch (latched at the press). */
    private boolean reverseFirst;
    /** Plain feed: transfer held until GATE_TRAVEL_MS after the gate opened. */
    private boolean gateHold;
    /** The first forward feed after the reverse has been logged. */
    private boolean feedLogged;

    public LaunchBallsCommand(LaunchGateSubsystem gate, IntakeSubsystem intake, DriveSubsystem drive,
                              IntakeBarSubsystem bar) {
        this(gate, intake, drive, bar, null);
    }

    /** With the launcher: waits for a steady flywheel before opening the gate and logs shot speeds. */
    public LaunchBallsCommand(LaunchGateSubsystem gate, IntakeSubsystem intake, DriveSubsystem drive,
                              IntakeBarSubsystem bar, LaunchSubsystem launcher) {
        this.gate = gate;
        this.intake = intake;
        this.drive = drive;
        this.bar = bar;
        this.launcher = launcher;
        addRequirements(gate);
    }

    /**
     * This launch skips the WAIT_FOR_TURRET_SETTLED wait (the steady-flywheel wait, pre-stack etc. are
     * unchanged). For the autos, which already waited for isReadyToLaunch() (it includes the same turret
     * estimate) up to DynamicAuto.READY_TIMEOUT_MS, so the turret isn't waited on twice. Shown in the
     * gate-open log. TeleOp and the tuners don't call it; the autos only with DynamicAuto.WAIT_BEFORE_LAUNCH
     * (off since 2026-12-12).
     */
    public LaunchBallsCommand skipTurretWait() {
        turretWaitSkippedByCaller = true;
        return this;
    }

    @Override
    public void initialize() {
        endReason = EndReason.RUNNING;
        emptySinceMs = -1;
        countAtStart = intake.getArtifactCount();
        if (countAtStart == 0) {
            // Still feed: a ball above sensor 4 (no sensor sees it) would otherwise never get out.
            Log.i("LaunchBallsCommand", "Count 0: feeding CLEAR_MS anyway to clear anything above the sensors");
        }
        kickActive = KICK_ENABLED;
        // Feed mode (LaunchFeedMode), latched for this launch.
        LaunchFeedMode.latchForLaunch();
        useGatedFeed = LaunchFeedMode.rpmGatedFeed();
        useFirstBallBoost = LaunchFeedMode.firstBallBoost();
        boostPower = LaunchFeedMode.boostPower();
        useStallGuard = LaunchFeedMode.stallGuard();
        useIndexedFeed = LaunchFeedMode.indexedFeed() && launcher != null; // needs the flywheel speeds
        idxHolding = false;
        idxBallPending = false;
        reversing = false;
        reverseFirst = kickActive && REVERSE_BEFORE_GATE;
        feedLogged = false;
        gateOpenMs = 0;

        drive.requestLaunchHold();

        if (!bar.isRaised()) bar.raise(); // command the bar up; the launch doesn't wait for it

        waitStartMs = nowMs();
        loggedTurretGiveUp = false;
        // A flywheel already steady before the press counts from when it got steady (no extra STEADY_MS).
        steadySinceMs = launcher != null ? launcher.getFlywheelSteadySinceMs() : -1;
        prestacking = false;
        prestackEndMs = -1;
        boosting = false;
        feedStarted = false;
        if (reverseFirst) {
            startKick(waitStartMs, countAtStart); // reverse now, gate still closed
            enter(State.WAIT_STEADY); // gate opens after GATE_OPEN_DELAY_MS and a steady flywheel
        } else if (PRESTACK_ENABLED && !kickActive) {
            prestacking = true; // push the stack up against the closed gate first
            prestackStartMs = waitStartMs;
            prestackStallSinceMs = -1;
            prestackStartTicks = intake.getTransferTicks();
            intake.setLaunchTransferOverride(Math.abs(PRESTACK_POWER));
            enter(State.WAIT_STEADY);
        } else if ((WAIT_FOR_STEADY_FLYWHEEL || waitForTurret()) && launcher != null) {
            enter(State.WAIT_STEADY); // gate stays closed until the flywheel holds its speed (and the turret has arrived)
        } else {
            openGateAndFire(nowMs(), "no wait" + turretSkipNote());
        }
    }

    /** WAIT_STEADY: why the gate may open now, or null to keep it closed. */
    private String gateOpenReason(long now) {
        boolean waitForFlywheel = WAIT_FOR_STEADY_FLYWHEEL && launcher != null;
        if (waitForFlywheel) {
            if (flywheelSteady()) {
                if (steadySinceMs < 0) steadySinceMs = now;
            } else {
                steadySinceMs = -1;
            }
        }
        if (reverseFirst && now - waitStartMs < GATE_OPEN_DELAY_MS) return null;
        if (prestacking || (prestackEndMs >= 0 && now - prestackEndMs < PRESTACK_SETTLE_MS)) return null;
        String turretNote = turretSkipNote();
        if (waitForTurret() && !launcher.isTurretSettled()) {
            if (now - waitStartMs < MAX_TURRET_WAIT_MS) return null;
            if (!loggedTurretGiveUp) {
                loggedTurretGiveUp = true;
                Log.w("LaunchBallsCommand", "Turret not settled after " + MAX_TURRET_WAIT_MS + " ms, firing anyway");
            }
            turretNote = ", turret NOT settled";
        }
        if (!waitForFlywheel) return "no flywheel wait" + turretNote;
        // Windowed rule: the window already spans STEADY_MS, so steady now = fire now. Old rule: steady for STEADY_MS.
        boolean steadyLongEnough = STEADY_USE_WINDOW_AVERAGE ? flywheelSteady()
                : steadySinceMs >= 0 && now - steadySinceMs >= STEADY_MS;
        if (steadyLongEnough) return "steady" + steadyNote() + turretNote;
        if (now - waitStartMs >= MAX_STEADY_WAIT_MS) {
            Log.w("LaunchBallsCommand", "Flywheel not steady after " + MAX_STEADY_WAIT_MS + " ms, firing anyway");
            return "NOT steady, gave up waiting" + turretNote;
        }
        return null;
    }

    /** Opens the gate and starts the feed (and the kick). */
    private void openGateAndFire(long now, String why) {
        gate.openGate();
        if (launcher != null) launcher.setShooting(true); // SHOOTING_P_MULTIPLIER from here to the end
        enter(State.FIRING);
        gateOpenMs = now;
        lastCount = intake.getOccupiedSensorCount();
        shotLog.setLength(0);
        rpmTrace.setLength(0);
        String speed = "";
        if (launcher != null) {
            minRpm = launcher.getCurrentFlywheelRPM();
            speed = String.format(Locale.US, ", target %.0f, L/R %.0f/%.0f RPM, %.2f V, waited %d ms (%s)",
                    launcher.getTargetRPM(), launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM(),
                    launcher.getBatteryVoltage(), now - waitStartMs, why);
            // The transfer power this launch actually uses: the feed mode's latched power, else the shot row's.
            double tp = LaunchFeedMode.launchTransferPower();
            if (Double.isNaN(tp)) tp = LaunchReadinessCommand.getShotTransferPower();
            if (useIndexedFeed) tp = indexedFeedPower();
            speed += Double.isNaN(tp) || (useGatedFeed && !useIndexedFeed) ? "" : String.format(Locale.US, ", transfer %.2f", tp);
            if (LaunchSubsystem.SHOOTING_P_MULTIPLIER != 1.0) speed += String.format(Locale.US, ", P x%.2f", LaunchSubsystem.SHOOTING_P_MULTIPLIER);
            if (LaunchReadinessCommand.getRpmTrim() != 0) speed += String.format(Locale.US, ", operator trim %+.0f RPM", LaunchReadinessCommand.getRpmTrim());
        }
        Log.i("LaunchBallsCommand", "Launch: " + countAtStart + " artifact(s), "
                + (kickActive ? (reverseFirst ? "kick, reverse before gate" : "kick") : (prestackEndMs >= 0 ? "pre-stacked " : "") + (useIndexedFeed ? "indexed feed" : useGatedFeed && launcher != null ? "RPM-gated feed" : "feed")) + speed
                + (LaunchFeedMode.ENABLED ? ", mode " + LaunchFeedMode.get() : ""));
        if (launcher != null) Log.i("LaunchShot", "gate open" + speed);
        if (kickActive && !reverseFirst) startKick(now, countAtStart);
        gateHold = !kickActive && GATE_TRAVEL_MS > 0;
        if (gateHold) intake.setLaunchTransferOverride(0); // let the gate swing open first
    }

    /** WAIT_FOR_TURRET_SETTLED applies: on, a launcher to ask, and not a moving shot. */
    private boolean waitForTurret() {
        return WAIT_FOR_TURRET_SETTLED && launcher != null && !turretWaitSkippedByCaller
                && !LaunchReadinessCommand.ENABLE_MOVING_SHOT_COMPENSATION;
    }

    /** Gate-open log note when the caller skipped the turret wait, else "". */
    private String turretSkipNote() {
        return turretWaitSkippedByCaller ? ", turret wait skipped (auto already waited)" : "";
    }

    /** Window mean for the gate-open log ("steady (avg -5 RPM, 7 readings)"), or "" with the old rule. */
    private String steadyNote() {
        if (!STEADY_USE_WINDOW_AVERAGE || launcher == null) return "";
        double m = launcher.getSteadyWindowMeanError();
        return Double.isNaN(m) ? "" : String.format(java.util.Locale.US, " (avg %+.0f RPM, %d readings)", m, launcher.getSteadyWindowCount());
    }

    /**
     * Windowed rule (STEADY_USE_WINDOW_AVERAGE): LaunchSubsystem's steady window has passed for a full STEADY_MS.
     * Old rule: both motors within STEADY_TOLERANCE_RPM of the target and not in bang-bang.
     */
    private boolean flywheelSteady() {
        if (STEADY_USE_WINDOW_AVERAGE) return launcher.isFlywheelSteady();
        double target = launcher.getTargetRPM();
        return target > 0 && !launcher.isFlywheelInBangBang()
                && Math.abs(launcher.getLeftFlywheelRPM() - target) <= STEADY_TOLERANCE_RPM
                && Math.abs(launcher.getRightFlywheelRPM() - target) <= STEADY_TOLERANCE_RPM;
    }

    @Override
    public void execute() {
        long now = nowMs();
        if (state == State.DONE) return;

        // Keep the bar up for the whole launch (undoes an operator toggle mid-launch).
        if (!bar.isRaised()) bar.raise();

        if (state == State.WAIT_STEADY) {
            if (reverseFirst) updateKick(now); // reverse running; holds the transfer if it ends first
            if (prestacking) updatePrestack(now);
            String why = gateOpenReason(now);
            if (why != null) openGateAndFire(now, why);
            return;
        }
        logShots(now);

        if (gateHold) {
            if (now - gateOpenMs < GATE_TRAVEL_MS) return; // transfer held, gate still opening
            gateHold = false;
            intake.clearLaunchTransferOverride();
        }
        if (!kickActive) updateFeedPower(now);

        if (!updateKick(now)) {
            // Still reversing: no completion checks yet, only the backstop below.
        } else if (idxHolding) {
            emptySinceMs = -1; // indexed feed holding a ball (it may sit just above sensor 4): not empty yet
        } else if (intake.isTransferClear()) {
            if (emptySinceMs < 0) emptySinceMs = now;
            if (now - emptySinceMs >= CLEAR_MS) {
                intake.launchEnded(true);
                endReason = EndReason.EMPTY;
                enter(State.DONE);
            }
        } else {
            emptySinceMs = -1;
        }

        if (state == State.FIRING && now - stateStartMs >= MAX_FIRE_MS) {
            Log.w("LaunchBallsCommand", "Hit MAX_FIRE_MS | " + intake.sensorString());
            intake.launchEnded(intake.isTransferClear());
            endReason = EndReason.MAX_FIRE_MS;
            enter(State.DONE);
        }
    }

    /**
     * Advances the kick: ends the reverse after reverseMs (transfer back to full forward) and stops
     * the intake KICK_INTAKE_EXTRA_MS later. Returns false while still reversing.
     */
    private boolean updateKick(long now) {
        if (reversing) {
            if (now - kickPhaseStartMs < reverseMs) return false;
            if (reverseFirst && (state != State.FIRING || now - gateOpenMs < MIN_GATE_LEAD_MS)) {
                intake.setLaunchTransferOverride(0); // reverse done, gate not (long enough) open: hold
                return false;
            }
            if (reverseFirst && !feedLogged) {
                feedLogged = true;
                Log.i("LaunchBallsCommand", String.format(Locale.US, "Feed forward at +%d ms after the press, gate opened at +%d ms",
                        now - waitStartMs, gateOpenMs - waitStartMs));
            }
            reversing = false;
            kickPhaseStartMs = now;
            intake.clearLaunchTransferOverride(); // back to full forward launch power
        }
        if (intake.hasLaunchIntakeOverride() && now - kickPhaseStartMs >= KICK_INTAKE_EXTRA_MS) {
            intake.clearLaunchIntakeOverride(); // intake off for the rest of the launch
        }
        return true;
    }

    private void addGatedReading(long now, double err) {
        if (gatedWinCount == GATED_WINDOW_MAX) {
            gatedWinStart = (gatedWinStart + 1) % GATED_WINDOW_MAX;
            gatedWinCount--;
        }
        int i = (gatedWinStart + gatedWinCount) % GATED_WINDOW_MAX;
        gatedWinMs[i] = now;
        gatedWinErr[i] = err;
        gatedWinCount++;
        while (gatedWinCount > 1 && now - gatedWinMs[gatedWinStart] > GATED_RESUME_STEADY_MS) {
            gatedWinStart = (gatedWinStart + 1) % GATED_WINDOW_MAX;
            gatedWinCount--;
        }
    }

    /** Resume test: mean of the window at most GATED_RESUME_TOLERANCE_RPM low, no reading more than GATED_STOP_TOLERANCE_RPM low. */
    private boolean gatedWindowRecovered() {
        if (gatedWinCount == 0) return false;
        double sum = 0;
        for (int k = 0; k < gatedWinCount; k++) {
            double e = gatedWinErr[(gatedWinStart + k) % GATED_WINDOW_MAX];
            if (e < -GATED_STOP_TOLERANCE_RPM) return false;
            sum += e;
        }
        return sum / gatedWinCount >= -GATED_RESUME_TOLERANCE_RPM;
    }

    /** Plain feed: first-ball boost, then the row power, with the stall guard (see FIRST_BALL_BOOST_ENABLED). */
    private void updateFeedPower(long now) {
        if (useIndexedFeed) {
            updateIndexedFeed(now);
            return;
        }
        if (useGatedFeed && launcher != null) {
            double target = launcher.getTargetRPM();
            double rpm = (launcher.getLeftFlywheelRPM() + launcher.getRightFlywheelRPM()) / 2.0;
            if (!feedStarted) {
                feedStarted = true;
                gatedHolding = false;
                gatedHolds = 0;
                gatedHeldMs = 0;
            }
            if (!gatedHolding && rpm < target - GATED_STOP_TOLERANCE_RPM) {
                gatedHolding = true;
                gatedHolds++;
                gatedHoldStartMs = now;
                gatedResumeSinceMs = -1;
                gatedWinStart = 0;
                gatedWinCount = 0;
            } else if (gatedHolding && GATED_RESUME_USE_AVERAGE) {
                addGatedReading(now, rpm - target);
                if (now - gatedHoldStartMs >= GATED_RESUME_STEADY_MS && gatedWindowRecovered()) {
                    gatedHolding = false;
                    gatedHeldMs += now - gatedHoldStartMs;
                }
            } else if (gatedHolding) {
                if (rpm >= target - GATED_RESUME_TOLERANCE_RPM) {
                    if (gatedResumeSinceMs < 0) gatedResumeSinceMs = now;
                    if (now - gatedResumeSinceMs >= GATED_RESUME_STEADY_MS) {
                        gatedHolding = false;
                        gatedResumeSinceMs = -1;
                        gatedHeldMs += now - gatedHoldStartMs;
                    }
                } else {
                    gatedResumeSinceMs = -1; // dropped out again: the steady time restarts
                }
            }
            intake.setLaunchTransferOverride(gatedHolding ? 0 : Math.abs(GATED_FEED_POWER));
            return;
        }
        if (!feedStarted) {
            feedStarted = true;
            stallBoosts = 0;
            slowSinceMs = -1;
            if (useFirstBallBoost) startBoost(now, false);
            return;
        }
        if (boosting) {
            boolean ballLeft = (boostRefTop && !intake.isSlotOccupied(3)) || intake.getOccupiedSensorCount() < boostRefCount;
            long limit = stallBoost ? STALL_BOOST_MAX_MS : FIRST_BALL_MAX_MS;
            if (ballLeft || now - boostStartMs >= limit) {
                boosting = false;
                intake.clearLaunchTransferOverride(); // row power
                slowSinceMs = -1;
                Log.i("LaunchBallsCommand", String.format(Locale.US, "%s boost done at +%d ms after the gate (%s, %d ms) | %s",
                        stallBoost ? "STALL" : "First-ball", now - gateOpenMs, ballLeft ? "ball left" : "time limit",
                        now - boostStartMs, intake.sensorString()));
            }
            return;
        }
        if (!useStallGuard || intake.isTransferClear() || stallBoosts >= 3) return;
        if (Math.abs(intake.getTransferVelocity()) < STALL_TPS) {
            if (slowSinceMs < 0) slowSinceMs = now;
            if (now - slowSinceMs >= STALL_MS) {
                stallBoosts++;
                Log.w("LaunchBallsCommand", String.format(Locale.US, "Transfer STALLED %d ms at row power (+%d ms after the gate): boost %d | %s",
                        now - slowSinceMs, now - gateOpenMs, stallBoosts, intake.sensorString()));
                startBoost(now, true);
            }
        } else {
            slowSinceMs = -1;
        }
    }

    /** Indexed feed power: INDEXED_FEED_POWER; NaN = the shot row's (SmartIntakeCommand.LAUNCH_TRANSFER_POWER without one). */
    private static double indexedFeedPower() {
        double p = INDEXED_FEED_POWER;
        if (Double.isNaN(p)) p = LaunchReadinessCommand.getShotTransferPower();
        if (Double.isNaN(p)) p = SmartIntakeCommand.LAUNCH_TRANSFER_POWER;
        return Math.max(0, Math.min(1, Math.abs(p)));
    }

    /** See INDEXED_FEED_ENABLED. Every FIRING loop once the feed may start (after GATE_TRAVEL_MS). */
    private void updateIndexedFeed(long now) {
        double target = launcher.getTargetRPM();
        // The slower motor: the left encoder over-reads while recovering (belt slip, 2026-12-11 logs).
        double slow = Math.min(launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM());
        boolean s4 = intake.isSlotOccupied(3);
        if (!feedStarted) {
            feedStarted = true;
            idxBall = 0;
            idxStops = 0;
            idxTimeouts = 0;
            idxHeldTotalMs = 0;
            idxS4Was = s4;
            idxRelease(now, slow, target, "first ball, gate open", 0);
            return;
        }
        if (s4 && !idxS4Was) idxLastBallEdgeMs = now;
        if (!s4 && idxS4Was) idxLastClearMs = now;
        idxS4Was = s4;
        if (idxContact) idxLow = Math.min(idxLow, slow); // the low point after the contact, until the next release

        if (idxHolding) {
            if (!s4) idxOvershoot = true;
            long held = now - idxStopMs;
            boolean recovered = slow >= target - INDEXED_RESUME_TOLERANCE_RPM;
            if (recovered && now - idxContactMs >= INDEXED_MIN_GAP_MS) {
                idxRelease(now, slow, target, "recovered", held);
            } else if (held >= INDEXED_MAX_WAIT_MS) {
                idxTimeouts++;
                idxRelease(now, slow, target, recovered ? "TIMEOUT, min gap" : "TIMEOUT, not recovered", held);
            }
            return;
        }

        if (!idxContact && slow <= Math.min(idxRef, target) - INDEXED_CONTACT_DROP_RPM) {
            idxContact = true; // the released ball is in the flywheel
            idxContactMs = now;
            idxLow = slow;
        }
        if (!idxContact || !s4 || idxStops >= INDEXED_MAX_STOPS) return; // keep feeding
        String how = null;
        if (idxLastBallEdgeMs >= 0 && idxLastBallEdgeMs >= idxContactMs - INDEXED_EDGE_BEFORE_DIP_MS) {
            how = "sensor 4 edge";
        } else if (idxLastClearMs < idxContactMs && now - idxContactMs >= INDEXED_TOUCHING_AFTER_DIP_MS
                && intake.getTransferTicks() - idxReleaseTicks >= INDEXED_TOUCHING_MIN_TICKS) {
            how = "touching, sensor 4 blocked " + (now - idxContactMs) + " ms after the contact";
        }
        if (how == null) return;
        idxHolding = true; // brake: the next ball waits at sensor 4
        idxStopped = true;
        idxStops++;
        idxStopMs = now;
        idxStopHow = how;
        idxStopTicks = intake.getTransferTicks() - idxReleaseTicks;
        idxOvershoot = false;
        intake.setLaunchTransferOverride(0);
        intake.setTransferMotorPower(0); // now, not a loop later through SmartIntakeCommand
    }

    /** Indexed feed: releases the next ball (logs the previous one). */
    private void idxRelease(long now, double slow, double target, String why, long held) {
        if (idxHolding) idxHeldTotalMs += held;
        if (idxBallPending) logIndexedBall();
        idxHolding = false;
        idxStopped = false;
        idxBall++;
        idxBallPending = true;
        idxReleaseMs = now;
        idxReleaseWhy = why;
        idxReleaseHeldMs = held;
        idxReleaseRpm = slow;
        idxReleaseErr = slow - target;
        idxRef = slow;
        idxContact = false;
        idxLastBallEdgeMs = -1;
        idxLastClearMs = -1;
        idxReleaseTicks = intake.getTransferTicks();
        double p = indexedFeedPower();
        intake.setLaunchTransferOverride(p);
        intake.setTransferMotorPower(p);
    }

    /** One LaunchShot line per indexed ball (times after the gate opened). */
    private void logIndexedBall() {
        idxBallPending = false;
        double target = launcher.getTargetRPM();
        Log.i("LaunchShot", String.format(Locale.US,
                "ball %d: released +%d ms (%s, held %d ms, slower motor %.0f = %+.0f RPM), contact %s, low %s, %s",
                idxBall, idxReleaseMs - gateOpenMs, idxReleaseWhy, idxReleaseHeldMs, idxReleaseRpm, idxReleaseErr,
                idxContact ? "+" + (idxContactMs - gateOpenMs) + " ms (dip)" : "NOT seen",
                idxContact ? String.format(Locale.US, "%.0f = %+.0f RPM", idxLow, idxLow - target) : "-",
                idxStopped ? String.format(Locale.US, "next ball stopped at +%d ms by %s, %d ticks after the release%s",
                        idxStopMs - gateOpenMs, idxStopHow, idxStopTicks, idxOvershoot ? ", it slid past sensor 4" : "")
                        : "no stop (last ball, or no next ball seen)"));
    }

    private void startBoost(long now, boolean stall) {
        boosting = true;
        stallBoost = stall;
        boostStartMs = now;
        boostRefCount = intake.getOccupiedSensorCount();
        boostRefTop = intake.isSlotOccupied(3);
        intake.setLaunchTransferOverride(Math.abs(boostPower));
    }

    /** Pre-stack: ends on a transfer stall (after PRESTACK_MIN_MS) or at PRESTACK_MAX_MS, then holds the transfer. */
    private void updatePrestack(long now) {
        long elapsed = now - prestackStartMs;
        double v = Math.abs(intake.getTransferVelocity());
        if (v < PRESTACK_STALL_TPS) {
            if (prestackStallSinceMs < 0) prestackStallSinceMs = now;
        } else {
            prestackStallSinceMs = -1;
        }
        boolean stalled = elapsed >= PRESTACK_MIN_MS && prestackStallSinceMs >= 0 && now - prestackStallSinceMs >= PRESTACK_STALL_MS;
        if (!stalled && elapsed < PRESTACK_MAX_MS) return;
        prestacking = false;
        prestackEndMs = now;
        intake.setLaunchTransferOverride(0); // stop; the gate opens next
        Log.i("LaunchBallsCommand", String.format(Locale.US, "Pre-stack done (%s) after %d ms: %d ticks, %.0f ticks/s at the end | %s",
                stalled ? "stalled" : "PRESTACK_MAX_MS", elapsed, intake.getTransferTicks() - prestackStartTicks, v, intake.sensorString()));
    }

    /** Starts a reverse-then-forward run-up sized for {@code artifacts} loaded; intake runs to hold them in. */
    private void startKick(long now, int artifacts) {
        reversing = true;
        reverseMs = Math.max(0, reverseMsFor(artifacts));
        kickPhaseStartMs = now;
        intake.setLaunchTransferOverride(-Math.abs(KICK_REVERSE_POWER));
        intake.setLaunchIntakeOverride(Math.abs(KICK_INTAKE_POWER));
        Log.i("LaunchBallsCommand", "Kick: " + artifacts + " artifact(s), reverse " + reverseMs + " ms");
    }

    private static long reverseMsFor(int artifacts) {
        long[] table = KICK_REVERSE_MS_BY_COUNT;
        if (table.length == 0) return 0;
        int i = Math.max(0, Math.min(artifacts - 1, table.length - 1));
        return Math.max(0, table[i]);
    }

    /** Per-exit flywheel speed: each count drop while firing is one artifact gone from the slot sensors. */
    private void logShots(long now) {
        if (launcher == null || state != State.FIRING) return;
        double rpm = launcher.getCurrentFlywheelRPM();
        minRpm = Math.min(minRpm, rpm);
        if (LOG_RPM_TRACE) {
            rpmTrace.append(String.format(Locale.US, "%s%d:%.0f/%.0f/%d%s", rpmTrace.length() > 0 ? " " : "", now - gateOpenMs,
                    launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM(), intake.getArtifactCount(),
                    idxHolding ? "h" : "")); // h = indexed feed holding the next ball
        }
        int count = intake.getOccupiedSensorCount();
        if (count < lastCount) {
            shotLog.append(String.format(Locale.US, "%s+%d ms: %.0f/%.0f", shotLog.length() > 0 ? ", " : "",
                    now - gateOpenMs, launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM()));
        }
        lastCount = count;
    }

    @Override
    public void end(boolean interrupted) {
        if (launcher != null) launcher.setShooting(false);
        if (useGatedFeed && launcher != null && feedStarted) {
            if (gatedHolding) gatedHeldMs += nowMs() - gatedHoldStartMs;
            Log.i("LaunchBallsCommand", String.format(Locale.US, "RPM-gated feed: %d hold(s), %d ms held (stop below -%.0f, resume at -%.0f RPM for %d ms, power %.2f)",
                    gatedHolds, gatedHeldMs, GATED_STOP_TOLERANCE_RPM, GATED_RESUME_TOLERANCE_RPM, GATED_RESUME_STEADY_MS, GATED_FEED_POWER));
        }
        if (useIndexedFeed && feedStarted) {
            if (idxBallPending) logIndexedBall();
            if (idxHolding) idxHeldTotalMs += nowMs() - idxStopMs;
            Log.i("LaunchBallsCommand", String.format(Locale.US, "Indexed feed: %d ball(s) released, %d stop(s), %d timeout(s), %d ms held"
                            + " (power %.2f, contact -%.0f RPM, resume within %.0f RPM, min gap %d ms, max wait %d ms)",
                    idxBall, idxStops, idxTimeouts, idxHeldTotalMs, indexedFeedPower(), INDEXED_CONTACT_DROP_RPM,
                    INDEXED_RESUME_TOLERANCE_RPM, INDEXED_MIN_GAP_MS, INDEXED_MAX_WAIT_MS));
            idxHolding = false;
        }
        if (interrupted && endReason == EndReason.RUNNING) endReason = EndReason.INTERRUPTED;
        if (launcher != null && gateOpenMs > 0 && state != State.WAIT_STEADY) {
            Log.i("LaunchShot", String.format(Locale.US, "done (%s): target %.0f, exits at [%s] L/R RPM, burst min %.0f RPM, %.2f V | %s",
                    endReason.name().toLowerCase(Locale.US), launcher.getTargetRPM(), shotLog, minRpm, launcher.getBatteryVoltage(),
                    intake.sensorString()));
            if (LOG_RPM_TRACE && rpmTrace.length() > 0) {
                // ms after gate open : left/right RPM / count, every loop.
                Log.i("LaunchTrace", "start " + countAtStart + " artifact(s), target " + Math.round(launcher.getTargetRPM())
                        + " | format: ms:L/R/count");
                for (int i = 0; i < rpmTrace.length(); i += 1500) {
                    Log.i("LaunchTrace", rpmTrace.substring(i, Math.min(rpmTrace.length(), i + 1500)));
                }
            }
        }
        intake.clearLaunchTransferOverride();
        intake.clearLaunchIntakeOverride();
        gate.closeGate();
        drive.releaseLaunchHold();
    }

    @Override
    public boolean isFinished() {
        return state == State.DONE;
    }

    public EndReason getEndReason() {
        return endReason;
    }

    /** Gate still closed: waiting for a steady flywheel (and, reversing first, GATE_OPEN_DELAY_MS). */
    public boolean isWaitingForFlywheel() {
        return state == State.WAIT_STEADY;
    }

    private void enter(State next) {
        state = next;
        stateStartMs = nowMs();
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }
}
