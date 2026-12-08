package org.firstinspires.ftc.teamcode.commands;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchGateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;

import java.util.Locale;

/**
 * Default command for the intake. Picks a state every loop:
 *
 *  LAUNCHING (gate open, or a launch command's transfer override is set): the transfer feeds the
 *      launcher at the shot row's LaunchReadinessCommand.SHOT_TRANSFER_POWERS (or the override, e.g. the kick's reverse); the intake motor is
 *      off unless a launch command overrides it.
 *  INTAKING (fewer than 4 inside, or the PACK run still going): intake motor forward; the transfer only
 *      moves in FILL RUNS (below), so the stack fills from the bottom up and nothing presses on the gate.
 *  FULL (4 inside, no run): intake and transfer stopped. A 5th ball at the entry beam reverses the intake
 *      motor IntakeSubsystem.FULL_EJECT_MS to push it out (G407: never control more than 4).
 *
 * FILL RULE (the BEAM_CLEAR rule from PollenTransferTest, which tested best on 2026-12-02):
 *  - Each new ball at the entry beam (IntakeSubsystem.takeNewEntry()) starts one ENTRY run: the transfer
 *    runs until the entry beam clears, plus BEAM_CLEAR_EXTRA_TICKS. The new ball then waits in the gap just
 *    above the beam, touching the ball above it, so the stack stays packed (the beam is ~2 slots below
 *    sensor 1: stopping at sensor 1 would leave a gap after every ball). Each completed run counts one
 *    ball in (IntakeSubsystem.markBallIn()).
 *  - Two touching balls fed back to back block the beam once: a run whose beam stayed blocked
 *    TWO_BALL_BLOCKED_MS or longer counts 2 (not on retries). With 3 counted and sensor 4 empty, a PACK
 *    run lifts the stack so IntakeSubsystem's all-4-sensors rule can see a 4th (PACK_CHECK_AT_3).
 *  - If the beam is still blocked after MAX_ENTRY_RUN_TICKS (the transfer didn't grip the ball), the run
 *    stops and the ball isn't marked in.
 *  - After the 4th ball a PACK run lifts the stack until sensor 4 sees the top ball (MAX_PACK_TICKS cap):
 *    balls at sensors 1-4, the gap empty, so a 5th is seen at the beam.
 *  - Run power goes up with the balls inside (RUN_POWER_BY_COUNT); every run also stops after RUN_TIMEOUT_MS.
 *  Logged with tag IntakeFill.
 *
 * Other commands that require the intake (ReverseIntakeCommand) interrupt this one; the scheduler
 * restarts it when they finish.
 */
@Configurable
public class SmartIntakeCommand extends CommandBase {

    /** Transfer power while feeding the launcher when LaunchReadinessCommand isn't running (it sets it per shot row: SHOT_TRANSFER_POWERS). */
    public static double LAUNCH_TRANSFER_POWER = 1.0;
    /** Intake motor power while intaking. */
    public static double INTAKE_POWER = 1.0;

    /** Fill run power by balls already inside (index 0 = empty ... 3 = three in). From the bench test. */
    public static double[] RUN_POWER_BY_COUNT = {0.6, 0.75, 0.9, 1.0};
    /** ENTRY run: keep going this many ticks after the beam clears (the ball fully past it). */
    public static int BEAM_CLEAR_EXTRA_TICKS = 10;
    /** ENTRY run: give up (ball not gripped, not counted) after this many ticks with the beam still blocked. */
    public static int MAX_ENTRY_RUN_TICKS = 350; // 140 on the bench, then 250; on the robot a ball takes ~160-270 ticks to clear the beam (2026-12-06), and 250 gave up on a touching pair at 258
    /**
     * Two balls fed back to back touch and go through the entry beam as ONE blocked period, so the beam
     * sees one ball. They keep it blocked longer: 334-450 ms for pairs, 207-282 ms for single balls
     * (2026-12-06 robot test, powers 0.6-1.0; the encoder ticks while blocked did not separate them).
     * An ENTRY run whose beam stayed blocked at least this long counts 2 balls. 0 = off.
     */
    public static long TWO_BALL_BLOCKED_MS = 350; // 310 first; 2nd test: pairs 255-573 ms, singles up to 296, so only the long ones; IntakeSubsystem.ALL_SLOTS_FULL_MS catches the rest at 4
    /** PACK run after the 4th ball: on, and its cap in ticks. */
    public static boolean PACK_AFTER_4 = true;
    public static int MAX_PACK_TICKS = 150;
    /**
     * After an ENTRY run that leaves 3 counted with sensor 4 empty, PACK the stack (lift until sensor 4
     * sees the top ball). Packed, 4 real balls read XXXX, which IntakeSubsystem.ALL_SLOTS_FULL_MS turns
     * into a count of 4; 3 read -XXX. Catches a pair the beam saw as one ball when the stack rested low
     * (4 balls at XXX-, 2026-12-06).
     */
    public static boolean PACK_CHECK_AT_3 = true;
    /** Any fill run stops after this long. */
    public static long RUN_TIMEOUT_MS = 1500;
    /**
     * A ball still in the entry beam with the transfer idle (not gripped last time, or it arrived during
     * another run) gets another ENTRY run after this long, up to ENTRY_RETRIES times per blocked beam.
     */
    public static long ENTRY_RETRY_MS = 500;
    public static int ENTRY_RETRIES = 2;

    public enum State { LAUNCHING, INTAKING, FULL }
    private enum Run { NONE, ENTRY, PACK }

    private static final String TAG = "IntakeFill";

    private final IntakeSubsystem intake;
    private final LaunchGateSubsystem gate;
    // Kept for future position-based behavior (e.g. only intake outside the launch zone).
    @SuppressWarnings("unused")
    private final OdometrySubsystem odometry;

    private State state;
    private Run run = Run.NONE;
    private int runStartTicks;
    private long runStartMs;
    private int beamClearTicks;
    private long longestBlockedMs;
    private boolean retryRun;
    private double runPower;
    private boolean ejectedThisFifth;
    private int retriesThisBlock;

    public SmartIntakeCommand(IntakeSubsystem intake, LaunchGateSubsystem gate, OdometrySubsystem odometry) {
        this.intake = intake;
        this.gate = gate;
        this.odometry = odometry;
        // Only the intake is required: the gate is read, never commanded, so launch commands that
        // require the gate are not interrupted by this one.
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        state = null;
        endRun("command (re)started");
        intake.clearNewEntries(); // entries seen while another command had the intake don't count
    }

    @Override
    public void execute() {
        long now = System.nanoTime() / 1_000_000L;
        State next;
        if (gate.isGateOpen() || intake.hasLaunchTransferOverride()) next = State.LAUNCHING;
        else if (run == Run.NONE && intake.isFull()) next = State.FULL;
        else next = State.INTAKING;

        intake.setLaunching(next == State.LAUNCHING);
        if (next == State.LAUNCHING && run != Run.NONE) endRun("launch started");

        switch (next) {
            case LAUNCHING:
                intake.clearNewEntries();
                if (intake.hasLaunchIntakeOverride()) intake.setIntakeMotorPower(intake.getLaunchIntakeOverride());
                else intake.stopIntakeMotorOnly();
                intake.setTransferMotorPower(intake.hasLaunchTransferOverride()
                        ? intake.getLaunchTransferOverride() : launchTransferPower());
                break;
            case INTAKING:
                // The intake motor stops as soon as 4 are in (also during the PACK run): no 5th.
                if (intake.isFull()) intake.stopIntakeMotorOnly();
                else intake.setIntakeMotorPower(INTAKE_POWER);
                updateFillRun(now);
                break;
            case FULL:
                intake.stopTransferMotorOnly();
                if (state != State.FULL) ejectedThisFifth = false;
                if (intake.takeNewEntry() || (intake.isEntryBlocked() && !ejectedThisFifth)) {
                    if (!intake.isFullEjecting()) intake.startFullEject();
                    ejectedThisFifth = true;
                } else if (!intake.isEntryBlocked()) {
                    ejectedThisFifth = false;
                }
                if (!intake.isFullEjecting()) intake.stopIntakeMotorOnly();
                break;
        }
        state = next;
    }

    /** Feed power for this shot: the shot table's (LaunchReadinessCommand.SHOT_TRANSFER_POWERS), else LAUNCH_TRANSFER_POWER. */
    private static double launchTransferPower() {
        double mode = org.firstinspires.ftc.teamcode.common.LaunchFeedMode.launchTransferPower(); // operator feed mode
        double p = Double.isNaN(mode) ? LaunchReadinessCommand.getShotTransferPower() : mode;
        return Double.isNaN(p) ? LAUNCH_TRANSFER_POWER : Math.max(0, Math.min(1, p));
    }

    private void updateFillRun(long now) {
        if (run == Run.NONE) {
            intake.stopTransferMotorOnly();
            if (!intake.isEntryBlocked()) retriesThisBlock = 0;
            if (intake.takeNewEntry()) {
                if (intake.isFull()) {
                    Log.i(TAG, "new ball at the entry with 4 inside: not taken | " + intake.sensorString());
                } else {
                    retriesThisBlock = 0;
                    retryRun = false;
                    startRun(Run.ENTRY, now);
                }
            } else if (!intake.isFull() && intake.getEntryBlockedMs() >= ENTRY_RETRY_MS && retriesThisBlock < ENTRY_RETRIES) {
                retriesThisBlock++;
                Log.i(TAG, "ball still in the entry beam after " + intake.getEntryBlockedMs() + " ms: retry "
                        + retriesThisBlock + "/" + ENTRY_RETRIES);
                retryRun = true;
                startRun(Run.ENTRY, now);
            }
            return;
        }
        intake.setTransferMotorPower(runPower);
        int moved = intake.getTransferTicks() - runStartTicks;
        if (run == Run.ENTRY) {
            // Blocked time inside this run only (a ball stuck in the beam before a retry doesn't count).
            if (intake.isEntryBlocked()) longestBlockedMs = Math.max(longestBlockedMs,
                    Math.min(intake.getEntryBlockedMs(), now - runStartMs));
            if (beamClearTicks == Integer.MIN_VALUE && !intake.isEntryBlocked()) beamClearTicks = intake.getTransferTicks();
            if (beamClearTicks != Integer.MIN_VALUE && intake.getTransferTicks() - beamClearTicks >= BEAM_CLEAR_EXTRA_TICKS) {
                boolean pair = TWO_BALL_BLOCKED_MS > 0 && !retryRun && longestBlockedMs >= TWO_BALL_BLOCKED_MS;
                if (pair) intake.markBallsIn(2, "2 balls in (one run, beam blocked " + longestBlockedMs + " ms)");
                else intake.markBallIn();
                boolean nowFull = intake.isFull();
                endRun(String.format(Locale.US, "%s (beam cleared after %d ticks, blocked %d ms), %d inside",
                        pair ? "2 BALLS in" : "ball in", beamClearTicks - runStartTicks, longestBlockedMs,
                        intake.getArtifactCount()));
                if (nowFull && PACK_AFTER_4) startRun(Run.PACK, now);
                else if (PACK_CHECK_AT_3 && intake.getArtifactCount() == 3 && !intake.isSlotOccupied(3)) {
                    Log.i(TAG, "3 counted, sensor 4 empty: PACK to check for a 4th");
                    startRun(Run.PACK, now);
                }
                return;
            }
            if (beamClearTicks == Integer.MIN_VALUE && moved >= MAX_ENTRY_RUN_TICKS) {
                endRun("beam still blocked after " + moved + " ticks: ball not gripped, NOT counted");
                return;
            }
        } else { // PACK
            if (intake.isSlotOccupied(3)) {
                endRun("PACKED: top ball at sensor 4 after " + moved + " ticks");
                return;
            }
            if (moved >= MAX_PACK_TICKS) {
                endRun("PACK stopped after " + moved + " ticks without a ball at sensor 4");
                return;
            }
        }
        if (now - runStartMs >= RUN_TIMEOUT_MS) endRun("TIMEOUT after " + moved + " ticks");
    }

    private void startRun(Run kind, long now) {
        int inside = Math.min(intake.getArtifactCount(), RUN_POWER_BY_COUNT.length - 1);
        runPower = RUN_POWER_BY_COUNT.length > 0 ? RUN_POWER_BY_COUNT[Math.max(0, inside)] : 0.8;
        run = kind;
        runStartTicks = intake.getTransferTicks();
        runStartMs = now;
        beamClearTicks = Integer.MIN_VALUE;
        longestBlockedMs = 0;
        intake.setFillRunActive(true);
        intake.setTransferMotorPower(runPower);
        Log.i(TAG, String.format(Locale.US, "%s run start: %d inside, power %.2f | %s",
                kind, intake.getArtifactCount(), runPower, intake.sensorString()));
    }

    private void endRun(String why) {
        if (run != Run.NONE) {
            Log.i(TAG, String.format(Locale.US, "%s run done: %s | %s", run, why, intake.sensorString()));
        }
        run = Run.NONE;
        intake.setFillRunActive(false);
        intake.stopTransferMotorOnly();
    }

    @Override
    public void end(boolean interrupted) {
        endRun(interrupted ? "interrupted" : "ended");
        intake.setLaunching(false);
        intake.stopIntakeAndTransfer();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    public State getState() {
        return state;
    }
}
