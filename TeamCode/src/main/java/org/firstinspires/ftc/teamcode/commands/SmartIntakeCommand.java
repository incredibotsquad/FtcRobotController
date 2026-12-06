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
 *      launcher at LAUNCH_TRANSFER_POWER (or the override, e.g. the kick's reverse); the intake motor is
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

    /** Transfer power while feeding the launcher. */
    public static double LAUNCH_TRANSFER_POWER = 1.0;
    /** Intake motor power while intaking. */
    public static double INTAKE_POWER = 1.0;

    /** Fill run power by balls already inside (index 0 = empty ... 3 = three in). From the bench test. */
    public static double[] RUN_POWER_BY_COUNT = {0.6, 0.75, 0.9, 1.0};
    /** ENTRY run: keep going this many ticks after the beam clears (the ball fully past it). */
    public static int BEAM_CLEAR_EXTRA_TICKS = 10;
    /** ENTRY run: give up (ball not gripped, not counted) after this many ticks with the beam still blocked. */
    public static int MAX_ENTRY_RUN_TICKS = 250; // 140 on the bench; on the robot a ball takes ~150-170 ticks to clear the beam
    /** PACK run after the 4th ball: on, and its cap in ticks. */
    public static boolean PACK_AFTER_4 = true;
    public static int MAX_PACK_TICKS = 150;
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
                        ? intake.getLaunchTransferOverride() : LAUNCH_TRANSFER_POWER);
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

    private void updateFillRun(long now) {
        if (run == Run.NONE) {
            intake.stopTransferMotorOnly();
            if (!intake.isEntryBlocked()) retriesThisBlock = 0;
            if (intake.takeNewEntry()) {
                if (intake.isFull()) {
                    Log.i(TAG, "new ball at the entry with 4 inside: not taken | " + intake.sensorString());
                } else {
                    retriesThisBlock = 0;
                    startRun(Run.ENTRY, now);
                }
            } else if (!intake.isFull() && intake.getEntryBlockedMs() >= ENTRY_RETRY_MS && retriesThisBlock < ENTRY_RETRIES) {
                retriesThisBlock++;
                Log.i(TAG, "ball still in the entry beam after " + intake.getEntryBlockedMs() + " ms: retry "
                        + retriesThisBlock + "/" + ENTRY_RETRIES);
                startRun(Run.ENTRY, now);
            }
            return;
        }
        intake.setTransferMotorPower(runPower);
        int moved = intake.getTransferTicks() - runStartTicks;
        if (run == Run.ENTRY) {
            if (beamClearTicks == Integer.MIN_VALUE && !intake.isEntryBlocked()) beamClearTicks = intake.getTransferTicks();
            if (beamClearTicks != Integer.MIN_VALUE && intake.getTransferTicks() - beamClearTicks >= BEAM_CLEAR_EXTRA_TICKS) {
                intake.markBallIn();
                boolean nowFull = intake.isFull();
                endRun(String.format(Locale.US, "ball in (beam cleared after %d ticks), %d inside",
                        beamClearTicks - runStartTicks, intake.getArtifactCount()));
                if (nowFull && PACK_AFTER_4) startRun(Run.PACK, now);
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
