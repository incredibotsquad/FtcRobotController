package org.firstinspires.ftc.teamcode.commands;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeBarSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchGateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LaunchSubsystem;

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
    public static double STEADY_TOLERANCE_RPM = 50;
    public static long STEADY_MS = 150;
    public static long MAX_STEADY_WAIT_MS = 1000;

    /** Keep the gate open this long after the count reads 0 (and the entry is clear), so the last one clears the flywheel. */
    public static long CLEAR_MS = 500;
    /**
     * Plain feed (kick off): the transfer waits this long after the gate is commanded open, so the first
     * ball doesn't push into a gate still swinging (seen on video 2026-12-06). 0 = feed at once.
     */
    public static long GATE_TRAVEL_MS = 150;
    /** Hard cap on how long the gate stays open. */
    public static long MAX_FIRE_MS = 1500;

    /**
     * Debug: logs the flywheel RPM, count and transfer sensors every loop of each launch (tag LaunchTrace,
     * a few lines at the end of the launch). Off: it formats a string every loop.
     */
    public static boolean LOG_RPM_TRACE = false;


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
        reversing = false;
        reverseFirst = kickActive && REVERSE_BEFORE_GATE;
        feedLogged = false;
        gateOpenMs = 0;

        drive.requestLaunchHold();

        if (!bar.isRaised()) bar.raise(); // command the bar up; the launch doesn't wait for it

        waitStartMs = nowMs();
        // A flywheel already steady before the press counts from when it got steady (no extra STEADY_MS).
        steadySinceMs = launcher != null ? launcher.getFlywheelSteadySinceMs() : -1;
        if (reverseFirst) {
            startKick(waitStartMs, countAtStart); // reverse now, gate still closed
            enter(State.WAIT_STEADY); // gate opens after GATE_OPEN_DELAY_MS and a steady flywheel
        } else if (WAIT_FOR_STEADY_FLYWHEEL && launcher != null) {
            enter(State.WAIT_STEADY); // gate stays closed until the flywheel holds its speed
        } else {
            openGateAndFire(nowMs(), "no wait");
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
        if (!waitForFlywheel) return "no wait";
        if (steadySinceMs >= 0 && now - steadySinceMs >= STEADY_MS) return "steady";
        if (now - waitStartMs >= MAX_STEADY_WAIT_MS) {
            Log.w("LaunchBallsCommand", "Flywheel not steady after " + MAX_STEADY_WAIT_MS + " ms, firing anyway");
            return "NOT steady, gave up waiting";
        }
        return null;
    }

    /** Opens the gate and starts the feed (and the kick). */
    private void openGateAndFire(long now, String why) {
        gate.openGate();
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
        }
        Log.i("LaunchBallsCommand", "Launch: " + countAtStart + " artifact(s), "
                + (kickActive ? (reverseFirst ? "kick, reverse before gate" : "kick") : "simple feed") + speed);
        if (launcher != null) Log.i("LaunchShot", "gate open" + speed);
        if (kickActive && !reverseFirst) startKick(now, countAtStart);
        gateHold = !kickActive && GATE_TRAVEL_MS > 0;
        if (gateHold) intake.setLaunchTransferOverride(0); // let the gate swing open first
    }

    /** Both motors within STEADY_TOLERANCE_RPM of the target and not in bang-bang. */
    private boolean flywheelSteady() {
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

        if (!updateKick(now)) {
            // Still reversing: no completion checks yet, only the backstop below.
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
            rpmTrace.append(String.format(Locale.US, "%s%d:%.0f/%.0f/%d", rpmTrace.length() > 0 ? " " : "", now - gateOpenMs,
                    launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM(), intake.getArtifactCount()));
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
