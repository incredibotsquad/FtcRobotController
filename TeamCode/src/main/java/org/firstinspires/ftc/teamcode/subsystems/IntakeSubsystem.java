package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Log;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.common.DebugTelemetry;

import java.util.Locale;

/**
 * Intake motor + transfer motor, the entry beam break and the 4 slot sensors of the POLLEN-only transfer
 * (rebuilt 2026-12; the old laser / beam-break counting is gone).
 *
 * Sensors (device names must match the Robot Controller configuration):
 *   intakeBeamBreak   digital beam break at the transfer entry (ENTRY_BLOCKED_READS_HIGH sets the polarity).
 *   ballSensor1..4    goBILDA laser sensors in analog mode, 1 = bottom ... 4 = top, one per ball position.
 *                     A slot is occupied when the reading is BALL_PRESENT_DEPTH_MM[i] closer than its clear
 *                     background BALL_SENSOR_BASELINE_MM[i], and free again below BALL_CLEAR_DEPTH_MM[i].
 *                     The baselines are fixed (measured with PollenTransferTest, transfer empty): at INIT in
 *                     auto the preloads sit in front of the sensors, so they can't be measured then.
 *
 * Count (getArtifactCount), event-based since the first robot run (2026-12-06; reading it off the sensors
 * overcounted: a ball can cover two sensors, and the sensors are closer together than a ball):
 *   +1 per completed intake run (SmartIntakeCommand calls markBallIn() when the entry beam clears);
 *   -1 per ball going out past the entry beam while the transfer reverses (operator BACK);
 *   0 when a launch ends with every slot sensor and the beam clear (launchEnded(true));
 *   after a launch that times out with balls still seen, at least 1 (launchEnded(false)).
 * The sensors keep it honest: never 0 while a slot sensor sees a ball (at rest). (No "sensor 4 + entry
 * blocked = full" rule: 3 balls can reach sensor 4, since one ball can cover two sensors.)
 *
 * New balls: each time the entry beam goes clear -> blocked (after being clear ENTRY_REARM_MS, so a
 * POLLEN's holes can't count one ball twice) is one new entry; SmartIntakeCommand takes them with
 * takeNewEntry() and runs the transfer for each (see its fill rule).
 *
 * The transfer motor has its encoder connected (fill runs use its position) and brakes at 0.
 * The intake motor (not the transfer) has a StallGuard (off by default, STALL_DETECTION_ENABLED): a stall
 * while commanded forward and not launching reverses it UNJAM_REVERSE_MS, up to UNJAM_MAX_TRIES per
 * UNJAM_WINDOW_MS, then pauses UNJAM_GIVE_UP_MS. Logged with tag IntakeStall. Count changes are logged
 * with tag IntakeCount.
 */
@Configurable
public class IntakeSubsystem extends SubsystemBase {

    public static int MAX_ARTIFACTS = 4;

    // ---------------------------------------------------------------- slot sensors (1 = bottom ... 4 = top)
    /**
     * Clear-background distance per sensor (mm), transfer empty. Re-measured with PollenTransferTest on
     * 2026-12-11 after the belt fix (was {99, 98, 113, 94} from 2026-12-02; sensor 3 cleared right at its old
     * threshold).
     */
    public static double[] BALL_SENSOR_BASELINE_MM = {96, 103, 106, 97};
    /**
     * Occupied at this depth (mm closer than the baseline). Sensor 2 was 10 with the old 98 baseline; with 103 it
     * is 15, so its ball threshold stays at 88 mm (103 - 10 = 93 would sit right at its empty readings).
     */
    public static double[] BALL_PRESENT_DEPTH_MM = {15, 15, 15, 15};
    /** Free again below this depth (hysteresis). Sensor 2 was 5 (with the old baseline). */
    public static double[] BALL_CLEAR_DEPTH_MM = {8, 8, 8, 8};

    /** Log every slot sensor ball/clear change with its reading (tag IntakeSlot), for the count debugging. */
    public static boolean LOG_SLOT_CHANGES = true;
    /** At rest with the count at 0, a slot sensor must see a ball this long before the count goes to 1. */
    public static long SENSOR_FLOOR_MS = 300;
    /**
     * Settled recount (2026-12-08): after a launch that timed out, and after the operator's reverse
     * (BACK), the count is checked again once the transfer has been stopped RECOUNT_SETTLE_MS:
     *  - every slot sensor and the entry beam clear: 0;
     *  - launch timeout: max(1, min(count, slot sensors seeing a ball));
     *  - reverse: never below the balls the sensors must be seeing (one ball covers at most 2 sensors).
     * false = the old behavior (one reading when the launch times out, nothing after a reverse).
     */
    public static boolean SETTLED_RECOUNT_ENABLED = true;
    public static long RECOUNT_SETTLE_MS = 300;
    /** Operator BACK held this long: the count is reset to 0 (ReverseIntakeCommand). 0 = off. */
    public static long BACK_HOLD_RESET_MS = 2000;
    /**
     * All 4 slot sensors seeing a ball at rest for this long means 4 inside: the count goes to 4 (so the
     * intake stops). Touching balls fed together go through the entry beam as one, so the event count can
     * come up short; every at-rest XXXX on 2026-12-06 was 4 real balls (3 balls rest as X-XX / -XXX). 0 = off.
     */
    public static long ALL_SLOTS_FULL_MS = 300;

    // ---------------------------------------------------------------- entry beam
    /** true = the beam break reads HIGH when blocked (checked on the bench 2026-12-02). */
    public static boolean ENTRY_BLOCKED_READS_HIGH = true;
    /** The beam must hold a new state this long (filters flicker). */
    public static long ENTRY_DEBOUNCE_MS = 15;
    /** A new entry only counts after the beam has been clear this long (one holed ball = one entry). */
    public static long ENTRY_REARM_MS = 200;
    /**
     * ...or a re-block counts as a new ball once the transfer has moved this far since the last counted
     * entry (2026-12-06): with the intake running, balls arrive closer than ENTRY_REARM_MS and the 4th went
     * in uncounted, while a hole flicker happens within a few ticks. Every entry-beam change is logged
     * (tag IntakeEntry) to tune this from data.
     */
    public static int ENTRY_MIN_SPACING_TICKS = 60;


    // ---------------------------------------------------------------- full
    /** A 5th ball at the entry with 4 inside: reverse the intake motor this long to push it out. 0 = off. */
    public static long FULL_EJECT_MS = 500;
    public static double FULL_EJECT_POWER = 1.0;

    // ---------------------------------------------------------------- intake motor stall guard
    public enum StallSignal { CURRENT, VELOCITY, BOTH }

    public static boolean STALL_DETECTION_ENABLED = false;
    /** CURRENT works on any wiring; VELOCITY / BOTH need the intake motor's encoder cable. */
    public static StallSignal STALL_SIGNAL = StallSignal.CURRENT;
    /** Stalled at or above this FILTERED draw. */
    public static double STALL_CURRENT_A = 7.5;
    /** Time constant of the current low-pass filter. 0 = raw readings. */
    public static long STALL_CURRENT_FILTER_MS = 150;
    /** How often to read current (each read is a separate hub call, not bulk-cached). */
    public static long CURRENT_READ_INTERVAL_MS = 40;
    /** VELOCITY / BOTH: stalled at or below this encoder speed (ticks/s). */
    public static double STALL_MAX_VELOCITY_TPS = 250;
    /** Only watch a motor commanded at least this much forward. */
    public static double STALL_MIN_POWER = 0.5;
    /** Ignore this long after a motor starts. */
    public static long STALL_STARTUP_MS = 300;
    /** Stall condition must hold this long, without a break. */
    public static long STALL_TIME_MS = 500;
    public static double UNJAM_REVERSE_POWER = 0.8;
    public static long UNJAM_REVERSE_MS = 250;
    public static int UNJAM_MAX_TRIES = 3;
    public static long UNJAM_WINDOW_MS = 4000;
    public static long UNJAM_GIVE_UP_MS = 1500;

    // ---------------------------------------------------------------- count light
    public static double ZERO_BALL_COLOR = 0;
    public static double ONE_BALL_COLOR = 0.29;    // RED
    public static double TWO_BALL_COLOR = 0.388;   // YELLOW
    public static double THREE_BALL_COLOR = 0.622; // BLUE
    public static double FOUR_BALL_COLOR = 0.5;    // GREEN

    private static final String TAG = "IntakeCount";

    private final MotorEx intakeMotor;
    private final MotorEx transferMotor;
    private final SimpleServo artifactCountLight;
    private final AnalogInput[] ballSensor = new AnalogInput[4];
    private final DigitalChannel entryBeam;
    private final TelemetryManager telemetry;
    private final StallGuard intakeGuard;

    private final boolean[] occupied = new boolean[4];
    private final double[] mm = new double[4];

    private boolean entryRaw, entryBlocked;
    private long entryRawSinceMs;
    private long entryClearSinceMs = -1;
    private long entryBlockedSinceMs = 0;
    private int newEntries;
    private boolean anyEntrySeen = false;
    private int lastEntryTicks = 0;
    private int beamChangeTicks = 0;

    private int artifactCount = 0;
    private long floorSeenSinceMs = -1;
    private long allSlotsSinceMs = -1;
    private enum Recount { NONE, LAUNCH_TIMEOUT, REVERSE }
    private Recount pendingRecount = Recount.NONE;
    private long atRestSinceMs = -1;
    private boolean wasOperatorReversing = false;
    /** BACK was held long enough to reset the count: skip the recount after this reverse. */
    private boolean resetThisReverse = false;

    private boolean launching = false;
    private boolean fillRunActive = false;
    private long fullEjectUntilMs = 0;
    /** Transfer power to use while launching instead of the default; NaN = no override. */
    private double launchTransferOverride = Double.NaN;
    /** Intake motor power to use while launching instead of off; NaN = no override (intake off). */
    private double launchIntakeOverride = Double.NaN;


    public IntakeSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;
        intakeMotor = new MotorEx(hardwareMap, "intakeMotor", Motor.GoBILDA.RPM_1150); // goBILDA 1150 RPM since the 2026-12 rebuild (was BARE)
        intakeMotor.setInverted(false); // 2026-12-06: motor moved to the other side in the rebuild (was true)
        intakeMotor.setRunMode(Motor.RunMode.RawPower);

        transferMotor = new MotorEx(hardwareMap, "transferMotor", Motor.GoBILDA.RPM_1150); // goBILDA 1150 RPM (145.1 CPR) since the 2026-12 rebuild (was RPM_435)
        transferMotor.setInverted(true);
        transferMotor.setRunMode(Motor.RunMode.RawPower);
        transferMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE); // crisp stops between fill runs
        transferMotor.resetEncoder();

        for (int i = 0; i < 4; i++) ballSensor[i] = hardwareMap.get(AnalogInput.class, "ballSensor" + (i + 1));
        entryBeam = hardwareMap.get(DigitalChannel.class, "intakeBeamBreak");
        entryBeam.setMode(DigitalChannel.Mode.INPUT);
        entryRaw = readEntryRaw();
        entryBlocked = entryRaw;
        entryRawSinceMs = nowMs();
        if (!entryBlocked) entryClearSinceMs = entryRawSinceMs;

        artifactCountLight = new SimpleServo(hardwareMap, "artifactCountLight", 0, 270);
        intakeGuard = new StallGuard("intake", intakeMotor);
    }

    // ---------------------------------------------------------------- motor control

    /** Stops intake and transfer. */
    public void stopIntakeAndTransfer() {
        intakeGuard.request(0);
        transferMotor.set(0);
    }

    /** Operator BACK held BACK_HOLD_RESET_MS: count to 0, no recount after this reverse. */
    public void resetCountByOperator() {
        setCount(0, "operator held BACK " + BACK_HOLD_RESET_MS + " ms: count reset");
        pendingRecount = Recount.NONE;
        resetThisReverse = true;
    }

    /** Runs intake and transfer in reverse to eject artifacts (operator BACK). */
    public void reverseIntakeAndTransfer() {
        intakeGuard.request(-1);
        transferMotor.set(-1);
    }

    public void setIntakeMotorPower(double power) {
        intakeGuard.request(power);
    }

    public void setTransferMotorPower(double power) {
        transferMotor.set(power);
    }

    public void stopIntakeMotorOnly() {
        intakeGuard.request(0);
    }

    public void stopTransferMotorOnly() {
        transferMotor.set(0);
    }

    /** Last power written to the intake motor (after the stall guard). For logging. */
    public double getIntakeMotorPower() {
        return intakeMotor.get();
    }

    /** Last power written to the transfer motor. For logging. */
    public double getTransferMotorPower() {
        return transferMotor.get();
    }

    /** Transfer encoder position (ticks, positive = fed up). */
    public int getTransferTicks() {
        return transferMotor.getCurrentPosition();
    }

    /** Transfer encoder speed (ticks/s). */
    public double getTransferVelocity() {
        return transferMotor.getVelocity();
    }

    /** True while the intake stall guard is reversing or paused. */
    public boolean isUnjamming() {
        return intakeGuard.isOverriding();
    }

    /** SmartIntakeCommand: true while feeding the launcher (the stall guard stays out of the way). */
    public void setLaunching(boolean launching) {
        this.launching = launching;
        if (launching) fullEjectUntilMs = 0;
    }

    /** SmartIntakeCommand: a fill run (entry or pack) is moving the transfer. */
    public void setFillRunActive(boolean active) {
        fillRunActive = active;
    }

    /** A 5th ball at the entry with 4 inside: reverse the intake motor FULL_EJECT_MS (or just stop it). */
    public void startFullEject() {
        if (FULL_EJECT_MS <= 0) {
            stopIntakeMotorOnly();
            return;
        }
        fullEjectUntilMs = nowMs() + FULL_EJECT_MS;
        intakeGuard.request(-Math.abs(FULL_EJECT_POWER));
        Log.i(TAG, "full: 5th ball at the entry, intake reversing " + FULL_EJECT_MS + " ms | " + sensorString());
    }

    public boolean isFullEjecting() {
        return nowMs() < fullEjectUntilMs;
    }

    /** Lets a launch command take over the transfer power while launching (e.g. the kick's reverse). */
    public void setLaunchTransferOverride(double power) {
        launchTransferOverride = power;
    }

    public void clearLaunchTransferOverride() {
        launchTransferOverride = Double.NaN;
    }

    public boolean hasLaunchTransferOverride() {
        return !Double.isNaN(launchTransferOverride);
    }

    public double getLaunchTransferOverride() {
        return launchTransferOverride;
    }

    /** Lets a launch command run the intake motor while launching (normally off). */
    public void setLaunchIntakeOverride(double power) {
        launchIntakeOverride = power;
    }

    public void clearLaunchIntakeOverride() {
        launchIntakeOverride = Double.NaN;
    }

    public boolean hasLaunchIntakeOverride() {
        return !Double.isNaN(launchIntakeOverride);
    }

    public double getLaunchIntakeOverride() {
        return launchIntakeOverride;
    }

    // ---------------------------------------------------------------- state

    /** Balls inside (see the class comment for how it is kept). */
    public int getArtifactCount() {
        return artifactCount;
    }

    /** Slot sensors that see a ball right now (a ball between two sensors shows on both). */
    public int getOccupiedSensorCount() {
        int n = 0;
        for (boolean o : occupied) if (o) n++;
        return n;
    }

    /** Every slot sensor and the entry beam clear: nothing seen in the transfer. */
    public boolean isTransferClear() {
        return getOccupiedSensorCount() == 0 && !entryBlocked;
    }

    /** LaunchBallsCommand: the launch ended; {@code empty} = everything clear (count 0), else at least 1 left. */
    public void launchEnded(boolean empty) {
        if (empty) setCount(0, "launch ended, transfer clear");
        else {
            setCount(Math.max(1, Math.min(artifactCount, getOccupiedSensorCount())), "launch timed out, balls still seen");
            if (SETTLED_RECOUNT_ENABLED) pendingRecount = Recount.LAUNCH_TIMEOUT; // check again once settled
        }
    }

    public boolean isFull() {
        return getArtifactCount() >= MAX_ARTIFACTS;
    }

    /** Full and no fill run moving any more (the PACK run after the 4th ball is done). */
    public boolean isFullAndDoneIntaking() {
        return isFull() && !fillRunActive;
    }

    /** Slot sensor {@code i} (0 = sensor 1 ... 3 = sensor 4) sees a ball. */
    public boolean isSlotOccupied(int i) {
        return occupied[i];
    }

    public boolean isEntryBlocked() {
        return entryBlocked;
    }

    /** How long the entry beam has been blocked (debounced), 0 if clear. */
    public long getEntryBlockedMs() {
        return entryBlocked ? nowMs() - entryBlockedSinceMs : 0;
    }


    /** Takes one new-entry event (a new ball arrived at the entry beam). */
    public boolean takeNewEntry() {
        if (newEntries <= 0) return false;
        newEntries--;
        return true;
    }

    public void clearNewEntries() {
        newEntries = 0;
    }

    /** SmartIntakeCommand: an intake run just moved a new ball past the entry beam. */
    public void markBallIn() {
        markBallsIn(1, "ball in (intake run, beam cleared)");
    }

    /** Counts {@code n} balls in from one intake run (capped at MAX_ARTIFACTS). */
    public void markBallsIn(int n, String why) {
        setCount(Math.min(MAX_ARTIFACTS, artifactCount + n), why);
    }

    private void setCount(int n, String why) {
        n = Math.max(0, n);
        if (n == artifactCount) return;
        Log.i(TAG, String.format(Locale.US, "%d -> %d: %s | %s, intake %.1f, transfer %.1f%s", artifactCount, n, why,
                sensorString(), intakeMotor.get(), transferMotor.get(), launching ? ", launching" : ""));
        if (n > MAX_ARTIFACTS) Log.w(TAG, "MORE THAN " + MAX_ARTIFACTS + " COUNTED");
        artifactCount = n;
    }

    /** "entry X slots XX--" (X = ball). */
    public String sensorString() {
        StringBuilder sb = new StringBuilder("entry ").append(entryBlocked ? 'X' : '-').append(" slots ");
        for (boolean o : occupied) sb.append(o ? 'X' : '-');
        return sb.toString();
    }

    /** See SETTLED_RECOUNT_ENABLED. */
    private void updateSettledRecount(long now, boolean atRest) {
        boolean operatorReversing = transferMotor.get() < 0 && !launching;
        if (wasOperatorReversing && !operatorReversing) {
            if (SETTLED_RECOUNT_ENABLED && !resetThisReverse) pendingRecount = Recount.REVERSE;
            resetThisReverse = false;
        }
        wasOperatorReversing = operatorReversing;

        // A new ball came in before the timeout recount: the count is event-based again (the new ball may
        // wait unseen in the gap, so min(count, sensors) would drop it).
        if (fillRunActive && pendingRecount == Recount.LAUNCH_TIMEOUT) pendingRecount = Recount.NONE;
        if (!atRest) { atRestSinceMs = -1; return; }
        if (atRestSinceMs < 0) atRestSinceMs = now;
        if (pendingRecount == Recount.NONE || now - atRestSinceMs < RECOUNT_SETTLE_MS) return;

        Recount why = pendingRecount;
        pendingRecount = Recount.NONE;
        int occ = getOccupiedSensorCount();
        String what = why == Recount.REVERSE ? "after reverse" : "after launch timeout";
        if (isTransferClear()) {
            setCount(0, "settled recount " + what + ": transfer clear");
        } else if (why == Recount.LAUNCH_TIMEOUT) {
            setCount(Math.max(1, Math.min(artifactCount, occ)), "settled recount " + what + ": " + occ + " slot sensor(s) see a ball");
        } else {
            int seen = (occ + 1) / 2; // one ball covers at most 2 sensors
            setCount(Math.min(MAX_ARTIFACTS, Math.max(artifactCount, seen)), "settled recount " + what + ": " + occ + " slot sensor(s) see a ball");
        }
        Log.i(TAG, String.format(Locale.US, "settled recount %s: %d inside | %s", what, artifactCount, sensorString()));
    }

    // ---------------------------------------------------------------- periodic

    @Override
    public void periodic() {
        long now = nowMs();
        readSlotSensors();
        readEntryBeam(now);
        intakeGuard.update(now, STALL_DETECTION_ENABLED && !launching);

        // Sensor checks, only at rest (balls moving can show on extra sensors).
        boolean atRest = !launching && !fillRunActive && transferMotor.get() == 0;
        updateSettledRecount(now, atRest);
        // Never 0 while a slot sensor sees a ball, but only once it has seen it SENSOR_FLOOR_MS without a break
        // (a gate moving through a sensor's view or a jolt gives a one-reading blip; 2026-12-06).
        if (atRest && artifactCount == 0 && getOccupiedSensorCount() > 0) {
            if (floorSeenSinceMs < 0) floorSeenSinceMs = now;
            if (now - floorSeenSinceMs >= SENSOR_FLOOR_MS) {
                setCount(1, String.format(Locale.US, "a slot sensor has seen a ball for %d ms (%s, mm %.0f / %.0f / %.0f / %.0f)",
                        now - floorSeenSinceMs, sensorString(), mm[0], mm[1], mm[2], mm[3]));
            }
        } else {
            if (floorSeenSinceMs >= 0 && artifactCount == 0 && atRest) {
                Log.i(TAG, String.format(Locale.US, "slot sensor blip ignored: seen %d ms only (< %d ms)",
                        now - floorSeenSinceMs, SENSOR_FLOOR_MS));
            }
            floorSeenSinceMs = -1;
        }

        if (ALL_SLOTS_FULL_MS > 0 && atRest && artifactCount < MAX_ARTIFACTS && getOccupiedSensorCount() == 4) {
            if (allSlotsSinceMs < 0) allSlotsSinceMs = now;
            if (now - allSlotsSinceMs >= ALL_SLOTS_FULL_MS) {
                setCount(MAX_ARTIFACTS, String.format(Locale.US, "all 4 slot sensors have seen a ball for %d ms (mm %.0f / %.0f / %.0f / %.0f)",
                        now - allSlotsSinceMs, mm[0], mm[1], mm[2], mm[3]));
            }
        } else {
            allSlotsSinceMs = -1;
        }

        int count = artifactCount;
        updateStatusLight(Math.min(count, MAX_ARTIFACTS));

        if (DebugTelemetry.ENABLED) {
            telemetry.addData("Artifact Count: ", count);
            telemetry.addData("Transfer sensors: ", sensorString());
            telemetry.addData("Ball sensors (mm): ", String.format(Locale.US, "%.0f / %.0f / %.0f / %.0f", mm[0], mm[1], mm[2], mm[3]));
            telemetry.addData("Transfer power / ticks: ", String.format(Locale.US, "%.2f / %d", transferMotor.get(), getTransferTicks()));
            telemetry.addData("Intake stall", intakeGuard.status());
        }
    }

    private void readSlotSensors() {
        for (int i = 0; i < 4; i++) {
            mm[i] = ballSensor[i].getVoltage() / 3.3 * 1000.0; // goBILDA laser, analog: 0-3.3 V = 0-1000 mm
            double depth = at(BALL_SENSOR_BASELINE_MM, i, 100) - mm[i];
            boolean was = occupied[i];
            if (!occupied[i] && depth >= at(BALL_PRESENT_DEPTH_MM, i, 15)) occupied[i] = true;
            else if (occupied[i] && depth < at(BALL_CLEAR_DEPTH_MM, i, 8)) occupied[i] = false;
            if (LOG_SLOT_CHANGES && occupied[i] != was) {
                Log.i("IntakeSlot", String.format(Locale.US, "ballSensor%d %s: %.0f mm (depth %.0f) | transfer %.2f, %s", i + 1,
                        occupied[i] ? "BALL" : "clear", mm[i], depth, transferMotor.get(), launching ? "launching" : "not launching"));
            }
        }
    }

    private void readEntryBeam(long now) {
        boolean raw = readEntryRaw();
        if (raw != entryRaw) {
            entryRaw = raw;
            entryRawSinceMs = now;
        }
        boolean reversing = transferMotor.get() < 0;
        if (entryRaw != entryBlocked && now - entryRawSinceMs >= ENTRY_DEBOUNCE_MS) {
            entryBlocked = entryRaw;
            int ticks = getTransferTicks();
            if (entryBlocked) {
                long clearMs = entryClearSinceMs < 0 ? -1 : now - entryClearSinceMs;
                int spacing = Math.abs(ticks - lastEntryTicks);
                boolean byTime = clearMs < 0 || clearMs >= ENTRY_REARM_MS;
                boolean byTravel = spacing >= ENTRY_MIN_SPACING_TICKS;
                boolean counted = (!anyEntrySeen || byTime || byTravel) && !reversing && !launching;
                if (counted) {
                    newEntries++;
                    anyEntrySeen = true;
                    lastEntryTicks = ticks;
                }
                entryBlockedSinceMs = now;
                Log.i("IntakeEntry", String.format(Locale.US, "BLOCKED after %s clear, transfer %d (%d since the last ball, %d since the last change): %s",
                        clearMs < 0 ? "-" : clearMs + " ms", ticks, spacing, ticks - beamChangeTicks,
                        counted ? "NEW BALL" + (byTime ? "" : " (by travel)") : reversing ? "ignored (reversing)" : launching ? "ignored (launching)"
                                : "ignored (same ball: clear < " + ENTRY_REARM_MS + " ms and < " + ENTRY_MIN_SPACING_TICKS + " ticks)"));
                entryClearSinceMs = -1;
            } else {
                Log.i("IntakeEntry", String.format(Locale.US, "clear after %d ms blocked, transfer %d (%d ticks while blocked)",
                        now - entryBlockedSinceMs, ticks, ticks - beamChangeTicks));
                entryClearSinceMs = now;
                if (reversing && artifactCount > 0) setCount(artifactCount - 1, "ball out past the entry beam (reversing)");
            }
            beamChangeTicks = ticks;
        }
    }

    private boolean readEntryRaw() {
        return entryBeam.getState() == ENTRY_BLOCKED_READS_HIGH;
    }

    private static double at(double[] a, int i, double dflt) {
        return i < a.length ? a[i] : dflt;
    }

    public void updateStatusLight(int artifactCount) {
        double color;
        switch (artifactCount) {
            case 1: color = ONE_BALL_COLOR; break;
            case 2: color = TWO_BALL_COLOR; break;
            case 3: color = THREE_BALL_COLOR; break;
            case 4: color = FOUR_BALL_COLOR; break;
            default: color = ZERO_BALL_COLOR; break;
        }
        artifactCountLight.setPosition(color);
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    // ---------------------------------------------------------------- intake motor stall guard

    /** Watches the intake motor for a stall and runs the reverse-and-retry unjam. */
    private static final class StallGuard {
        private final String name;
        private final MotorEx motor;

        /** Last power a command asked for; reapplied after an unjam. */
        private double requested = 0;
        private long forwardSinceMs = -1;
        private long stalledSinceMs = -1;
        private long unjamUntilMs = 0;
        private long giveUpUntilMs = 0;
        private int tries = 0;
        private long firstTryMs = 0;
        /** Filtered current (NaN until the first reading after the motor starts) and the last raw reading. */
        private double currentA = Double.NaN;
        private double rawCurrentA = Double.NaN;
        private long currentReadAtMs = 0;

        StallGuard(String name, MotorEx motor) {
            this.name = name;
            this.motor = motor;
        }

        /** A command's power request. Stop/reverse requests win over an unjam; forward ones wait for it. */
        void request(double power) {
            requested = power;
            if (power <= 0 && isOverriding()) {
                unjamUntilMs = 0;
                giveUpUntilMs = 0;
            }
            if (!isOverriding()) motor.set(power);
        }

        boolean isOverriding() {
            long now = nowMs();
            return now < unjamUntilMs || now < giveUpUntilMs;
        }

        void update(long now, boolean watch) {
            // Not watched (launching / detection off): drop any unjam so the launch gets its motors.
            if (!watch && isOverriding()) {
                unjamUntilMs = 0;
                giveUpUntilMs = 0;
                tries = 0;
                motor.set(requested);
                Log.i("IntakeStall", name + ": unjam cancelled (launching or detection off)");
            }
            // Finish an unjam / give-up period: back to what the command asked for.
            if (unjamUntilMs != 0 && now >= unjamUntilMs) {
                unjamUntilMs = 0;
                forwardSinceMs = now; // startup grace again
                stalledSinceMs = -1;
                motor.set(requested);
                Log.i("IntakeStall", name + ": unjam reverse done, back to " + requested);
            }
            if (giveUpUntilMs != 0 && now >= giveUpUntilMs) {
                giveUpUntilMs = 0;
                tries = 0;
                forwardSinceMs = now;
                stalledSinceMs = -1;
                motor.set(requested);
                Log.i("IntakeStall", name + ": give-up pause over, trying again");
            }
            if (isOverriding()) return;

            if (!watch || requested < STALL_MIN_POWER) {
                forwardSinceMs = -1;
                stalledSinceMs = -1;
                currentA = Double.NaN;
                return;
            }
            if (forwardSinceMs < 0) forwardSinceMs = now;
            if (now - forwardSinceMs < STALL_STARTUP_MS) {
                currentA = Double.NaN; // don't let the startup spike seed the filter
                return;
            }

            if (!isStalled(now)) {
                stalledSinceMs = -1;
                return;
            }
            if (stalledSinceMs < 0) stalledSinceMs = now;
            if (now - stalledSinceMs < STALL_TIME_MS) return;

            // Stalled: reverse briefly, or give up for a while after too many tries.
            stalledSinceMs = -1;
            if (tries == 0 || now - firstTryMs > UNJAM_WINDOW_MS) {
                tries = 0;
                firstTryMs = now;
            }
            tries++;
            String signal = describeSignal();
            if (tries > UNJAM_MAX_TRIES) {
                giveUpUntilMs = now + UNJAM_GIVE_UP_MS;
                motor.set(0);
                Log.w("IntakeStall", String.format("%s: STALLED (%s) %d times in %d ms, giving up: stopped for %d ms",
                        name, signal, tries - 1, now - firstTryMs, UNJAM_GIVE_UP_MS));
            } else {
                unjamUntilMs = now + UNJAM_REVERSE_MS;
                motor.set(-Math.abs(UNJAM_REVERSE_POWER));
                Log.i("IntakeStall", String.format("%s: STALLED (%s for %d ms), unjam %d/%d: reversing %d ms at %.2f",
                        name, signal, STALL_TIME_MS, tries, UNJAM_MAX_TRIES, UNJAM_REVERSE_MS, UNJAM_REVERSE_POWER));
            }
        }

        private boolean isStalled(long now) {
            switch (STALL_SIGNAL) {
                case VELOCITY: return slow();
                case BOTH: return highCurrent(now) && slow();
                default: return highCurrent(now);
            }
        }

        private boolean slow() {
            return Math.abs(motor.getVelocity()) <= STALL_MAX_VELOCITY_TPS;
        }

        /** Reads current every CURRENT_READ_INTERVAL_MS and low-passes it (STALL_CURRENT_FILTER_MS). */
        private boolean highCurrent(long now) {
            if (Double.isNaN(currentA) || now - currentReadAtMs >= CURRENT_READ_INTERVAL_MS) {
                rawCurrentA = motor.motorEx.getCurrent(CurrentUnit.AMPS);
                if (Double.isNaN(currentA) || STALL_CURRENT_FILTER_MS <= 0) {
                    currentA = rawCurrentA;
                } else {
                    double dt = now - currentReadAtMs;
                    currentA += (rawCurrentA - currentA) * (1 - Math.exp(-dt / STALL_CURRENT_FILTER_MS));
                }
                currentReadAtMs = now;
            }
            return currentA >= STALL_CURRENT_A;
        }

        private String describeSignal() {
            String amps = Double.isNaN(currentA) ? "-" : String.format("%.1f A filtered (%.1f raw)", currentA, rawCurrentA);
            String speed = String.format("%.0f ticks/s", Math.abs(motor.getVelocity()));
            switch (STALL_SIGNAL) {
                case VELOCITY: return speed;
                case BOTH: return amps + ", " + speed;
                default: return amps;
            }
        }

        String status() {
            long now = nowMs();
            if (now < unjamUntilMs) return "UNJAMMING";
            if (now < giveUpUntilMs) return "GAVE UP";
            return "ok (" + describeSignal() + ")";
        }
    }


}
