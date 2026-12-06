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
 * Count (getArtifactCount) is read off the sensors, not counted from events:
 *   occupied slot sensors + 1 if a ball waits in the GAP just above the entry beam.
 * The gap has no sensor. A ball is put there by an intake run (SmartIntakeCommand calls markBallInGap()
 * when the entry beam clears), and the flag clears once the transfer has fed forward GAP_CLEAR_TICKS
 * (that ball is then at sensor 1, where it is seen). When the transfer reverses (operator BACK), the
 * flag is kept (assumed a ball in the gap) if one was in the gap or at sensor 1 before reversing and the
 * entry beam didn't see a ball go out; one too many errs toward stopping the intake early (never 5, G407).
 *
 * New balls: each time the entry beam goes clear -> blocked (after being clear ENTRY_REARM_MS, so a
 * POLLEN's holes can't count one ball twice) is one new entry; SmartIntakeCommand takes them with
 * takeNewEntry() and runs the transfer for each (see its fill rule).
 *
 * The transfer motor has its encoder connected (fill runs and the gap use its position) and brakes at 0.
 * The intake motor (not the transfer) has a StallGuard (off by default, STALL_DETECTION_ENABLED): a stall
 * while commanded forward and not launching reverses it UNJAM_REVERSE_MS, up to UNJAM_MAX_TRIES per
 * UNJAM_WINDOW_MS, then pauses UNJAM_GIVE_UP_MS. Logged with tag IntakeStall. Count changes are logged
 * with tag IntakeCount.
 */
@Configurable
public class IntakeSubsystem extends SubsystemBase {

    public static int MAX_ARTIFACTS = 4;

    // ---------------------------------------------------------------- slot sensors (1 = bottom ... 4 = top)
    /** Clear-background distance per sensor (mm), transfer empty. From PollenTransferTest, 2026-12-02. */
    public static double[] BALL_SENSOR_BASELINE_MM = {99, 98, 113, 94};
    /** Occupied at this depth (mm closer than the baseline). Sensor 2 read balls shallower on the bench. */
    public static double[] BALL_PRESENT_DEPTH_MM = {15, 10, 15, 15};
    /** Free again below this depth (hysteresis). */
    public static double[] BALL_CLEAR_DEPTH_MM = {8, 5, 8, 8};

    // ---------------------------------------------------------------- entry beam
    /** true = the beam break reads HIGH when blocked (checked on the bench 2026-12-02). */
    public static boolean ENTRY_BLOCKED_READS_HIGH = true;
    /** The beam must hold a new state this long (filters flicker). */
    public static long ENTRY_DEBOUNCE_MS = 15;
    /** A new entry only counts after the beam has been clear this long (one holed ball = one entry). */
    public static long ENTRY_REARM_MS = 200;

    // ---------------------------------------------------------------- gap above the entry beam
    /** Forward transfer travel (encoder ticks) that moves the gap ball up to sensor 1 (~1 slot = 85-100). */
    public static int GAP_CLEAR_TICKS = 100;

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

    private boolean gapBall = false;
    private int gapSetTicks;

    private boolean wasReversing = false;
    private boolean lowBallBeforeReverse = false;
    private boolean ballOutDuringReverse = false;

    private boolean launching = false;
    private boolean fillRunActive = false;
    private long fullEjectUntilMs = 0;
    /** Transfer power to use while launching instead of the default; NaN = no override. */
    private double launchTransferOverride = Double.NaN;
    /** Intake motor power to use while launching instead of off; NaN = no override (intake off). */
    private double launchIntakeOverride = Double.NaN;

    private int lastLoggedCount = -1;

    public IntakeSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;
        intakeMotor = new MotorEx(hardwareMap, "intakeMotor", Motor.GoBILDA.BARE);
        intakeMotor.setInverted(false); // 2026-12-06: motor moved to the other side in the rebuild (was true)
        intakeMotor.setRunMode(Motor.RunMode.RawPower);

        transferMotor = new MotorEx(hardwareMap, "transferMotor", Motor.GoBILDA.RPM_435);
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

    /** Balls inside: occupied slot sensors + 1 for a ball in the gap above the entry beam. */
    public int getArtifactCount() {
        int n = gapBall ? 1 : 0;
        for (boolean o : occupied) if (o) n++;
        return n;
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

    public boolean hasBallInGap() {
        return gapBall;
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

    /** SmartIntakeCommand: an intake run just moved the new ball past the beam into the gap. */
    public void markBallInGap() {
        gapBall = true;
        gapSetTicks = getTransferTicks();
    }

    /** "entry X gap - slots XX--" (X = ball). */
    public String sensorString() {
        StringBuilder sb = new StringBuilder("entry ").append(entryBlocked ? 'X' : '-')
                .append(" gap ").append(gapBall ? 'X' : '-').append(" slots ");
        for (boolean o : occupied) sb.append(o ? 'X' : '-');
        return sb.toString();
    }

    // ---------------------------------------------------------------- periodic

    @Override
    public void periodic() {
        long now = nowMs();
        readSlotSensors();
        readEntryBeam(now);
        updateGap();
        intakeGuard.update(now, STALL_DETECTION_ENABLED && !launching);

        int count = getArtifactCount();
        if (count != lastLoggedCount) {
            Log.i(TAG, String.format(Locale.US, "%d -> %d | %s, intake %.1f, transfer %.1f%s", Math.max(lastLoggedCount, 0), count,
                    sensorString(), intakeMotor.get(), transferMotor.get(), launching ? ", launching" : ""));
            if (count > MAX_ARTIFACTS) Log.w(TAG, "MORE THAN " + MAX_ARTIFACTS + " BALLS READ: " + sensorString());
            lastLoggedCount = count;
        }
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
            if (!occupied[i] && depth >= at(BALL_PRESENT_DEPTH_MM, i, 15)) occupied[i] = true;
            else if (occupied[i] && depth < at(BALL_CLEAR_DEPTH_MM, i, 8)) occupied[i] = false;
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
            if (entryBlocked) {
                entryBlockedSinceMs = now;
                boolean rearmed = !anyEntrySeen || entryClearSinceMs < 0 || now - entryClearSinceMs >= ENTRY_REARM_MS;
                if (rearmed && !reversing && !launching) {
                    newEntries++;
                    anyEntrySeen = true;
                }
                entryClearSinceMs = -1;
            } else {
                entryClearSinceMs = now;
                if (reversing) ballOutDuringReverse = true; // a ball went out past the beam
            }
        }
    }

    private void updateGap() {
        double transfer = transferMotor.get();
        boolean reversing = transfer < 0;
        if (reversing && !wasReversing) {
            lowBallBeforeReverse = gapBall || occupied[0];
            ballOutDuringReverse = false;
        } else if (!reversing && wasReversing) {
            boolean was = gapBall;
            gapBall = lowBallBeforeReverse && !ballOutDuringReverse;
            gapSetTicks = getTransferTicks();
            if (gapBall != was) Log.i(TAG, "after reverse: ball in the gap assumed " + (gapBall ? "YES" : "no"));
        }
        wasReversing = reversing;
        // Fed forward about a slot since the gap ball was put there: it is at sensor 1 now (seen there).
        if (gapBall && !reversing && getTransferTicks() - gapSetTicks >= GAP_CLEAR_TICKS) gapBall = false;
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
