package org.firstinspires.ftc.teamcode.opmodes.tuning;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.LaserBallCounter;

import java.util.List;
import java.util.Locale;

/**
 * Bench test for the POLLEN-only transfer (2026-12-02): fill the transfer from the bottom up, one slot
 * per ball, using the entry beam break as the trigger and the 4 ball sensors as slot sensors. Uses only
 * the transfer motor and the 5 sensors; run it with the "pollen_transfer_test" configuration
 * (res/xml/pollen_transfer_test.xml) so nothing else has to be wired. Feed POLLEN in by hand.
 *
 * Sensors:
 *   intakeBeamBreak  digital beam break at the transfer entry (BLOCKED_READS_HIGH sets the polarity).
 *   ballSensor1..4   goBILDA laser sensors in analog mode, 1 = bottom ... 4 = top. A slot is occupied
 *                    when the reading is PRESENT_DEPTH_MM closer than that sensor's clear baseline (and
 *                    free again below CLEAR_DEPTH_MM). Baselines are taken in INIT with the transfer
 *                    empty (or press X later, empty), unless BASELINE_MM_n is set (> 0).
 *
 * AUTO fill (A toggles AUTO / MANUAL; AUTO at start). TWO FILL RULES, see the FILL RULES block at
 * FILL_RULE below: BEAM_CLEAR (default) and SENSOR1. The SENSOR1 rule, as first agreed on 2026-12-02:
 *   - The entry beam only turns the transfer on: each NEW ball there (beam clear for ENTRY_REARM_MS, then
 *     blocked) queues one run.
 *   - A run stops on sensor 1: if sensor 1 is empty at the start, run until it sees a ball; if it has a
 *     ball, run until it clears (the old ball moved up) and then sees a ball again (the new one). So the
 *     stack moves up by exactly what the new ball needs to reach sensor 1, filling from the bottom up.
 *   - Each run that ends with the new ball at sensor 1 counts one ball in. At 4 it is FULL: entries
 *     don't run the transfer (a ball there is the 5th).
 *   - Run power goes up with the balls already in (STEP_POWER_BY_COUNT). If the encoder says the transfer
 *     isn't turning, power steps up (STALL_POWER_BUMP); still stuck = STALLED. Also STEP_TIMEOUT_MS.
 *   - Every sensor change logs the encoder position, so one run measures the beam -> sensor 1 distance
 *     against the sensor spacing (in encoder ticks).
 * MANUAL: RB = transfer forward (MANUAL_POWER) while held, LB = reverse while held (both work in AUTO
 * too and cancel a step). Dpad up/down: STEP_POWER +/- 0.05. X: re-take baselines (transfer empty).
 * Y: log a snapshot. B: stop.
 *
 * Everything is logged with tag PollenTransferTest: every sensor change (with the time since the step
 * started), every step (power, duration, slots before/after, peak and average transfer current).
 * Panels is a pit tool only (R704): @Disabled this before competition.
 */
@Configurable
@Disabled
@TeleOp(name = "PollenTransferTest", group = "Tests")
public class PollenTransferTest extends LinearOpMode {

    private static final String TAG = "PollenTransferTest";

    /** Fallback run power (and the dpad-adjusted value) when the table below is off. */
    public static double STEP_POWER = 0.8;
    /**
     * Run power by balls already in (index 0 = empty ... 3 = three in): more balls = more push needed.
     * 0.5 stalled with 2 in (4.6 A = stall current at half power, nothing moved, 2026-12-02).
     */
    public static boolean USE_POWER_BY_COUNT = true;

    // =====================================================================================================
    // FILL RULES: two ways to decide when a transfer run stops. Pick one with FILL_RULE (Panels; no
    // reinstall needed). Both are started the same way: each NEW ball at the entry beam starts one run.
    //
    //   BEAM_CLEAR  (default since 2026-12-02, worked best)
    //     Stop when the ENTRY BEAM CLEARS (+ BEAM_CLEAR_EXTRA_TICKS): the new ball has moved about one
    //     slot and now waits just above the beam, TOUCHING the ball above it, so the stack stays packed.
    //     Count +1 per run that cleared the beam. After the 4th ball a PACK run lifts the stack until
    //     sensor 4 sees the top ball (balls at sensors 1-4, the gap above the beam empty).
    //     Why: the entry beam is ~2 slots below sensor 1 (encoder: ~155-240 ticks beam -> sensor 1 vs
    //     ~85-100 ticks between sensors), and the transfer moves every ball the same distance.
    //
    //   SENSOR1  (the first version; code as of commit e588d1f)
    //     Sensor 1 empty: stop when it sees a ball. Sensor 1 has a ball: stop when it clears and then
    //     sees the new ball. Count +1 per run. Problem: each new ball starts ~2 slots behind the ball at
    //     sensor 1, so every run leaves a one-slot gap, the stack spreads out and the top balls run out
    //     of the top before 4 are in.
    // =====================================================================================================
    public enum FillRule { BEAM_CLEAR, SENSOR1 }
    public static FillRule FILL_RULE = FillRule.BEAM_CLEAR;
    public static int BEAM_CLEAR_EXTRA_TICKS = 10;
    /** BEAM_CLEAR: stop (ball not counted) if the beam is still blocked after this many ticks (~1.5 slots). */
    public static int MAX_ENTRY_RUN_TICKS = 140;
    public static boolean PACK_AFTER_4 = true;
    /** PACK run: stop after this many ticks even if sensor 4 hasn't seen a ball (~1.5 slots). */
    public static int MAX_PACK_TICKS = 150;
    public static double[] STEP_POWER_BY_COUNT = {0.6, 0.75, 0.9, 1.0};
    public static double MANUAL_POWER = 0.6;
    public static long STEP_TIMEOUT_MS = 1500;
    /**
     * Per sensor (1-4): a slot reads occupied this much closer than its baseline, and free again below
     * the CLEAR value (hysteresis). Sensor 2 only read balls 15-29 mm deep (others 40-85) on
     * 2026-12-02, so it is lower there: re-aim it at the middle of the ball path if it keeps missing.
     */
    public static double PRESENT_DEPTH_MM_1 = 15, PRESENT_DEPTH_MM_2 = 10, PRESENT_DEPTH_MM_3 = 15, PRESENT_DEPTH_MM_4 = 15;
    public static double CLEAR_DEPTH_MM_1 = 8, CLEAR_DEPTH_MM_2 = 5, CLEAR_DEPTH_MM_3 = 8, CLEAR_DEPTH_MM_4 = 8;
    /**
     * Stall from the encoder (needs the transfer encoder cable): slower than STALL_TPS for STALL_MS while
     * powered (after STALL_GRACE_MS) adds STALL_POWER_BUMP, up to STALL_MAX_BUMPS times; still stalled at
     * the last bump = the run stops as STALLED. With no encoder (it never counts while sensors change)
     * it switches itself off.
     */
    public static boolean ENCODER_STALL_ENABLED = true;
    public static double STALL_TPS = 50;
    public static long STALL_MS = 250;
    public static long STALL_GRACE_MS = 150;
    public static double STALL_POWER_BUMP = 0.15;
    public static int STALL_MAX_BUMPS = 2;
    /** > 0: fixed clear-background distance for that sensor (mm); 0 = measure in INIT / with X. */
    public static double BASELINE_MM_1 = 0, BASELINE_MM_2 = 0, BASELINE_MM_3 = 0, BASELINE_MM_4 = 0;
    /** Beam break polarity: true = blocked reads HIGH (as the main code's beam breaks; false read clear as blocked, 2026-12-02). */
    public static boolean BLOCKED_READS_HIGH = true;
    /** The entry beam must hold a new state this long (filters flicker). */
    public static long ENTRY_DEBOUNCE_MS = 15;
    /**
     * A new entry only counts once the beam has been clear this long since the last ball: POLLEN's
     * holes (and hand feeding) can flicker the beam while one ball passes (one ball counted twice,
     * 2026-12-02).
     */
    public static long ENTRY_REARM_MS = 200;
    /** Brake (crisp stops between steps) or float. */
    public static boolean BRAKE = true;
    /** Same direction as IntakeSubsystem (positive = feed up). */
    public static boolean TRANSFER_REVERSED = true;
    public static long CURRENT_READ_MS = 50;

    private enum Mode { AUTO, MANUAL }
    private enum Step { IDLE, STEPPING }

    private DcMotorEx transfer;
    private DigitalChannel entryBeam;
    private final AnalogInput[] slot = new AnalogInput[4];
    private final double[] baseline = new double[4];
    private final double[] mm = new double[4];
    private final boolean[] occupied = new boolean[4];

    private boolean entryBlocked, entryRaw;
    private long entryRawSinceMs;

    private Mode mode = Mode.AUTO;
    private Step step = Step.IDLE;
    private int stepFrom, stepsDone;
    private long stepStartMs, opStartMs;
    private double stepPeakA, stepSumA;
    private int stepSamples;
    private double currentA;
    private long currentReadMs;
    private String lastStep = "none yet";
    private int entriesSeen;
    /** Entries (beam clear -> blocked) not yet moved up by a step: each one queues one step. */
    private int pendingEntries;
    /** Balls counted IN: each one first seen by sensor 1 while the transfer feeds forward. */
    private int ballsInside;
    private double lastPower;
    private long lastLoopMs;
    private long stallSinceMs = -1;
    private double runPower;
    private int runBumps;
    private int runStartTicks;
    private boolean encoderSeen = false, encoderMissing = false;
    private int lastTicks;
    /** Since when the entry beam has been clear (debounced); -1 = blocked. */
    private long entryClearSinceMs = -1;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        transfer = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transfer.setDirection(TRANSFER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(BRAKE ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        entryBeam = hardwareMap.get(DigitalChannel.class, "intakeBeamBreak");
        entryBeam.setMode(DigitalChannel.Mode.INPUT);
        for (int i = 0; i < 4; i++) slot[i] = hardwareMap.get(AnalogInput.class, "ballSensor" + (i + 1));

        // INIT: measure baselines with the transfer empty (running average), nothing moves.
        double[] sum = new double[4];
        int n = 0;
        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            n++;
            for (int i = 0; i < 4; i++) sum[i] += LaserBallCounter.voltsToMm(slot[i].getVoltage());
            for (int i = 0; i < 4; i++) baseline[i] = fixedBaseline(i) > 0 ? fixedBaseline(i) : sum[i] / n;
            telemetry.addLine("PollenTransferTest: transfer EMPTY now (baselines are being measured).");
            telemetry.addLine("Config: pollen_transfer_test. Nothing moves until START.");
            for (int i = 0; i < 4; i++) {
                telemetry.addData("ballSensor" + (i + 1), String.format(Locale.US, "%.0f mm now, baseline %.0f mm%s",
                        LaserBallCounter.voltsToMm(slot[i].getVoltage()), baseline[i], fixedBaseline(i) > 0 ? " (fixed)" : ""));
            }
            telemetry.addData("intakeBeamBreak raw", entryBeam.getState() ? "HIGH" : "LOW");
            telemetry.update();
        }
        if (isStopRequested()) return;
        log(String.format(Locale.US, "start: baselines %.0f / %.0f / %.0f / %.0f mm, STEP_POWER %.2f",
                baseline[0], baseline[1], baseline[2], baseline[3], STEP_POWER));
        opStartMs = now();
        entryRaw = readEntryRaw();
        entryBlocked = entryRaw;
        entryRawSinceMs = opStartMs;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            long t = now();
            readSensors(t);
            readCurrent(t);

            if (gamepad1.aWasPressed()) {
                mode = mode == Mode.AUTO ? Mode.MANUAL : Mode.AUTO;
                stopStep(t, "mode changed to " + mode);
            }
            if (gamepad1.bWasPressed()) stopStep(t, "B pressed");
            if (gamepad1.xWasPressed()) {
                retakeBaselines();
                pendingEntries = 0;
                ballsInside = 0;
                log("reset: 0 balls inside (transfer emptied)");
            }
            if (gamepad1.yWasPressed()) log("snapshot: " + status(t));
            if (gamepad1.dpadUpWasPressed()) STEP_POWER = Math.min(1.0, STEP_POWER + 0.05);
            if (gamepad1.dpadDownWasPressed()) STEP_POWER = Math.max(0.1, STEP_POWER - 0.05);

            double power;
            if (gamepad1.right_bumper || gamepad1.left_bumper) {
                if (step == Step.STEPPING) stopStep(t, "manual override");
                power = gamepad1.right_bumper ? MANUAL_POWER : -MANUAL_POWER;
            } else {
                if (mode == Mode.AUTO) updateFill(t);
                power = step == Step.STEPPING ? runPower : 0;
            }
            transfer.setPower(power);
            int ticks = transfer.getCurrentPosition();
            if (ticks != lastTicks) encoderSeen = true;
            lastTicks = ticks;
            if (step == Step.STEPPING) {
                stepPeakA = Math.max(stepPeakA, currentA);
                stepSumA += currentA;
                stepSamples++;
                double tps = Math.abs(transfer.getVelocity());
                boolean stallCheck = ENCODER_STALL_ENABLED && !encoderMissing && t - stepStartMs >= STALL_GRACE_MS;
                if (stallCheck && tps < STALL_TPS) {
                    if (stallSinceMs < 0) stallSinceMs = t;
                    if (t - stallSinceMs >= STALL_MS) {
                        if (runBumps < STALL_MAX_BUMPS && runPower < 1.0) {
                            runBumps++;
                            runPower = Math.min(1.0, runPower + STALL_POWER_BUMP);
                            stallSinceMs = -1;
                            log(String.format(Locale.US, "  STALL (%.0f ticks/s, %.1f A) at +%d ms: power up to %.2f (bump %d/%d)",
                                    tps, currentA, t - stepStartMs, runPower, runBumps, STALL_MAX_BUMPS));
                        } else {
                            finishStep(t, topSlot(), String.format(Locale.US, "STALLED at power %.2f: %.0f ticks/s, %.1f A (something is binding)",
                                    runPower, tps, currentA));
                            transfer.setPower(0);
                            power = 0;
                        }
                    }
                } else {
                    stallSinceMs = -1;
                }
            } else {
                stallSinceMs = -1;
            }
            lastPower = power;
            lastLoopMs = t;

            showTelemetry(t, power);
        }
        transfer.setPower(0);
    }

    // ------------------------------------------------------------------ fill logic

    /** Phase of a run: first wait for sensor 1 to clear (old ball moved up), then for it to see the new ball. */
    private boolean waitForClear;
    private enum RunKind { ENTRY, PACK }
    private RunKind runKind = RunKind.ENTRY;
    /** BEAM_CLEAR: encoder position when the entry beam cleared during this run, or Integer.MIN_VALUE. */
    private int beamClearTicks = Integer.MIN_VALUE;

    private void updateFill(long t) {
        int k = topSlot();
        if (step == Step.IDLE) {
            if (pendingEntries > 0 && ballsInside >= 4) {
                log("entry with 4 balls in: no run (5th ball at the entry)");
                pendingEntries = 0;
            }
            if (pendingEntries > 0) {
                pendingEntries--;
                runKind = RunKind.ENTRY;
                beamClearTicks = Integer.MIN_VALUE;
                step = Step.STEPPING;
                stepFrom = k;
                waitForClear = occupied[0];
                stepStartMs = t;
                runPower = USE_POWER_BY_COUNT && STEP_POWER_BY_COUNT.length > 0
                        ? STEP_POWER_BY_COUNT[Math.min(ballsInside, STEP_POWER_BY_COUNT.length - 1)] : STEP_POWER;
                runBumps = 0;
                runStartTicks = transfer.getCurrentPosition();
                stepPeakA = 0;
                stepSumA = 0;
                stepSamples = 0;
                log(FILL_RULE == FillRule.BEAM_CLEAR
                        ? String.format(Locale.US, "run %d start: %d in -> run until the entry beam clears + %d ticks, power %.2f | %s | encoder %d",
                                stepsDone + 1, ballsInside, BEAM_CLEAR_EXTRA_TICKS, runPower, sensorString(), runStartTicks)
                        : String.format(Locale.US, "run %d start: %d in, sensor 1 %s -> run until sensor 1 %s, power %.2f | %s",
                                stepsDone + 1, ballsInside, waitForClear ? "has a ball" : "empty",
                                waitForClear ? "clears, then sees the new ball" : "sees the ball", runPower, sensorString())
                                + " | encoder " + runStartTicks);
            }
            return;
        }
        // STEPPING
        if (FILL_RULE == FillRule.BEAM_CLEAR) {
            updateBeamClearRun(t, k);
            return;
        }
        if (waitForClear) {
            if (!occupied[0]) {
                waitForClear = false;
                log("  sensor 1 cleared at +" + (t - stepStartMs) + " ms (old ball moved up), now waiting for the new ball");
            }
        } else if (occupied[0]) {
            ballsInside++;
            finishStep(t, k, "new ball at sensor 1, " + ballsInside + " in");
            return;
        }
        if (t - stepStartMs >= STEP_TIMEOUT_MS) {
            finishStep(t, k, "TIMEOUT (STEP_TIMEOUT_MS " + STEP_TIMEOUT_MS + ")" + (waitForClear ? ", sensor 1 never cleared" : ", no ball at sensor 1"));
        }
    }

    /** BEAM_CLEAR rule: ENTRY runs stop once the beam has cleared (+ extra ticks); PACK runs at sensor 4. */
    private void updateBeamClearRun(long t, int k) {
        int moved = transfer.getCurrentPosition() - runStartTicks;
        boolean haveEncoder = !encoderMissing;
        if (runKind == RunKind.ENTRY) {
            if (beamClearTicks == Integer.MIN_VALUE && !entryBlocked) {
                beamClearTicks = transfer.getCurrentPosition();
                log("  entry beam cleared at +" + moved + " ticks, +" + (t - stepStartMs) + " ms");
            }
            boolean done = beamClearTicks != Integer.MIN_VALUE
                    && (!haveEncoder || transfer.getCurrentPosition() - beamClearTicks >= BEAM_CLEAR_EXTRA_TICKS);
            if (done) {
                ballsInside++;
                finishStep(t, k, "beam cleared, " + ballsInside + " in" + expectedPatternCheck());
                if (ballsInside >= 4 && PACK_AFTER_4) startPackRun(t);
                return;
            }
            if (haveEncoder && beamClearTicks == Integer.MIN_VALUE && moved >= MAX_ENTRY_RUN_TICKS) {
                finishStep(t, k, "beam still blocked after " + moved + " ticks (MAX_ENTRY_RUN_TICKS): ball stuck at the entry, NOT counted");
                return;
            }
        } else { // PACK
            if (occupied[3]) {
                finishStep(t, k, "PACKED: sensor 4 sees the top ball after " + moved + " ticks" + expectedPatternCheck());
                return;
            }
            if (haveEncoder && moved >= MAX_PACK_TICKS) {
                finishStep(t, k, "PACK stopped after " + moved + " ticks (MAX_PACK_TICKS) without a ball at sensor 4" + expectedPatternCheck());
                return;
            }
        }
        if (t - stepStartMs >= STEP_TIMEOUT_MS) {
            finishStep(t, k, "TIMEOUT (STEP_TIMEOUT_MS " + STEP_TIMEOUT_MS + ")"
                    + (runKind == RunKind.ENTRY && beamClearTicks == Integer.MIN_VALUE ? ", beam never cleared: NOT counted" : ""));
        }
    }

    private void startPackRun(long t) {
        runKind = RunKind.PACK;
        step = Step.STEPPING;
        stepFrom = topSlot();
        stepStartMs = t;
        runBumps = 0;
        runStartTicks = transfer.getCurrentPosition();
        stepPeakA = 0;
        stepSumA = 0;
        stepSamples = 0;
        log(String.format(Locale.US, "run %d start: PACK (4 in) -> run until sensor 4 sees the top ball, power %.2f | %s | encoder %d",
                stepsDone + 1, runPower, sensorString(), runStartTicks));
    }

    /** BEAM_CLEAR: after n balls (packed above the beam) sensors 1..n-1 should read full; after PACK 1..4. */
    private String expectedPatternCheck() {
        int expect = runKind == RunKind.PACK ? 4 : Math.max(0, ballsInside - 1);
        int full = 0;
        for (int i = 0; i < 4; i++) if (occupied[i]) full++;
        // A ball between two sensors can show on both, so up to one extra (contiguous) sensor is fine.
        boolean ok = slotsFilled() == full && full >= expect && full <= Math.min(4, expect + 1);
        return " | sensors " + (ok ? "match" : "DON'T match") + " (expect 1-" + expect + " full, see " + sensorString() + ")";
    }

    private void finishStep(long t, int k, String why) {
        stepsDone++;
        double avg = stepSamples > 0 ? stepSumA / stepSamples : 0;
        int moved = transfer.getCurrentPosition() - runStartTicks;
        lastStep = String.format(Locale.US, "run %d: top ball sensor %d -> %d in %d ms, %s, power %.2f, moved %d ticks, current peak %.2f A avg %.2f A",
                stepsDone, stepFrom, k, t - stepStartMs, why, runPower, moved, stepPeakA, avg);
        log(lastStep + " | " + sensorString());
        step = Step.IDLE;
    }

    private void stopStep(long t, String why) {
        if (step == Step.STEPPING) {
            log("step stopped: " + why + " after " + (t - stepStartMs) + " ms | " + sensorString());
            lastStep = "stopped: " + why;
        }
        step = Step.IDLE;
    }

    /** Occupied slots counted from the bottom without a gap (sensor 1, then 2, ...). */
    private int slotsFilled() {
        int k = 0;
        while (k < 4 && occupied[k]) k++;
        return k;
    }

    /** Highest sensor (1-4) that sees a ball, 0 = none: where the top ball is. */
    private int topSlot() {
        for (int i = 3; i >= 0; i--) if (occupied[i]) return i + 1;
        return 0;
    }

    // ------------------------------------------------------------------ sensors

    private void readSensors(long t) {
        for (int i = 0; i < 4; i++) {
            mm[i] = LaserBallCounter.voltsToMm(slot[i].getVoltage());
            double depth = baseline[i] - mm[i];
            boolean was = occupied[i];
            if (!was && depth >= presentDepth(i)) occupied[i] = true;
            else if (was && depth < clearDepth(i)) occupied[i] = false;
            if (occupied[i] != was) {
                // Out the top / back out the bottom (manual RB / LB): keep the count honest.
                if (i == 3 && !occupied[i] && lastPower > 0 && step != Step.STEPPING && ballsInside > 0) {
                    ballsInside--;
                    log("ball OUT the top (sensor 4, manual feed): " + ballsInside + " in");
                } else if (i == 0 && !occupied[i] && lastPower < 0 && ballsInside > 0) {
                    ballsInside--;
                    log("ball back out the bottom (sensor 1, reversing): " + ballsInside + " in");
                }
                int tk = transfer.getCurrentPosition();
                log(String.format(Locale.US, "ballSensor%d %s (%.0f mm, depth %.0f) | encoder %d%s", i + 1, occupied[i] ? "BALL" : "clear",
                        mm[i], depth, tk, step == Step.STEPPING ? String.format(Locale.US, " (+%d ticks, +%d ms into run %d)",
                                tk - runStartTicks, t - stepStartMs, stepsDone + 1) : ""));
                // Sensors changing while the transfer ran but the encoder never counted: no encoder cable.
                if (step == Step.STEPPING && !encoderSeen && !encoderMissing && t - stepStartMs > 300) {
                    encoderMissing = true;
                    log("encoder never counted while balls moved: no encoder cable? encoder stall detection OFF");
                }
            }
        }
        boolean raw = readEntryRaw();
        if (raw != entryRaw) {
            entryRaw = raw;
            entryRawSinceMs = t;
        }
        if (entryRaw != entryBlocked && t - entryRawSinceMs >= ENTRY_DEBOUNCE_MS) {
            entryBlocked = entryRaw;
            if (entryBlocked) {
                boolean rearmed = entryClearSinceMs < 0 || t - entryClearSinceMs >= ENTRY_REARM_MS || entriesSeen == 0;
                if (rearmed) {
                    entriesSeen++;
                    pendingEntries++;
                    log("intakeBeamBreak BLOCKED (ball at the entry, #" + entriesSeen + ")");
                } else {
                    log("intakeBeamBreak BLOCKED again after only " + (t - entryClearSinceMs)
                            + " ms clear (ENTRY_REARM_MS " + ENTRY_REARM_MS + "): same ball, not counted");
                }
                entryClearSinceMs = -1;
            } else {
                entryClearSinceMs = t;
                log("intakeBeamBreak clear");
            }
        }
    }

    private boolean readEntryRaw() {
        boolean high = entryBeam.getState();
        return BLOCKED_READS_HIGH == high;
    }

    private void readCurrent(long t) {
        if (t - currentReadMs < CURRENT_READ_MS) return;
        currentA = transfer.getCurrent(CurrentUnit.AMPS);
        currentReadMs = t;
    }

    private void retakeBaselines() {
        // Average 10 reads now (transfer must be empty). Fixed baselines stay fixed.
        double[] s = new double[4];
        for (int r = 0; r < 10; r++) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
            for (int i = 0; i < 4; i++) s[i] += LaserBallCounter.voltsToMm(slot[i].getVoltage());
            sleep(10);
        }
        for (int i = 0; i < 4; i++) {
            baseline[i] = fixedBaseline(i) > 0 ? fixedBaseline(i) : s[i] / 10;
            occupied[i] = false;
        }
        log(String.format(Locale.US, "baselines re-taken: %.0f / %.0f / %.0f / %.0f mm",
                baseline[0], baseline[1], baseline[2], baseline[3]));
    }

    private static double presentDepth(int i) {
        switch (i) {
            case 0: return PRESENT_DEPTH_MM_1;
            case 1: return PRESENT_DEPTH_MM_2;
            case 2: return PRESENT_DEPTH_MM_3;
            default: return PRESENT_DEPTH_MM_4;
        }
    }

    private static double clearDepth(int i) {
        switch (i) {
            case 0: return CLEAR_DEPTH_MM_1;
            case 1: return CLEAR_DEPTH_MM_2;
            case 2: return CLEAR_DEPTH_MM_3;
            default: return CLEAR_DEPTH_MM_4;
        }
    }

    private static double fixedBaseline(int i) {
        switch (i) {
            case 0: return BASELINE_MM_1;
            case 1: return BASELINE_MM_2;
            case 2: return BASELINE_MM_3;
            default: return BASELINE_MM_4;
        }
    }

    // ------------------------------------------------------------------ display / log

    /** Entry beam then slots 1-4: X = ball, - = clear. */
    private String sensorString() {
        StringBuilder sb = new StringBuilder("entry ").append(entryBlocked ? 'X' : '-').append(" slots ");
        for (int i = 0; i < 4; i++) sb.append(occupied[i] ? 'X' : '-');
        return sb.toString();
    }

    private String status(long t) {
        return String.format(Locale.US, "%s, %d slot(s), %s, %s, %.2f A, mm %.0f/%.0f/%.0f/%.0f",
                mode, slotsFilled(), step, sensorString(), currentA, mm[0], mm[1], mm[2], mm[3]);
    }

    private void showTelemetry(long t, double power) {
        int k = slotsFilled();
        telemetry.addData("Mode (A)", mode + (step == Step.STEPPING ? "  RUNNING" : ""));
        boolean full = ballsInside >= 4;
        telemetry.addData("Balls in / top ball", ballsInside + " / sensor " + topSlot()
                + (full && entryBlocked ? "   5th BALL AT THE ENTRY" : full ? "   FULL" : "")
                + (step == Step.STEPPING ? (waitForClear ? "   (waiting for sensor 1 to clear)" : "   (waiting for a ball at sensor 1)") : ""));
        telemetry.addData("Sensors", sensorString());
        for (int i = 0; i < 4; i++) {
            telemetry.addData("  ballSensor" + (i + 1), String.format(Locale.US, "%s  %.0f mm (baseline %.0f, depth %.0f)",
                    occupied[i] ? "BALL " : "clear", mm[i], baseline[i], baseline[i] - mm[i]));
        }
        telemetry.addData("Transfer", String.format(Locale.US, "power %.2f, %.2f A, encoder %d (%.0f ticks/s)%s", power, currentA,
                transfer.getCurrentPosition(), transfer.getVelocity(), encoderMissing ? "  NO ENCODER: stall check off" : ""));
        telemetry.addData("Run power", USE_POWER_BY_COUNT ? "by balls in " + java.util.Arrays.toString(STEP_POWER_BY_COUNT)
                : String.format(Locale.US, "STEP_POWER %.2f (dpad)", STEP_POWER));
        telemetry.addData("Entries seen / steps / queued", entriesSeen + " / " + stepsDone + " / " + pendingEntries);
        telemetry.addData("Entry beam raw", (entryBeam.getState() ? "HIGH" : "LOW") + " = " + (entryBlocked ? "BLOCKED" : "clear")
                + " (BLOCKED_READS_HIGH " + BLOCKED_READS_HIGH + ")");
        telemetry.addData("Last step", lastStep);
        telemetry.addLine("A auto/manual | RB fwd LB rev (hold) | B stop | X baselines (empty) | Y log");
        telemetry.update();
    }

    private void log(String s) {
        Log.i(TAG, String.format(Locale.US, "[%6.2fs] %s", (now() - opStartMs) / 1000.0, s));
    }

    private static long now() {
        return System.nanoTime() / 1_000_000L;
    }
}
