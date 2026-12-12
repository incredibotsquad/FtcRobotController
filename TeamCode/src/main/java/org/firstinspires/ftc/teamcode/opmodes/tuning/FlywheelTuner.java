package org.firstinspires.ftc.teamcode.opmodes.tuning;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Incredibot;
import org.firstinspires.ftc.teamcode.commands.LaunchBallsCommand;
import org.firstinspires.ftc.teamcode.commands.LaunchReadinessCommand;
import org.firstinspires.ftc.teamcode.commands.LaunchRelocalizeCommand;
import org.firstinspires.ftc.teamcode.common.AllianceColors;
import org.firstinspires.ftc.teamcode.common.CrossOpModeStorage;
import org.firstinspires.ftc.teamcode.common.DriverBanner;
import org.firstinspires.ftc.teamcode.opmodes.auto.LaunchPoint;
import org.firstinspires.ftc.teamcode.opmodes.auto.Poses;
import org.firstinspires.ftc.teamcode.subsystems.LaunchSubsystem;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Flywheel tuner that runs the real TeleOp: same Incredibot, same INIT/START sequence, same default
 * commands (LaunchReadinessCommand aims and picks RPM + gains from the distance tables,
 * SmartIntakeCommand, CloseGateCommand, DriveRobotCommand) and the same operator bindings on
 * gamepad 2, including RB = LaunchBallsCommand. What you tune here is what TeleOp does.
 * (For the first kS/kV tune at fixed RPMs, use FlywheelBenchTuner.)
 *
 * Tuning is per POSITION: drive (gamepad 1 sticks) so the robot is within ROW_SNAP_IN of one of
 * the table distances (LaunchReadinessCommand.SHOT_DISTANCES_IN / LaunchSubsystem.GAIN_TABLE_DISTANCES_IN),
 * then edit that row. Edits are ignored away from a row, since in between the values are
 * interpolated. The odometry pose must be right for the distance to be: start from a known pose, or
 * relocalize (operator Y, corner stance) before tuning.
 *
 * Controls, gamepad 1 (gamepad 2 is the normal operator):
 *   Sticks        - drive (as TeleOp)
 *   Start         - fire: LaunchBallsCommand, same as operator RB (for tuning alone)
 *   A / X         - shot RPM for this row +/- RPM_STEP (does it hit the CELL?)
 *   Dpad up/down  - P +/- step        (gain row for this distance, or FLYWHEEL_* if
 *   Dpad R/L      - kS +/- step        LaunchSubsystem.USE_GAIN_TABLE is off)
 *   RB / LB       - kV +/- KV_STEP_PERCENT of its value (kV is ~0.0003, so a fixed step doesn't fit)
 *   B             - cycle the P / kS step size
 *   RT / LT       - launch transfer power for this row +/- TRANSFER_STEP (SHOT_TRANSFER_POWERS)
 * Every gain edit is shown on the "Last edit" line and logged (tag FlywheelTuner); a press away from
 * a gain row says it was ignored. Panels' configurable view may not refresh values changed by the
 * gamepad: the tuner's telemetry (and Y) shows the live values.
 *   Back          - averaged auto kV for this gain row: switches P, bang-bang and the flywheel integral off (the
 *                   integral is reset when it starts and again when it ends), settles AUTO_KV_SETTLE_MS,
 *                   averages AUTO_KV_AVERAGE_MS, rescales kV (~3 s; stand still, don't fire; Back again cancels)
 *   Y             - log all tables to logcat (tag FlywheelTuner) to copy into the code
 *   Left stick    - (press) reset statistics
 *
 * Shots are detected from the RPM while the gate is open: a drop of SHOT_DETECT_DROP_RPM below the
 * recent peak is a shot.
 * For each launch (gate open to closed) it lists the RPM each artifact left at and whether the
 * flywheel recovered before the next one. Spread in those numbers = inconsistent shots.
 *
 * Edits change the live static values, so TeleOp uses them until the app restarts. Copy them into
 * the code (Y logs them) to keep them. Panels is not legal in matches (R704).
 */
@Configurable
@Disabled
@TeleOp(name = "FlywheelTuner", group = "Tests")
public class FlywheelTuner extends LinearOpMode {

    /** Edits only apply within this many inches of a table distance. */
    public static double ROW_SNAP_IN = 3.0;
    /**
     * true = INIT sets the pose to launch point RIGHT_SPOT_1 (place the robot there);
     * false = keep the stored pose from the last OpMode, as TeleOp does.
     */
    public static boolean START_AT_RIGHT_SPOT_1 = false;
    /**
     * Start pose set by hand (red-frame inches / degrees, robot center), e.g. 60, 8, 90. When
     * USE_START_POSE is true it wins over START_AT_RIGHT_SPOT_1 and the stored pose. Edit these in
     * Panels before or during INIT: a change during INIT resets the pose again.
     */
    public static boolean USE_START_POSE = false;
    public static double START_X = 60;
    public static double START_Y = 8;
    public static double START_HEADING_DEG = 90;
    public static double RPM_STEP = 25;
    /** Launch transfer power step for RT / LT. */
    public static double TRANSFER_STEP = 0.05;
    /**
     * true = while the robot is at a row, the target RPM is exactly that row's RPM (and gains), not the
     * value interpolated from the live distance, so A / X move the target by exactly RPM_STEP. The live
     * distance drifts with odometry and the vision correction (2026-12-06).
     */
    public static boolean LOCK_TARGET_TO_ROW = true;
    /** Back (auto kV): feedforward-only settling time before averaging, then the averaging time (2026-12-10). */
    public static long AUTO_KV_SETTLE_MS = 1500;
    public static long AUTO_KV_AVERAGE_MS = 1500;
    private long autoKvStartMs = -1;
    private int autoKvRow = -1;
    private double autoKvTarget, autoKvSum;
    private int autoKvSamples;
    /** RB / LB change kV by this percent of its current value. */
    public static double KV_STEP_PERCENT = 1.0;
    /** A drop of more than this below the recent peak counts as a shot. */
    public static double SHOT_DETECT_DROP_RPM = 75;
    /** After a shot, RPM must rise this much above the dip's low point before the next shot can be detected. */
    public static double SHOT_REARM_RPM = 30;

    private static final String TAG = "FlywheelTuner";

    private double appliedX = Double.NaN, appliedY = Double.NaN, appliedHeading = Double.NaN;

    /** Resets odometry (and CrossOpModeStorage) to START_X / START_Y / START_HEADING_DEG. */
    private void applyStartPose(Incredibot incredibot) {
        appliedX = START_X;
        appliedY = START_Y;
        appliedHeading = START_HEADING_DEG;
        incredibot.odometrySubsystem.resetPose(START_X, START_Y, START_HEADING_DEG);
        Log.i(TAG, String.format(java.util.Locale.US, "start pose set by hand: (%.1f, %.1f, %.0f deg)", START_X, START_Y, START_HEADING_DEG));
    }

    private final double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001, 0.000001, 0.0000001, 0.00000001};
    private int stepIndex = 2;

    // ---- shot detection
    private boolean inDip = false;
    private double peakRpm = 0, dipMinRpm = 0;
    private long lastShotMs = -1;
    private boolean recoveredSinceShot = true;
    private long lastRecoveryMs = -1;

    // ---- current launch (gate open -> closed)
    private boolean gateWasOpen = false;
    private final List<String> burstShots = new ArrayList<>();
    private String burstHeader = "no launch yet";
    private int totalShots = 0;
    private double worstDipRpm = 0;

    private LaunchSubsystem launcher;
    private String lastEdit = "none yet";
    private boolean lastRt, lastLt;

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        GamepadEx driverGamepad = new GamepadEx(gamepad1);
        GamepadEx operatorGamepad = new GamepadEx(gamepad2);
        GamepadEx tuningPad = new GamepadEx(gamepad1); // separate instance: edge detection for tuning buttons

        // ---------------------------------------------------- INIT: same as IncredibotsMecanumDrive
        Incredibot incredibot = new Incredibot(hardwareMap, panels);
        launcher = incredibot.launchSubsystem;

        incredibot.intakeBarSubsystem.raise();
        if (USE_START_POSE) {
            applyStartPose(incredibot);
        } else if (START_AT_RIGHT_SPOT_1) {
            // Place the robot on RIGHT spot 1 (red: Poses.RED_LAUNCH_AUDIENCE_CELL_1, rotated for blue).
            Pose start = new Poses(CrossOpModeStorage.allianceColor == AllianceColors.RED).launch(LaunchPoint.RIGHT_SPOT_1);
            incredibot.odometrySubsystem.resetPose(start.x(), start.y(), Math.toDegrees(start.heading()));
        } else {
            incredibot.odometrySubsystem.resetPose(CrossOpModeStorage.currentPose.getX(), CrossOpModeStorage.currentPose.getY(),
                    Math.toDegrees(CrossOpModeStorage.currentPose.getHeading()));
        }

        while (opModeInInit()) {
            // Start pose typed into Panels during INIT: apply it as soon as it changes.
            if (USE_START_POSE && (START_X != appliedX || START_Y != appliedY || START_HEADING_DEG != appliedHeading)) {
                applyStartPose(incredibot);
            }
            CommandScheduler.getInstance().run();
            panels.addLine("FlywheelTuner: runs the real TeleOp. Flywheel spins up on START.");
            if (Incredibot.DRIVE_ONLY_MODE) panels.addLine("WARNING: DRIVE_ONLY_MODE is on, the launcher won't run.");
            panels.addData("Start pose", CrossOpModeStorage.currentPose);
            DriverBanner.render(telemetry);
            panels.update(telemetry);
        }
        waitForStart();

        if (!Incredibot.DRIVE_ONLY_MODE) {
            incredibot.launchSubsystem.setTurretPosition(CrossOpModeStorage.turretPosition);
        }
        incredibot.initialize(Incredibot.OpModeType.TELEOP, driverGamepad, operatorGamepad);

        long lastLoopNs = System.nanoTime();
        double loopMs = 0;

        // ---------------------------------------------------- main loop: TeleOp + tuning
        while (opModeIsActive() && !isStopRequested()) {
            CommandScheduler.getInstance().run();

            LaunchReadinessCommand readiness = incredibot.launchReadinessCommand;
            double distance = readiness == null ? Double.NaN : readiness.getLastRealDistanceIn();
            int shotRow = nearestRow(LaunchReadinessCommand.SHOT_DISTANCES_IN, distance);
            LaunchReadinessCommand.TUNING_DISTANCE_OVERRIDE_IN = LOCK_TARGET_TO_ROW && shotRow >= 0
                    ? LaunchReadinessCommand.SHOT_DISTANCES_IN[shotRow] : Double.NaN;
            int gainRow = LaunchSubsystem.USE_GAIN_TABLE ? nearestRow(LaunchSubsystem.GAIN_TABLE_DISTANCES_IN, distance) : -1;
            boolean useTable = LaunchSubsystem.USE_GAIN_TABLE;
            boolean canEditGains = !useTable || gainRow >= 0;

            // ------------------------------------------------ tuning buttons
            tuningPad.readButtons();
            double step = stepSizes[stepIndex];

            if (tuningPad.wasJustPressed(GamepadKeys.Button.START)) {
                new LaunchBallsCommand(incredibot.launchGateSubsystem, incredibot.intakeSubsystem, incredibot.driveSubsystem,
                        incredibot.intakeBarSubsystem, incredibot.launchSubsystem).schedule();
            }
            if (tuningPad.wasJustPressed(GamepadKeys.Button.B)) stepIndex = (stepIndex + 1) % stepSizes.length;
            if (tuningPad.wasJustPressed(GamepadKeys.Button.LEFT_STICK_BUTTON)) resetStats();
            if (tuningPad.wasJustPressed(GamepadKeys.Button.Y)) logTables();

            boolean rt = gamepad1.right_trigger > 0.5, lt = gamepad1.left_trigger > 0.5;
            if ((rt && !lastRt) || (lt && !lastLt)) {
                double[] tp = LaunchReadinessCommand.SHOT_TRANSFER_POWERS;
                if (shotRow >= 0 && shotRow < tp.length) {
                    tp[shotRow] = Math.max(0.1, Math.min(1.0, Math.round((tp[shotRow] + (rt ? TRANSFER_STEP : -TRANSFER_STEP)) * 100) / 100.0));
                    lastEdit = String.format(java.util.Locale.US, "%s: transfer power row %.0f in -> %.2f", rt ? "RT" : "LT",
                            LaunchReadinessCommand.SHOT_DISTANCES_IN[shotRow], tp[shotRow]);
                    Log.i(TAG, "edit " + lastEdit);
                } else {
                    lastEdit = "IGNORED: transfer power, not at a shot row";
                }
            }
            lastRt = rt;
            lastLt = lt;
            if (shotRow >= 0) {
                if (tuningPad.wasJustPressed(GamepadKeys.Button.A)) LaunchReadinessCommand.SHOT_RPMS[shotRow] += RPM_STEP;
                if (tuningPad.wasJustPressed(GamepadKeys.Button.X)) {
                    LaunchReadinessCommand.SHOT_RPMS[shotRow] = Math.max(0, LaunchReadinessCommand.SHOT_RPMS[shotRow] - RPM_STEP);
                }
            }
            boolean gainPressed = false;
            for (GamepadKeys.Button b : new GamepadKeys.Button[]{GamepadKeys.Button.DPAD_UP, GamepadKeys.Button.DPAD_DOWN,
                    GamepadKeys.Button.DPAD_RIGHT, GamepadKeys.Button.DPAD_LEFT, GamepadKeys.Button.RIGHT_BUMPER,
                    GamepadKeys.Button.LEFT_BUMPER, GamepadKeys.Button.BACK}) {
                if (tuningPad.wasJustPressed(b)) gainPressed = true;
            }
            if (canEditGains) {
                if (tuningPad.wasJustPressed(GamepadKeys.Button.DPAD_UP)) editGain(GainColumn.P, gainRow, step, "dpad up");
                if (tuningPad.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) editGain(GainColumn.P, gainRow, -step, "dpad down");
                if (tuningPad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) editGain(GainColumn.KS, gainRow, step, "dpad right");
                if (tuningPad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) editGain(GainColumn.KS, gainRow, -step, "dpad left");
                double kvStep = kvStep(gainRow);
                if (tuningPad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) editGain(GainColumn.KV, gainRow, kvStep, "RB");
                if (tuningPad.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) editGain(GainColumn.KV, gainRow, -kvStep, "LB");

                // Back: averaged auto kV (2026-12-10; was one instantaneous reading with P still active, so each
                // press could set kV ~3% off). Runs feedforward only (no P, no bang-bang), waits AUTO_KV_SETTLE_MS for
                // the speed to settle there, averages AUTO_KV_AVERAGE_MS, then rescales this row's kV so feedforward
                // alone makes the target. See updateAutoKv().
                if (tuningPad.wasJustPressed(GamepadKeys.Button.BACK)) {
                    if (autoKvStartMs >= 0) {
                        endAutoKv("auto kV cancelled (Back pressed again)");
                    } else if (launcher.getTargetRPM() > 0 && launcher.getCurrentFlywheelRPM() > 100) {
                        autoKvStartMs = System.nanoTime() / 1_000_000L;
                        autoKvRow = gainRow;
                        autoKvTarget = launcher.getTargetRPM();
                        autoKvSum = 0;
                        autoKvSamples = 0;
                        launcher.setFeedforwardOnly(true);
                        lastEdit = "auto kV: settling with P and bang-bang off, stand still, don't fire";
                        Log.i(TAG, String.format(java.util.Locale.US, "auto kV started: row %d, target %.0f RPM", gainRow, autoKvTarget));
                    } else {
                        lastEdit = "Back ignored: flywheel not spinning";
                    }
                }
            } else if (gainPressed) {
                lastEdit = String.format(java.util.Locale.US, "IGNORED: %.1f in is not within %.0f in of a gain row %s",
                        distance, ROW_SNAP_IN, Arrays.toString(LaunchSubsystem.GAIN_TABLE_DISTANCES_IN));
            }
            updateAutoKv(gainRow, incredibot.launchGateSubsystem.isGateOpen());

            // ------------------------------------------------ measurements
            double rpm = launcher.getCurrentFlywheelRPM();
            double target = launcher.getTargetRPM();
            updateShots(rpm, target, incredibot.launchGateSubsystem.isGateOpen(), distance);

            long nowNs = System.nanoTime();
            loopMs = 0.9 * loopMs + 0.1 * ((nowNs - lastLoopNs) / 1e6);
            lastLoopNs = nowNs;

            // ------------------------------------------------ telemetry (every loop, like TeleOp)
            panels.addData("targetRPM", target);
            panels.addData("actualRPM", rpm);
            panels.addData("error", target - rpm); // graph key: target minus the two-motor average, this loop
            double meanErr = launcher.getSteadyWindowMeanError(); // actual minus target, steady window
            panels.addData("RPM error now / window mean", String.format(java.util.Locale.US, "%+.0f / %s  (judge on the mean)",
                    target - rpm, Double.isNaN(meanErr) ? "-" : String.format(java.util.Locale.US, "%+.0f", -meanErr)));
            panels.addData("power", launcher.getLastFlywheelPower());
            panels.addData("flywheel I (LaunchSubsystem.FLYWHEEL_I_*)", !LaunchSubsystem.FLYWHEEL_I_ENABLED ? "off"
                    : String.format(java.util.Locale.US, "%+.4f power (FF trim %+.2f%%) %s", launcher.getFlywheelIntegralPower(),
                            launcher.getFlywheelFeedforwardTrim() * 100.0, launcher.getFlywheelIntegralState()));
            logIntegral(target, rpm, meanErr);

            panels.addLine("--- FlywheelTuner ---");
            panels.addData("Moving shots (op X)", LaunchReadinessCommand.ENABLE_MOVING_SHOT_COMPENSATION
                    ? "ON (ball speed " + LaunchReadinessCommand.BALL_SPEED_IN_PER_SEC + " in/s)" : "off");
            panels.addData("Distance (in)", (Double.isNaN(distance) ? "-" : String.format("%.1f", distance))
                    + (!Double.isNaN(LaunchReadinessCommand.TUNING_DISTANCE_OVERRIDE_IN)
                    ? String.format(" (target locked to the %.0f in row)", LaunchReadinessCommand.TUNING_DISTANCE_OVERRIDE_IN) : ""));
            panels.addData("Shot row", shotRow >= 0
                    ? String.format("%d (%.0f in): RPM %.0f  [A +%.0f / X -%.0f]", shotRow,
                            LaunchReadinessCommand.SHOT_DISTANCES_IN[shotRow], LaunchReadinessCommand.SHOT_RPMS[shotRow], RPM_STEP, RPM_STEP)
                    : "none: drive within " + ROW_SNAP_IN + " in of " + Arrays.toString(LaunchReadinessCommand.SHOT_DISTANCES_IN));
            panels.addData("Gain row", !useTable ? "USE_GAIN_TABLE off: editing FLYWHEEL_*"
                    : gainRow >= 0 ? String.format("%d (%.0f in)", gainRow, LaunchSubsystem.GAIN_TABLE_DISTANCES_IN[gainRow])
                    : "none: drive within " + ROW_SNAP_IN + " in of " + Arrays.toString(LaunchSubsystem.GAIN_TABLE_DISTANCES_IN));
            if (canEditGains) {
                panels.addData("P (dpad U/D)", String.format("%.9f", getGain(GainColumn.P, gainRow)));
                panels.addData("kS (dpad R/L)", String.format("%.9f", getGain(GainColumn.KS, gainRow)));
                panels.addData("kV (RB/LB)", String.format("%.7f  (step %.1f%%)", getGain(GainColumn.KV, gainRow), KV_STEP_PERCENT));
            }
            panels.addData("Transfer power (RT/LT)", shotRow >= 0 && shotRow < LaunchReadinessCommand.SHOT_TRANSFER_POWERS.length
                    ? String.format(java.util.Locale.US, "%.2f (step %.2f)", LaunchReadinessCommand.SHOT_TRANSFER_POWERS[shotRow], TRANSFER_STEP)
                    : "- (not at a row)");
            panels.addData("P while shooting", String.format(java.util.Locale.US, "x%.2f (LaunchSubsystem.SHOOTING_P_MULTIPLIER, Panels)",
                    LaunchSubsystem.SHOOTING_P_MULTIPLIER));
            panels.addData("Step P/kS (B)", String.format(java.util.Locale.US, "%.8f", step));
            panels.addData("Last edit", lastEdit);
            panels.addData("Mode / at speed", (launcher.isFlywheelInBangBang() ? "BANG-BANG" : "PIDF")
                    + " / " + launcher.isFlywheelAtSpeed());
            panels.addData("Battery V / loop ms", String.format("%.2f / %.1f", launcher.getBatteryVoltage(), loopMs));
            panels.addData("Last launch", burstHeader);
            for (String shot : burstShots) panels.addLine("  " + shot);
            panels.addData("Shots total / worst dip", totalShots + " / " + Math.round(worstDipRpm));
            panels.addData("Recovery ms (last)", lastRecoveryMs >= 0 ? String.valueOf(lastRecoveryMs) : "-");

            panels.addData("LL relocalize", LaunchRelocalizeCommand.status());
            panels.addData("Feed mode (op dpad R)", org.firstinspires.ftc.teamcode.common.LaunchFeedMode.status());
            DriverBanner.render(telemetry);
            panels.update(telemetry);
        }

        LaunchReadinessCommand.TUNING_DISTANCE_OVERRIDE_IN = Double.NaN;
        launcher.setFeedforwardOnly(false);
        CommandScheduler.getInstance().reset();
    }

    // ------------------------------------------------------------------ auto kV (Back)

    /**
     * One step of the averaged auto kV started by Back. Cancels (and restores P / bang-bang) if the robot leaves the
     * gain row, the gate opens or the target RPM changes; otherwise settles, averages, then rescales kV.
     */
    private void updateAutoKv(int gainRow, boolean gateOpen) {
        if (autoKvStartMs < 0) return;
        if (gainRow != autoKvRow) { endAutoKv("auto kV cancelled: moved off the gain row"); return; }
        if (gateOpen) { endAutoKv("auto kV cancelled: launched during the measurement"); return; }
        if (Math.abs(launcher.getTargetRPM() - autoKvTarget) > 0.5) { endAutoKv("auto kV cancelled: target RPM changed"); return; }
        long elapsed = System.nanoTime() / 1_000_000L - autoKvStartMs;
        if (elapsed < AUTO_KV_SETTLE_MS) return;
        if (elapsed < AUTO_KV_SETTLE_MS + AUTO_KV_AVERAGE_MS) {
            autoKvSum += launcher.getCurrentFlywheelRPM();
            autoKvSamples++;
            lastEdit = String.format(java.util.Locale.US, "auto kV: averaging (%d samples)", autoKvSamples);
            return;
        }
        double avgRpm = autoKvSamples > 0 ? autoKvSum / autoKvSamples : 0;
        if (avgRpm < 100) { endAutoKv("auto kV cancelled: no speed measured"); return; }
        double kv = getGain(GainColumn.KV, autoKvRow);
        editGain(GainColumn.KV, autoKvRow, kv * autoKvTarget / avgRpm - kv,
                String.format(java.util.Locale.US, "Back (auto kV: target %.0f, feedforward-only average %.1f RPM over %d samples)",
                        autoKvTarget, avgRpm, autoKvSamples));
        String edit = lastEdit;
        endAutoKv(null);
        lastEdit = edit;
    }

    /** Ends the auto kV run: P and bang-bang back on. {@code why} (if not null) goes on the Last edit line and the log. */
    private void endAutoKv(String why) {
        autoKvStartMs = -1;
        launcher.setFeedforwardOnly(false);
        if (why != null) {
            lastEdit = why;
            Log.i(TAG, why);
        }
    }

    // ------------------------------------------------------------------ shots

    /**
     * Peak/dip shot detection that works within a burst (shots can come before the flywheel has
     * recovered). Each shot records the RPM the artifact left at (the peak before the drop).
     */
    private void updateShots(double rpm, double target, boolean gateOpen, double distance) {
        long now = System.nanoTime() / 1_000_000L;

        if (gateOpen && !gateWasOpen) { // new launch
            burstShots.clear();
            burstHeader = String.format("target %.0f rpm at %.1f in, %.2f V", target, distance, launcher.getBatteryVoltage());
            peakRpm = rpm;
            inDip = false;
        }
        gateWasOpen = gateOpen;

        if (!gateOpen) {
            // Only count shots while the gate is open: with it closed, a drop is the target changing
            // (e.g. driving to a nearer row), not an artifact.
            peakRpm = rpm;
            inDip = false;
        } else if (!inDip) {
            peakRpm = Math.max(peakRpm, rpm);
            if (peakRpm - rpm > SHOT_DETECT_DROP_RPM) {
                if (lastShotMs >= 0 && !recoveredSinceShot && !burstShots.isEmpty()) {
                    int last = burstShots.size() - 1;
                    burstShots.set(last, burstShots.get(last) + ", next shot before recovery");
                }
                inDip = true;
                dipMinRpm = rpm;
                lastShotMs = now;
                recoveredSinceShot = false;
                totalShots++;
                burstShots.add(String.format("shot %d: left at %.0f rpm (%+.0f vs target)",
                        burstShots.size() + 1, peakRpm, peakRpm - target));
            }
        } else {
            dipMinRpm = Math.min(dipMinRpm, rpm);
            if (rpm - dipMinRpm > SHOT_REARM_RPM) {
                worstDipRpm = Math.max(worstDipRpm, peakRpm - dipMinRpm);
                inDip = false;
                peakRpm = rpm;
            }
        }

        if (!recoveredSinceShot && lastShotMs >= 0 && Math.abs(target - rpm) < LaunchSubsystem.TARGET_RPM_TOLERANCE) {
            recoveredSinceShot = true;
            lastRecoveryMs = now - lastShotMs;
        }
    }

    private void resetStats() {
        burstShots.clear();
        burstHeader = "no launch yet";
        totalShots = 0;
        worstDipRpm = 0;
        lastRecoveryMs = -1;
        lastShotMs = -1;
        recoveredSinceShot = true;
    }

    // ------------------------------------------------------------------ table editing

    private enum GainColumn { P, KS, KV }

    /** Index of the table distance within ROW_SNAP_IN of {@code distance}, or -1. */
    private static int nearestRow(double[] distances, double distance) {
        if (Double.isNaN(distance)) return -1;
        int best = -1;
        for (int i = 0; i < distances.length; i++) {
            if (Math.abs(distances[i] - distance) <= ROW_SNAP_IN
                    && (best < 0 || Math.abs(distances[i] - distance) < Math.abs(distances[best] - distance))) {
                best = i;
            }
        }
        return best;
    }

    /** Gain row {@code row} of the table, or the FLYWHEEL_* single set when the table is off (row ignored). */
    private static double getGain(GainColumn c, int row) {
        if (!LaunchSubsystem.USE_GAIN_TABLE) {
            switch (c) {
                case P: return LaunchSubsystem.FLYWHEEL_P;
                case KS: return LaunchSubsystem.FLYWHEEL_KS;
                default: return LaunchSubsystem.FLYWHEEL_KV;
            }
        }
        double[] col = column(c);
        return row >= 0 && row < col.length ? col[row] : Double.NaN;
    }

    /** kV step for RB / LB: KV_STEP_PERCENT of the current value (or a small absolute step from 0). */
    private static double kvStep(int row) {
        double kv = getGain(GainColumn.KV, row);
        return kv > 0 ? kv * KV_STEP_PERCENT / 100.0 : 0.00001;
    }

    /** Applies an edit and reports it on the "Last edit" line and in logcat. */
    private void editGain(GainColumn c, int row, double delta, String button) {
        double before = getGain(c, row);
        addGain(c, row, delta);
        double after = getGain(c, row);
        String where = !LaunchSubsystem.USE_GAIN_TABLE ? "FLYWHEEL_" + c
                : String.format(java.util.Locale.US, "%s row %d (%.0f in)", c, row, LaunchSubsystem.GAIN_TABLE_DISTANCES_IN[row]);
        lastEdit = String.format(java.util.Locale.US, "%s: %s %.9f -> %.9f", button, where, before, after);
        Log.i(TAG, "edit " + lastEdit);
    }

    private static void addGain(GainColumn c, int row, double delta) {
        if (!LaunchSubsystem.USE_GAIN_TABLE) {
            switch (c) {
                case P: LaunchSubsystem.FLYWHEEL_P = Math.max(0, LaunchSubsystem.FLYWHEEL_P + delta); break;
                case KS: LaunchSubsystem.FLYWHEEL_KS = Math.max(0, LaunchSubsystem.FLYWHEEL_KS + delta); break;
                default: LaunchSubsystem.FLYWHEEL_KV = Math.max(0, LaunchSubsystem.FLYWHEEL_KV + delta); break;
            }
            return;
        }
        double[] col = column(c);
        if (row >= 0 && row < col.length) col[row] = Math.max(0, col[row] + delta);
    }

    private static double[] column(GainColumn c) {
        switch (c) {
            case P: return LaunchSubsystem.GAIN_TABLE_P;
            case KS: return LaunchSubsystem.GAIN_TABLE_KS;
            default: return LaunchSubsystem.GAIN_TABLE_KV;
        }
    }

    /** Logs every table as Java initializers, ready to paste into the code. */
    private void logTables() {
        Log.i(TAG, "LaunchReadinessCommand.SHOT_DISTANCES_IN = " + javaArray(LaunchReadinessCommand.SHOT_DISTANCES_IN));
        Log.i(TAG, "LaunchReadinessCommand.SHOT_RPMS = " + javaArray(LaunchReadinessCommand.SHOT_RPMS));
        Log.i(TAG, "LaunchReadinessCommand.SHOT_TRANSFER_POWERS = " + javaArray(LaunchReadinessCommand.SHOT_TRANSFER_POWERS));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_DISTANCES_IN = " + javaArray(LaunchSubsystem.GAIN_TABLE_DISTANCES_IN));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_P  = " + javaArray(LaunchSubsystem.GAIN_TABLE_P));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_I  = " + javaArray(LaunchSubsystem.GAIN_TABLE_I));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_D  = " + javaArray(LaunchSubsystem.GAIN_TABLE_D));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_KS = " + javaArray(LaunchSubsystem.GAIN_TABLE_KS));
        Log.i(TAG, "LaunchSubsystem.GAIN_TABLE_KV = " + javaArray(LaunchSubsystem.GAIN_TABLE_KV));
        Log.i(TAG, String.format("LaunchSubsystem.FLYWHEEL_P/I/D/KS/KV = %s / %s / %s / %s / %s",
                LaunchSubsystem.FLYWHEEL_P, LaunchSubsystem.FLYWHEEL_I, LaunchSubsystem.FLYWHEEL_D,
                LaunchSubsystem.FLYWHEEL_KS, LaunchSubsystem.FLYWHEEL_KV));
    }

    private static String javaArray(double[] values) {
        StringBuilder sb = new StringBuilder("{");
        for (int i = 0; i < values.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(values[i]);
        }
        return sb.append("};").toString();
    }

    /** Tuning log: every I_LOG_MS one line (tag FlywheelI) with target, error, window mean, integral and its state. */
    public static long I_LOG_MS = 250;
    private long lastILogMs = 0;

    private void logIntegral(double target, double rpm, double meanErr) {
        long now = System.nanoTime() / 1_000_000L;
        if (I_LOG_MS <= 0 || now - lastILogMs < I_LOG_MS) return;
        lastILogMs = now;
        android.util.Log.i("FlywheelI", String.format(java.util.Locale.US,
                "target %.0f | L/R %.0f/%.0f | err %+.0f | mean err %s | power %.3f | I %+.4f (trim %+.2f%%) %s | %.2f V",
                target, launcher.getLeftFlywheelRPM(), launcher.getRightFlywheelRPM(), target - rpm,
                Double.isNaN(meanErr) ? "-" : String.format(java.util.Locale.US, "%+.0f", -meanErr),
                launcher.getLastFlywheelPower(), launcher.getFlywheelIntegralPower(),
                launcher.getFlywheelFeedforwardTrim() * 100.0, launcher.getFlywheelIntegralState(),
                launcher.getBatteryVoltage()));
    }
}
