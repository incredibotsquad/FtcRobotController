package org.firstinspires.ftc.teamcode.opmodes.auto;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandScheduler;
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

/**
 * Coordinated 3-TIP autonomous (2026-12-11): we stay on the driver's RIGHT side and launch into the
 * RIGHT CELL three times; the alliance partner works the LEFT side and tips the HIVE back between our
 * launches. Fixed sequence like LeftWallAuto (no plan editing). Red-frame Poses values, rotated 180 deg
 * for blue:
 *  1. Start at the RIGHT start (RED_START_AUDIENCE_WALL) and launch the preloads from there without
 *     moving, into the RIGHT CELL, once HiveState says it is up (it is at the match start).
 *  2. Intake at the GARDEN (approach, turn to the approach heading, in at GARDEN_DRIVE_IN_SPEED_FRACTION,
 *     hold GARDEN_WAIT_MS or until full and done intaking).
 *  3. Drive to the launch spot chosen in INIT (RIGHT spot 1 or 2). There, launch once a fresh Limelight
 *     reading of our HIVE (taken after arriving, or up to TIP_READING_MAX_AGE_MS before) says the RIGHT
 *     CELL is up. Down (the HIVE tipped): wait there until it is seen up again (the partner tips it
 *     back), then launch. No reading within TIP_CHECK_TIMEOUT_MS: LAUNCH_IF_TIP_UNCONFIRMED true =
 *     launch if HiveState says up; false = keep waiting for a reading that shows it up.
 *  4. Intake at the alliance-wall FLOWER (approach, bar down, in at INTAKE_DRIVE_IN_SPEED_FRACTION,
 *     FLOWER_WAIT_MS or until the count reads 4, back out, push back in DynamicAuto.FLOWER_PUSH_IN_IN
 *     with the bar down so the ball trapped behind the bar gets pulled in (not when full), bar up).
 *  5. Back to the same launch spot; same check / wait / launch as step 3.
 *  6. Park at the RIGHT end of the LOADING ZONE (RED_PARK_RIGHT). That pose is on the LEFT half, so the
 *     park crosses the HIVE by the INIT AROUND / THROUGH choice (DynamicAuto's crossing).
 * Coming back from an intake with 0 artifacts skips that launch (to the FLOWER after the GARDEN, to
 * the park after the FLOWER). In the park window (DynamicAuto.PARK_WINDOW_S, PARK_WINDOW_THROUGH_S with
 * THROUGH) it parks unless it can launch soon (artifacts and not waiting at a down / unconfirmed CELL;
 * an intake is then cut short to go launch). A launch in progress always finishes first.
 * DRIVE_ONLY_MODE: drives the whole route without launching or the bar (path testing).
 *
 * INIT (either gamepad; nothing is commanded until START, G304.H):
 *   B / X               - alliance RED / BLUE (as LeftWallAuto)
 *   Dpad up / down      - launch from RIGHT spot 1 / RIGHT spot 2 (default)
 *   L / R trigger       - park crossing AROUND / THROUGH the HIVE
 *   Left stick up/down  - start delay +/- 0.5 s
 * The choices are static: they stay until the Robot Controller app restarts.
 *
 * Timing, speed, TIP-check and path settings are DynamicAuto's static fields. Logged with tag "Right3Tip".
 */
@Autonomous(name = "Right3Tip", group = "Autonomous", preselectTeleOp = "IncredibotsMecanumDrive")
public class Right3Tip extends LinearOpMode {

    private static final String TAG = "Right3Tip";

    // ---------------------------------------------------------------- INIT choices (kept across runs)
    private static AllianceColors alliance = AllianceColors.RED;
    private static LaunchPoint launchPoint = LaunchPoint.RIGHT_SPOT_2;
    /** Park crossing: true = AROUND the HIVE, false = THROUGH it (DynamicAuto's choice, kept separately). */
    private static boolean routeAround = true;
    private static long startDelayMs = 0;

    /** Intake points in order: after the start launch, after the second launch. */
    private static final IntakePoint[] INTAKES = {IntakePoint.GARDEN, IntakePoint.RIGHT_FLOWER};
    private static final Side PARK_SIDE = Side.RIGHT;

    private enum State {
        START_DELAY, AT_LAUNCH, LAUNCHING,
        DRIVE_TO_INTAKE, LOWER_BAR, DRIVE_INTO_INTAKE, INTAKING, BACK_OUT_OF_INTAKE,
        FLOWER_PUSH_IN, FLOWER_PUSH_IN_HOLD,
        DRIVE_TO_LAUNCH, DRIVE_TO_PARK, DONE
    }

    private Incredibot robot;
    private LimelightHealth llHealth;
    private Follower follower;
    private Poses poses;
    private boolean mechanisms;
    /** The RIGHT CELL, by physical side (HiveState / LaunchTargets). */
    private HiveCell cell;

    private State state = State.DONE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean followingPath = false;
    /** The next path started is the GARDEN drive-in: hold its end (DynamicAuto.GARDEN_HOLD_AT_INTAKE). */
    private boolean gardenHoldNextPath = false;
    private int pathSegments = 1;
    private long pathTimeoutMs = DynamicAuto.PATH_TIMEOUT_MS;
    /** DRIVE_TO_INTAKE: stateTimer time the path ended and the turn in place at the approach began. */
    private double turnStartMs = 0;
    private double slowSinceMs = -1;
    /** FLOWER push-in: artifact count and nowMs() at its start, and how the last one went (DS). */
    private int pushInCountBefore = 0;
    private long pushInStartMs = 0;
    private String lastPushIn = "-";
    private final SettleCheck settle = new SettleCheck();
    /** Wait for the Limelight aim correction before a launch (TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO). */
    private final TurretVisionCorrection.LaunchWait correctionWait = new TurretVisionCorrection.LaunchWait();

    /** Index into INTAKES of the current / next intake point. */
    private int intakeIndex = 0;
    private int launchesDone = 0;
    /** AT_LAUNCH / LAUNCHING are at the start pose (preloads). */
    private boolean atStart = false;
    private long arrivedAtLaunchMs = 0;
    /** The first CELL decision at this visit has been made (TIP_CHECK_MS / TIP_CHECK_TIMEOUT_MS passed). */
    private boolean cellChecked = false;
    private long cellUpSinceMs = -1;
    private boolean barDown = false;
    private boolean parkStarted = false;
    private boolean parkHoldReleased = false;
    private LaunchBallsCommand launchCommand;
    private String status = "";
    private String loggedStatus = "";
    private HiveCell loggedUpCell = null;

    @Override
    public void runOpMode() {
        DriveSubsystem.resetAutoPathLimits(); // also clears a slow path's cap left over from a run stopped mid-path
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        robot = new Incredibot(hardwareMap, panels);
        llHealth = new LimelightHealth(robot.limelightSubsystem);
        follower = robot.driveSubsystem.getFollower();
        follower.holdEnd.set(DynamicAuto.HOLD_POSITION);
        mechanisms = !Incredibot.DRIVE_ONLY_MODE;

        while (opModeInInit()) {
            if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) alliance = AllianceColors.RED;
            if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) alliance = AllianceColors.BLUE;
            if (gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed()) launchPoint = LaunchPoint.RIGHT_SPOT_1;
            if (gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed()) launchPoint = LaunchPoint.RIGHT_SPOT_2;
            if (triggerPressed(true)) routeAround = true;
            if (triggerPressed(false)) routeAround = false;
            startDelayMs = AutoPlan.clampDelay(startDelayMs + stickSteps() * AutoPlan.DELAY_STEP_MS);

            CommandScheduler.getInstance().run(); // subsystem periodic() only; nothing moves
            dropSubsystemTelemetry(panels);
            panels.addLine("=== " + TAG + " (3 TIPS, RIGHT side; partner on the LEFT) ===");
            panels.addLine(llHealth.line(alliance)); // follows the alliance choice
            if (!mechanisms) panels.addLine("DRIVE_ONLY_MODE: paths only, no launching or bar");
            panels.addData("Alliance (B red / X blue)", alliance);
            panels.addData("Launch spot (dpad up 1 / down 2)", launchPoint.label());
            panels.addData("Park crossing (L/R trigger)", routeAround ? "AROUND the HIVE" : "THROUGH the HIVE");
            panels.addData("Park window", String.format("%.1f s", parkWindowS()));
            panels.addData("Start delay (left stick up/down)", String.format("%.1f s", startDelayMs / 1000.0));
            panels.addLine("Launch preloads from the RIGHT start, GARDEN, " + launchPoint.label() + ",");
            panels.addLine("alliance-wall FLOWER, " + launchPoint.label() + ", park RIGHT (LOADING ZONE)");
            panels.addLine("At " + launchPoint.label() + ": waits for the RIGHT CELL to be seen up");
            panels.update(telemetry);
        }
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
                    String llChange = llHealth.changeLogLine(alliance);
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

    // ================================================================ START

    private void beginMatch() {
        boolean red = alliance == AllianceColors.RED;
        CrossOpModeStorage.allianceColor = alliance; // aiming, and TeleOp afterwards
        poses = new Poses(red);

        robot.initialize(Incredibot.OpModeType.AUTO, null, null); // preload count, HiveState reset
        follower.holdEnd.set(DynamicAuto.HOLD_POSITION); // as DynamicAuto / LeftWallAuto (was always true: HOLD_POSITION was ignored)
        if (mechanisms) robot.intakeBarSubsystem.raise();

        cell = Side.RIGHT.cell(red);
        LaunchTargets.setForcedCell(cell);

        Pose start = poses.start(Side.RIGHT);
        robot.odometrySubsystem.resetPose(start.x(), start.y(), Math.toDegrees(start.heading()));

        matchTimer.reset();
        loggedUpCell = HiveState.getUpCell(alliance);
        log("START " + alliance + ", start pose " + fmt(start) + ", up CELL " + side(loggedUpCell)
                + ", launching into the RIGHT CELL (physical " + cell + ") from the start pose, then from "
                + launchPoint.label() + " " + fmt(poses.launch(launchPoint))
                + ", park RIGHT " + fmt(poses.park(PARK_SIDE)) + " " + (routeAround ? "AROUND" : "THROUGH") + " the HIVE"
                + String.format(", park window %.1f s, start delay %.1f s", parkWindowS(), startDelayMs / 1000.0)
                + ", mechanisms " + (mechanisms ? "on" : "off (DRIVE_ONLY_MODE)")
                + ", " + DriveSubsystem.autoPathLimitsLabel());
        log("Limelight at START: " + llHealth.logLine(alliance));
        if (startDelayMs > 0) {
            holdHere(follower.pose());
            followingPath = false;
            setState(State.START_DELAY, String.format("start delay %.1f s", startDelayMs / 1000.0));
        } else {
            launchFromStart();
        }
    }

    // ================================================================ cycle

    private void update() {
        HiveCell upCell = HiveState.getUpCell(alliance);
        if (upCell != loggedUpCell) {
            log("HIVE up CELL changed " + (loggedUpCell == null ? "?" : side(loggedUpCell)) + " -> " + side(upCell) + " (Limelight)");
            loggedUpCell = upCell;
        }

        if (!parkStarted && state != State.LAUNCHING && parkTime()) {
            String reason = noLaunchReason();
            if (reason != null) {
                startPark(String.format("park window: %.1f s left (%s), %s",
                        DynamicAuto.AUTO_LENGTH_S - matchTimer.seconds(), parkWindowLabel(), reason));
                return;
            }
            if (hurryToLaunch()) return;
        }

        switch (state) {
            case START_DELAY:
                if (stateTimer.milliseconds() >= startDelayMs) launchFromStart();
                break;

            case AT_LAUNCH:
                updateAtLaunch();
                break;

            case LAUNCHING:
                if (!launchCommand.isScheduled()) {
                    robot.applyLaunchRelocalizeNow(); // before the next path is built from follower.pose()
                    launchesDone++;
                    log("launch " + launchesDone + " finished after " + ms(stateTimer) + " at "
                            + (atStart ? "the start pose" : launchPoint.label()) + ", "
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts left");
                    atStart = false;
                    afterLaunchPoint();
                }
                break;

            case DRIVE_TO_INTAKE:
                if (followingPath && !pathDone()) break;
                if (followingPath) turnStartMs = stateTimer.milliseconds();
                followingPath = false; // path over (stopped, or Pedro holds its end pose with HOLD_POSITION): turn in place if needed
                if (approachHeadingReached()) {
                    if (mechanisms && intake().needsBar()) {
                        robot.intakeBarSubsystem.lower();
                        barDown = true;
                        setState(State.LOWER_BAR, "at the " + intakeLabel() + " approach, lowering the bar");
                    } else {
                        driveIntoIntake();
                    }
                }
                break;

            case LOWER_BAR:
                if (robot.intakeBarSubsystem.isAtTarget() || stateTimer.milliseconds() >= DynamicAuto.BAR_LOWER_TIMEOUT_MS) {
                    log("bar " + (robot.intakeBarSubsystem.isAtTarget() ? "down" : "lower timed out (BAR_LOWER_TIMEOUT_MS)")
                            + " after " + ms(stateTimer));
                    driveIntoIntake();
                }
                break;

            case DRIVE_INTO_INTAKE:
                // At a FLOWER a full count while still driving in ends the drive-in (INTAKING leaves next loop).
                if (isFlower() && robot.intakeSubsystem.isFull()) {
                    log("full (" + robot.intakeSubsystem.getArtifactCount() + ") while driving into the FLOWER");
                    setState(State.INTAKING, "full during the drive-in: leaving the FLOWER");
                } else if (pathDone() || stalled()) {
                    setState(State.INTAKING, "at the " + intakeLabel() + " intake pose, intaking up to "
                            + (isFlower() ? DynamicAuto.FLOWER_WAIT_MS + " ms (FLOWER_WAIT_MS)" : DynamicAuto.GARDEN_WAIT_MS + " ms (GARDEN_WAIT_MS)")
                            + " (" + robot.intakeSubsystem.getArtifactCount() + " artifacts)");
                }
                break;

            case INTAKING: {
                boolean flower = isFlower();
                long waitMs = flower ? DynamicAuto.FLOWER_WAIT_MS : DynamicAuto.GARDEN_WAIT_MS;
                // FLOWER: leave as soon as the count reads 4; GARDEN: wait for the PACK run too (as DynamicAuto).
                boolean full = flower ? robot.intakeSubsystem.isFull() : robot.intakeSubsystem.isFullAndDoneIntaking();
                if (full || stateTimer.milliseconds() >= waitMs) {
                    log("intake done at the " + intakeLabel() + ": " + (full ? "full"
                            : flower ? "FLOWER_WAIT_MS over" : "GARDEN_WAIT_MS over")
                            + " after " + ms(stateTimer) + ", " + robot.intakeSubsystem.getArtifactCount() + " artifacts");
                    leaveIntake();
                }
                break;
            }

            case BACK_OUT_OF_INTAKE:
                // At the FLOWER: push the ball trapped behind the bar in first, then bar up and on.
                if (pathDone(DynamicAuto.BACK_OUT_END_TOLERANCE_IN) && !(isFlower() && startFlowerPushIn())) finishIntake();
                break;

            case FLOWER_PUSH_IN: {
                String end = flowerPushInEnd();
                if (end != null) {
                    holdHere(follower.pose());
                    followingPath = false;
                    if (robot.intakeSubsystem.isFull() || DynamicAuto.FLOWER_PUSH_IN_HOLD_MS <= 0) endFlowerPushIn(end);
                    else setState(State.FLOWER_PUSH_IN_HOLD, "FLOWER push-in " + end + ": holding "
                            + DynamicAuto.FLOWER_PUSH_IN_HOLD_MS + " ms, bar down, intake running ("
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts)");
                }
                break;
            }

            case FLOWER_PUSH_IN_HOLD:
                if (robot.intakeSubsystem.isFull()) endFlowerPushIn("full during the hold");
                else if (stateTimer.milliseconds() >= DynamicAuto.FLOWER_PUSH_IN_HOLD_MS)
                    endFlowerPushIn("held " + DynamicAuto.FLOWER_PUSH_IN_HOLD_MS + " ms");
                break;

            case DRIVE_TO_LAUNCH:
                if (pathDone()) arriveAtLaunch();
                break;

            case DRIVE_TO_PARK:
                if (pathDone()) setState(State.DONE, "parked at " + String.format("%.1f s", matchTimer.seconds()));
                break;

            case DONE:
                // Parked: stop holding (Pedro's end-of-path hold jiggles against the wall). Zero power + brake.
                if (parkStarted && !parkHoldReleased && DynamicAuto.RELEASE_HOLD_AFTER_PARK
                        && (!follower.isBusy() || stateTimer.milliseconds() >= DynamicAuto.PARK_RELEASE_MS)) {
                    follower.manual(0, 0, 0);
                    parkHoldReleased = true;
                    log("parked: hold released (zero power, brake) | pose " + fmt(follower.pose()));
                }
                break;
        }
    }

    // ================================================================ launching

    private void launchFromStart() {
        holdHere(follower.pose());
        followingPath = false;
        atStart = true;
        resetLaunchVisit();
        setState(State.AT_LAUNCH, "launching the preloads from the start pose into the RIGHT CELL");
    }

    private void arriveAtLaunch() {
        atStart = false;
        resetLaunchVisit();
        setState(State.AT_LAUNCH, "at " + launchPoint.label() + " with " + robot.intakeSubsystem.getArtifactCount()
                + " artifacts: checking the RIGHT CELL with the Limelight");
    }

    private void resetLaunchVisit() {
        arrivedAtLaunchMs = nowMs();
        cellChecked = false;
        cellUpSinceMs = -1;
    }

    /**
     * At the start pose: launch once HiveState says the RIGHT CELL is up (DynamicAuto's first visit).
     * At the launch spot: only on a fresh Limelight reading saying it is up; wait while it is down.
     */
    private void updateAtLaunch() {
        if (!mechanisms) {
            log("DRIVE_ONLY_MODE: no launch " + (atStart ? "at the start pose" : "at " + launchPoint.label()));
            atStart = false;
            afterLaunchPoint();
            return;
        }
        if (!atStart && robot.intakeSubsystem.getArtifactCount() <= 0) {
            log("0 artifacts at " + launchPoint.label() + ": skipping this launch");
            afterLaunchPoint();
            return;
        }
        boolean up = HiveState.getUpCell(alliance) == cell;
        long lastReadingMs = HiveState.getLastUpdateMs(alliance);
        boolean fresh = lastReadingMs > 0 && lastReadingMs >= arrivedAtLaunchMs - DynamicAuto.TIP_READING_MAX_AGE_MS;
        if (atStart) {
            if (!up) {
                cellUpSinceMs = -1;
                setStatus("start pose: RIGHT CELL is down (up CELL " + side(HiveState.getUpCell(alliance)) + "), waiting for it to be up");
                return;
            }
        } else {
            if (!cellChecked) {
                double t = stateTimer.milliseconds();
                if (t < DynamicAuto.TIP_CHECK_MS) {
                    setStatus("looking at the HIVE (TIP_CHECK_MS " + DynamicAuto.TIP_CHECK_MS + ")");
                    return;
                }
                if (!fresh && t < DynamicAuto.TIP_CHECK_TIMEOUT_MS) {
                    setStatus("no Limelight reading of our HIVE since " + DynamicAuto.TIP_READING_MAX_AGE_MS
                            + " ms before arriving, waiting (TIP_CHECK_TIMEOUT_MS " + DynamicAuto.TIP_CHECK_TIMEOUT_MS + ")");
                    return;
                }
                cellChecked = true;
                String seen = robot.limelightSubsystem.describeHive(alliance);
                if (fresh) {
                    log("CELL check at " + launchPoint.label() + ": Limelight reading " + (nowMs() - lastReadingMs) + " ms old"
                            + (lastReadingMs < arrivedAtLaunchMs ? " (from before arriving)" : "") + " says up CELL "
                            + side(HiveState.getUpCell(alliance)) + " -> " + (up ? "RIGHT CELL up: launch"
                            : "RIGHT CELL down (HIVE tipped): wait for the partner to tip it back") + " | " + seen);
                } else {
                    Log.w(TAG, String.format("[%5.2fs] CELL check UNCONFIRMED at %s: no Limelight reading of the %s HIVE in %d ms, "
                                    + "HiveState up CELL %s -> %s | %s", matchTimer.seconds(), launchPoint.label(), alliance,
                            DynamicAuto.TIP_CHECK_TIMEOUT_MS, side(HiveState.getUpCell(alliance)),
                            DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED
                                    ? (up ? "launching anyway (LAUNCH_IF_TIP_UNCONFIRMED)" : "down: waiting for it to be up")
                                    : "waiting for a reading that shows it up (LAUNCH_IF_TIP_UNCONFIRMED false)", seen));
                }
            }
            boolean canLaunch = fresh ? up : DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED && up;
            if (!canLaunch) {
                cellUpSinceMs = -1;
                setStatus(!fresh && !DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED
                        ? "no fresh Limelight reading of our HIVE: waiting for one that shows the RIGHT CELL up"
                        : "RIGHT CELL is down (HIVE tipped, up CELL " + side(HiveState.getUpCell(alliance))
                        + "): waiting for the partner to tip it back");
                return;
            }
        }
        // CELL up: launch at once, as TeleOp's RB (LaunchBallsCommand waits for the flywheel / turret).
        // DynamicAuto.WAIT_BEFORE_LAUNCH: once the launcher is ready and the robot settled, or after READY_TIMEOUT_MS anyway.
        if (!DynamicAuto.WAIT_BEFORE_LAUNCH) {
            startLaunch(robot.launchSubsystem.isReadyToLaunch(), reading(fresh, lastReadingMs));
            return;
        }
        if (cellUpSinceMs < 0) {
            cellUpSinceMs = nowMs();
            settle.reset();
            correctionWait.reset();
        }
        boolean settled = settle.update(follower.pose(), nowMs());
        boolean ready = robot.launchSubsystem.isReadyToLaunch();
        // Then the Limelight aim correction (bounded by CORRECTION_WAIT_TIMEOUT_MS; READY_TIMEOUT_MS still fires anyway).
        boolean correctionDone = ready && settled && correctionWait.update(visionCorrection(), alliance, nowMs());
        if (!correctionDone && nowMs() - cellUpSinceMs < DynamicAuto.READY_TIMEOUT_MS) {
            setStatus("RIGHT CELL is up, " + (!ready ? "waiting for launcher" + (robot.launchReadinessCommand == null ? ""
                    : " (" + robot.launchReadinessCommand.getNotReadyReason() + ")")
                    : !settled ? "launcher ready, waiting for the robot to settle (" + settle.describe(nowMs()) + ")"
                    : "launcher ready, " + correctionWait.status(visionCorrection(), nowMs())));
            return;
        }
        log("  settle: " + settle.describe(nowMs()));
        log("  vision correction wait: " + correctionWait.outcome(nowMs()));
        startLaunch(ready, reading(fresh, lastReadingMs));
    }

    private String reading(boolean fresh, long lastReadingMs) {
        return atStart ? "HiveState (match-start state or Limelight)"
                : fresh ? "Limelight reading " + (nowMs() - lastReadingMs) + " ms old"
                : "UNCONFIRMED, HiveState only (LAUNCH_IF_TIP_UNCONFIRMED)";
    }

    private void startLaunch(boolean ready, String reading) {
        launchCommand = DynamicAuto.newLaunchCommand(robot);
        launchCommand.schedule();
        setState(State.LAUNCHING, "launch " + (launchesDone + 1) + " at " + (atStart ? "the start pose" : launchPoint.label())
                + ": RIGHT CELL up (" + reading + "), " + DynamicAuto.launcherNote(robot, ready));
    }

    /** Done at the start pose or the launch spot (launched or skipped): the next intake point, or park. */
    private void afterLaunchPoint() {
        if (intakeIndex >= INTAKES.length) {
            startPark("sequence done (" + launchesDone + " launch" + (launchesDone == 1 ? "" : "es") + ")");
        } else if (parkTime()) {
            startPark("park window reached (" + parkWindowLabel() + ")");
        } else {
            driveToIntake();
        }
    }

    // ================================================================ intaking

    private IntakePoint intake() {
        return INTAKES[intakeIndex];
    }

    private boolean isFlower() {
        return intake() != IntakePoint.GARDEN;
    }

    private String intakeLabel() {
        return intake().label(alliance == AllianceColors.RED);
    }

    private void driveToIntake() {
        driveTo(poses.intakeApproach(intake()), 1.0);
        setState(State.DRIVE_TO_INTAKE, "to the " + intakeLabel() + " approach (intake " + (intakeIndex + 1) + "/" + INTAKES.length + ")");
    }

    /** As DynamicAuto: turn in place at the approach until within INTAKE_APPROACH_HEADING_TOLERANCE_DEG. */
    private boolean approachHeadingReached() {
        Pose approach = poses.intakeApproach(intake());
        double errDeg = Math.abs(Math.toDegrees(HiveCrossing.angleDiff(approach.heading(), follower.pose().heading())));
        if (errDeg <= DynamicAuto.INTAKE_APPROACH_HEADING_TOLERANCE_DEG) {
            if (!DynamicAuto.HOLD_POSITION && follower.holding()) follower.stop(); // the turn's hold ends here
            return true;
        }
        if (stateTimer.milliseconds() - turnStartMs > DynamicAuto.PATH_TIMEOUT_MS) {
            Log.w(TAG, String.format("[%5.2fs]   TURN TIMEOUT at the approach pose: %.0f deg off, going on",
                    matchTimer.seconds(), errDeg));
            return true;
        }
        if (!follower.holding()) follower.hold(approach);
        setStatus(String.format("at the approach, turning to %.0f deg (%.0f deg off)", Math.toDegrees(approach.heading()), errDeg));
        return false;
    }

    private void driveIntoIntake() {
        double speed = isFlower() ? DynamicAuto.INTAKE_DRIVE_IN_SPEED_FRACTION : DynamicAuto.GARDEN_DRIVE_IN_SPEED_FRACTION;
        gardenHoldNextPath = !isFlower() && DynamicAuto.GARDEN_HOLD_AT_INTAKE;
        driveTo(poses.intake(intake()), speed);
        setState(State.DRIVE_INTO_INTAKE, "driving straight into the " + intakeLabel() + " at " + speed + " speed");
    }

    /** Bar down: back straight out to the approach pose first; else on straight away. */
    private void leaveIntake() {
        if (barDown) {
            driveTo(poses.intakeApproach(intake()), 1.0);
            setState(State.BACK_OUT_OF_INTAKE, "bar is down: backing out to the approach pose");
        } else {
            finishIntake();
        }
    }

    /** DynamicAuto.FLOWER_PUSH_IN_*: after the bar-down back-out, drive back in a little so the bar pushes the trapped ball in. */
    private boolean startFlowerPushIn() {
        String skip = DynamicAuto.flowerPushInSkipReason(barDown, robot.intakeSubsystem.isFull(), parkTime());
        if (skip != null) {
            lastPushIn = "skipped (" + skip + ")";
            log("FLOWER push-in at the " + intakeLabel() + " skipped: " + skip);
            return false;
        }
        pushInCountBefore = robot.intakeSubsystem.getArtifactCount();
        pushInStartMs = nowMs();
        Pose target = DynamicAuto.flowerPushInTarget(follower.pose(), poses.intakeApproach(intake()), poses.intake(intake()));
        log(String.format("FLOWER push-in start at the %s: %.1f in forward at %.2f speed, bar down, intake running, %d artifacts",
                intakeLabel(), DynamicAuto.FLOWER_PUSH_IN_IN, DynamicAuto.FLOWER_PUSH_IN_SPEED_FRACTION, pushInCountBefore));
        driveTo(target, DynamicAuto.FLOWER_PUSH_IN_SPEED_FRACTION);
        setState(State.FLOWER_PUSH_IN, String.format("FLOWER push-in: %.1f in forward, bar down, intake running (%d artifacts)",
                DynamicAuto.FLOWER_PUSH_IN_IN, pushInCountBefore));
        return true;
    }

    /** How the push-in drive ended, or null while it runs. */
    private String flowerPushInEnd() {
        if (robot.intakeSubsystem.isFull()) return "ended: full";
        if (pathDone(DynamicAuto.ROCK_END_TOLERANCE_IN)) return "done";
        if (stalled()) return "stalled";
        if (stateTimer.milliseconds() >= DynamicAuto.FLOWER_PUSH_IN_TIMEOUT_MS) return "timed out (FLOWER_PUSH_IN_TIMEOUT_MS)";
        return null;
    }

    /** Push-in over (or cut short): log it, then finishIntake() (bar up, on). */
    private void endFlowerPushIn(String how) {
        lastPushIn = String.format("%s, %d -> %d artifacts, %d ms", how, pushInCountBefore,
                robot.intakeSubsystem.getArtifactCount(), nowMs() - pushInStartMs);
        log("FLOWER push-in end: " + lastPushIn + ", pose " + fmt(follower.pose()));
        finishIntake();
    }

    /** Bar up; back to the launch spot, or (0 artifacts) skip that launch: the next intake point or park. */
    private void finishIntake() {
        raiseBar();
        String done = intakeLabel();
        intakeIndex++;
        int count = robot.intakeSubsystem.getArtifactCount();
        if (mechanisms && count <= 0) {
            log("0 artifacts after the " + done + ": skipping the launch at " + launchPoint.label());
            afterLaunchPoint();
            return;
        }
        driveTo(poses.launch(launchPoint), 1.0);
        setState(State.DRIVE_TO_LAUNCH, "done at the " + done + ", back to " + launchPoint.label() + " with " + count + " artifacts");
    }

    // ================================================================ park

    private double parkWindowS() {
        return parkGoesThroughLane() ? DynamicAuto.PARK_WINDOW_THROUGH_S : DynamicAuto.PARK_WINDOW_S;
    }

    /** THROUGH chosen and the park pose is on the other half (RED_PARK_RIGHT is on the LEFT half: always, from our side). */
    private boolean parkGoesThroughLane() {
        if (poses == null) return !routeAround; // INIT display: the robot is always on the RIGHT side
        return !routeAround && sideOf(follower.pose()) != sideOf(poses.park(PARK_SIDE));
    }

    private String parkWindowLabel() {
        return parkGoesThroughLane() ? "PARK_WINDOW_THROUGH_S " + DynamicAuto.PARK_WINDOW_THROUGH_S
                : "PARK_WINDOW_S " + DynamicAuto.PARK_WINDOW_S;
    }

    private boolean parkTime() {
        return matchTimer.seconds() >= DynamicAuto.AUTO_LENGTH_S - parkWindowS();
    }

    /**
     * Why it can't launch soon (so park in the park window), or null if it can: artifacts left, a launch
     * still ahead, and not waiting at a CELL that is down / unconfirmed (a CELL check still pending counts as able).
     */
    private String noLaunchReason() {
        if (!mechanisms) return "mechanisms off";
        if (robot.intakeSubsystem.getArtifactCount() <= 0) return "no artifacts to launch";
        if (state == State.AT_LAUNCH) {
            if (atStart) {
                if (HiveState.getUpCell(alliance) != cell) return "at the start pose but the RIGHT CELL is down";
            } else if (cellChecked) {
                long last = HiveState.getLastUpdateMs(alliance);
                boolean fresh = last > 0 && last >= arrivedAtLaunchMs - DynamicAuto.TIP_READING_MAX_AGE_MS;
                boolean up = HiveState.getUpCell(alliance) == cell;
                if (!(fresh ? up : DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED && up)) {
                    return "at " + launchPoint.label() + " but the RIGHT CELL is " + (fresh ? "down" : "unconfirmed");
                }
            }
        }
        return null;
    }

    /** Park window with artifacts: cut an intake short and go launch. Returns true if it changed state. */
    private boolean hurryToLaunch() {
        switch (state) {
            case DRIVE_TO_INTAKE:
                log("park window with " + robot.intakeSubsystem.getArtifactCount() + " artifacts: skipping the "
                        + intakeLabel() + " to go launch");
                finishIntake();
                return true;
            case LOWER_BAR:
            case DRIVE_INTO_INTAKE:
            case INTAKING:
                log("park window with " + robot.intakeSubsystem.getArtifactCount() + " artifacts: cutting the "
                        + intakeLabel() + " short to go launch");
                leaveIntake();
                return true;
            case FLOWER_PUSH_IN:
            case FLOWER_PUSH_IN_HOLD:
                holdHere(follower.pose());
                followingPath = false;
                endFlowerPushIn("cut short by the park window (going to launch)");
                return true;
            default:
                return false;
        }
    }

    private void startPark(String reason) {
        parkStarted = true;
        atStart = false;
        if (state == State.FLOWER_PUSH_IN || state == State.FLOWER_PUSH_IN_HOLD) {
            lastPushIn = String.format("cut short by the park window (parking), %d -> %d artifacts, %d ms",
                    pushInCountBefore, robot.intakeSubsystem.getArtifactCount(), nowMs() - pushInStartMs);
            log("FLOWER push-in end: " + lastPushIn);
        }
        raiseBar();
        Pose here = follower.pose();
        Pose park = poses.park(PARK_SIDE);
        if (sideOf(here) != sideOf(park)) {
            String how = driveAcrossHive(park);
            setState(State.DRIVE_TO_PARK, "parking RIGHT from the " + sideOf(here) + " side, " + how + ": " + reason);
            return;
        }
        driveTo(park, 1.0);
        setState(State.DRIVE_TO_PARK, "parking RIGHT: " + reason);
    }

    private void raiseBar() {
        if (barDown) {
            robot.intakeBarSubsystem.raise();
            barDown = false;
        }
    }

    // ================================================================ paths

    private Side sideOf(Pose p) {
        return HiveCrossing.sideOf(poses, p);
    }

    /** DynamicAuto.driveAcrossHive: AROUND = spline through the two AROUND control points; THROUGH = the lane path. */
    private String driveAcrossHive(Pose target) {
        Pose here = follower.pose();
        if (routeAround) {
            Pose[] c = poses.hiveAroundControls(here);
            if (here.distance(target) < DynamicAuto.MIN_PATH_LENGTH_IN) {
                holdHere(target);
                followingPath = false;
                return "AROUND the HIVE (already there)";
            }
            Path path = Paths.curve(new Pose[] {here, c[0], c[1], target}).linear(here, target);
            DriveSubsystem.LongPathDecel decel = DriveSubsystem.longPathDecel(path, false); // AUTO_LONG_PATH_*
            path = decel.applyTo(path);
            follow(path, 1);
            log("  path spline (2 control points) " + fmt(here) + " -> " + fmt(target) + ", " + decel.label);
            return "AROUND the HIVE";
        }
        HiveCrossing.Through t = HiveCrossing.through(poses, here, target);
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

    /** Straight line from the current pose, heading turning linearly; speedFraction < 1 caps the speed. */
    private void driveTo(Pose target, double speedFraction) {
        Pose start = follower.pose();
        if (start.distance(target) < DynamicAuto.MIN_PATH_LENGTH_IN) {
            log("  already within " + DynamicAuto.MIN_PATH_LENGTH_IN + " in of " + fmt(target) + ": holding, no path");
            holdHere(target);
            followingPath = false;
            return;
        }
        Path path = Paths.line(start, target).linear(start, target);
        boolean limited = speedFraction > 0 && speedFraction < 1;
        if (limited) path = path.with(Constants.foresightConfig.maxPathSpeed.at(Math.min(speedFraction, DriveSubsystem.autoSpeedScale())));
        DriveSubsystem.LongPathDecel decel = DriveSubsystem.longPathDecel(path, limited); // AUTO_LONG_PATH_*
        path = decel.applyTo(path);
        follow(path, 1);
        log("  path line " + fmt(start) + " -> " + fmt(target) + String.format(", %.1f in", start.distance(target))
                + (limited ? String.format(", max %.2f of top speed", speedFraction) : "") + ", " + decel.label);
    }

    private void follow(Path path, int segments) {
        // HOLD_POSITION for every path, except the GARDEN drive-in (DynamicAuto.GARDEN_HOLD_AT_INTAKE).
        follower.holdEnd.set(DynamicAuto.HOLD_POSITION || gardenHoldNextPath);
        if (gardenHoldNextPath) log("  GARDEN drive-in: Pedro holds the intake pose at the end (GARDEN_HOLD_AT_INTAKE)");
        gardenHoldNextPath = false;
        follower.follow(path);
        followingPath = true;
        pathSegments = Math.max(1, segments);
        pathTimeoutMs = DynamicAuto.PATH_TIMEOUT_MS * pathSegments;
    }

    /** "Stay here": Pedro's hold with HOLD_POSITION, else stop with the motors braked. */
    private void holdHere(Pose p) {
        if (DynamicAuto.HOLD_POSITION) follower.hold(p);
        else follower.stop();
    }

    private boolean pathDone() {
        return pathDone(DynamicAuto.PATH_END_TOLERANCE_IN);
    }

    private boolean pathDone(double endToleranceIn) {
        if (!followingPath) return true;
        double t = stateTimer.milliseconds();
        if (t < DynamicAuto.PATH_MIN_MS) return false;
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

    /** Slower than STALL_SPEED_IN_PER_SEC for STALL_MS this state (after PATH_MIN_MS): stuck against the wall / FLOWER. */
    private boolean stalled() {
        double t = stateTimer.milliseconds();
        if (t < DynamicAuto.PATH_MIN_MS || follower.velocity().linSpeed() >= DynamicAuto.STALL_SPEED_IN_PER_SEC) {
            slowSinceMs = -1;
            return false;
        }
        if (slowSinceMs < 0) slowSinceMs = t;
        if (t - slowSinceMs < DynamicAuto.STALL_MS) return false;
        log("  stalled (under " + DynamicAuto.STALL_SPEED_IN_PER_SEC + " in/s for " + DynamicAuto.STALL_MS + " ms) in "
                + state + " after " + ms(stateTimer) + String.format(", %.1f in short", follower.remainingDistance())
                + ", pose " + fmt(follower.pose()));
        return true;
    }

    // ================================================================ telemetry / logging

    private static void dropSubsystemTelemetry(TelemetryManager panels) {
        if (!DynamicAuto.SHOW_TELEMETRY) panels.setLines(new ArrayList<>());
    }

    private void showStatus(TelemetryManager panels) {
        if (DynamicAuto.SHOW_TELEMETRY) {
            panels.addData("Time left (s)", String.format("%.1f", Math.max(0, DynamicAuto.AUTO_LENGTH_S - matchTimer.seconds())));
            panels.addData("Park window (s)", String.format("%.1f", parkWindowS()));
            panels.addData("State", state + ": " + status);
            panels.addData("Launches", launchesDone + " (spot " + launchPoint.label() + ")");
            panels.addData("Up CELL (Limelight)", side(HiveState.getUpCell(alliance)));
            panels.addData("Artifacts", robot.intakeSubsystem.getArtifactCount());
            panels.addData("Last FLOWER push-in", lastPushIn);
        }
        panels.update(telemetry);
    }

    private void setState(State next, String why) {
        log(state + " -> " + next + ": " + why + " | pose " + fmt(follower.pose()) + ", "
                + robot.intakeSubsystem.getArtifactCount() + " artifacts, up CELL " + side(HiveState.getUpCell(alliance)));
        state = next;
        status = why;
        loggedStatus = why;
        stateTimer.reset();
        slowSinceMs = -1;
        turnStartMs = 0;
    }

    /** Status inside a state (what it's waiting for); logged only when it changes. */
    private void setStatus(String s) {
        status = s;
        if (!s.equals(loggedStatus)) {
            log("  " + state + ": " + s);
            loggedStatus = s;
        }
    }

    /** The launcher's vision correction, or null (drive-only mode). */
    private TurretVisionCorrection visionCorrection() {
        return robot.launchReadinessCommand == null ? null : robot.launchReadinessCommand.getVisionCorrection();
    }

    private void log(String msg) {
        Log.i(TAG, String.format("[%5.2fs] %s", matchTimer.seconds(), msg));
    }

    /** A physical CELL as the driver's LEFT / RIGHT. */
    private Side side(HiveCell c) {
        return Side.of(c, alliance == AllianceColors.RED);
    }

    private static String fmt(Pose p) {
        return String.format("(%.1f, %.1f, %.0f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static String ms(ElapsedTime t) {
        return String.format("%.0f ms", t.milliseconds());
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    // ================================================================ INIT input (either gamepad, edge-triggered)

    private final boolean[] triggerWasDown = new boolean[2];
    private int stickWasDir = 0;

    private boolean triggerPressed(boolean left) {
        boolean down = (left ? Math.max(gamepad1.left_trigger, gamepad2.left_trigger)
                : Math.max(gamepad1.right_trigger, gamepad2.right_trigger)) > 0.5;
        int i = left ? 0 : 1;
        boolean pressed = down && !triggerWasDown[i];
        triggerWasDown[i] = down;
        return pressed;
    }

    /** Left stick flick on either gamepad: +1 up, -1 down, else 0. */
    private int stickSteps() {
        double y = Math.abs(gamepad1.left_stick_y) >= Math.abs(gamepad2.left_stick_y) ? gamepad1.left_stick_y : gamepad2.left_stick_y;
        int dir = y < -0.5 ? 1 : y > 0.5 ? -1 : 0; // stick y is negative when pushed up
        int step = dir != stickWasDir ? dir : 0;
        stickWasDir = dir;
        return step;
    }
}
