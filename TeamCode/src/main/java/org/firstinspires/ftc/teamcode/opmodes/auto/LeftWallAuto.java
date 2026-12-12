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

/**
 * Fixed autonomous from the driver's LEFT wall (red: the wall opposite the audience). Poses are the red-frame Poses values,
 * rotated 180 deg for blue like everything else:
 *  1. Start at RED_START_FAR_WALL (the driver's LEFT), drive to RED_LAUNCH_FAR_CELL_2 (LEFT spot 2)
 *     and wait there until the Limelight sees the LEFT CELL up (it starts down), then
 *     HIVE_UP_SETTLE_MS more from the moment it was seen coming up (the HIVE still tipping).
 *  2. Launch the 4 preloads.
 *  3. Intake at RED_LEFT_FLOWER (approach, bar down if SIDE_FLOWER_NEEDS_BAR, in at the drive-in
 *     speed, until full or FLOWER_WAIT_MS, back out, push back in DynamicAuto.FLOWER_PUSH_IN_IN with
 *     the bar down so the ball trapped behind the bar gets pulled in (not when full), bar up).
 *  4. Back to the launch spot; if the CELL is still up (a Limelight reading from after arriving or
 *     up to TIP_READING_MAX_AGE_MS before), launch again.
 *  5. Park at RED_PARK_LEFT (currently the same values as LEFT spot 3, partly in the LOADING ZONE).
 * Whenever it can't launch (the CELL never comes up, it tipped back down, nothing was picked up)
 * it parks instead. In the last PARK_WINDOW_S it parks unless it is launching or on its way to
 * launch with artifacts (an intake is cut short then).
 *
 * INIT: operator gamepad (gamepad 2) B = RED, X = BLUE. Nothing moves until START.
 *
 * LeftWallAutoNoFlower runs steps 1, 2 and 5 only (wait for the CELL, launch the preloads, park).
 *
 * Timing, speed and TIP-check settings are shared with DynamicAuto (its public static fields),
 * except HIVE_UP_SETTLE_MS (this class, left wall autos only).
 * Logged with the OpMode's class name as the tag.
 */
@Configurable
@Autonomous(name = "LeftWallAuto", group = "Autonomous", preselectTeleOp = "IncredibotsMecanumDrive")
public class LeftWallAuto extends LinearOpMode {

    /**
     * Wait after the tip-up (2026-12-12): the Limelight often sees the LEFT CELL's tags while the HIVE
     * is still tipping up, and the launch started before the CELL was all the way up. Once HiveState
     * sees the CELL change from down to up, no launch starts until this long after that moment
     * (HiveState.getUpCellChangedAtMs: the timer runs from the TIP, not from the robot's arrival, so a
     * TIP seen while driving counts; it starts again if the CELL goes down meanwhile). No wait when no
     * change was seen, or the TIP was longer ago (the second launch after the FLOWER). Then the launch
     * starts at once (DynamicAuto.WAIT_BEFORE_LAUNCH true: the launcher / settle / vision-correction checks
     * run during it and READY_TIMEOUT_MS counts from its end). In the
     * park window a CELL still settling counts as "can't launch soon" (park). Both left wall autos
     * (HiveUpSettle); DynamicAuto and Right3Tip don't use it. 0 = off.
     */
    public static long HIVE_UP_SETTLE_MS = 1500;

    /** Log tag: the OpMode's class name (LeftWallAuto / LeftWallAutoNoFlower). */
    private final String tag = getClass().getSimpleName();

    /** Whether to intake at the LEFT FLOWER and launch a second time. LeftWallAutoNoFlower: false. */
    protected boolean intakeAtFlower() {
        return true;
    }

    private int plannedLaunches() {
        return intakeAtFlower() ? 2 : 1;
    }

    private enum State {
        DRIVE_TO_LAUNCH, WAIT_FOR_UP, LAUNCHING,
        DRIVE_TO_INTAKE, LOWER_BAR, DRIVE_INTO_INTAKE, INTAKING, BACK_OUT_OF_INTAKE,
        FLOWER_PUSH_IN, FLOWER_PUSH_IN_HOLD,
        DRIVE_BACK_TO_LAUNCH, CHECK_CELL,
        DRIVE_TO_PARK, DONE
    }

    private static final IntakePoint INTAKE = IntakePoint.LEFT_FLOWER;

    private Incredibot robot;
    private LimelightHealth llHealth;
    private Follower follower;
    private Poses poses;
    private boolean mechanisms;
    private AllianceColors alliance = AllianceColors.RED;
    /** The CELL we launch into: the one that starts down. */
    private HiveCell cell;
    private LaunchPoint launchPoint;

    private State state = State.DONE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean followingPath = false;
    private final SettleCheck settle = new SettleCheck();
    /** Wait for the Limelight aim correction before a launch (TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO). */
    private final TurretVisionCorrection.LaunchWait correctionWait = new TurretVisionCorrection.LaunchWait();
    /** No launch until HIVE_UP_SETTLE_MS after the CELL is seen coming up (a TIP). */
    private final HiveUpSettle hiveSettle = new HiveUpSettle();
    private boolean barDown = false;
    private boolean parkStarted = false;
    private boolean parkHoldReleased = false;
    /** stateTimer time the robot became slower than STALL_SPEED_IN_PER_SEC this state, or -1. */
    private double slowSinceMs = -1;
    /** FLOWER push-in: artifact count and nowMs() at its start, and how the last one went (DS). */
    private int pushInCountBefore = 0;
    private long pushInStartMs = 0;
    private String lastPushIn = "-";
    private int launchesDone = 0;
    private long cellUpSinceMs = -1;
    private long arrivedAtLaunchMs = 0;
    private LaunchBallsCommand launchCommand;
    private String status = "";
    private String loggedStatus = "";
    private HiveCell loggedUpCell = null;

    @Override
    public void runOpMode() {
        DriveSubsystem.resetAutoPathLimits(); // as DynamicAuto: no limits left over from an earlier auto
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        robot = new Incredibot(hardwareMap, panels);
        llHealth = new LimelightHealth(robot.limelightSubsystem);
        follower = robot.driveSubsystem.getFollower();
        mechanisms = !Incredibot.DRIVE_ONLY_MODE;

        while (opModeInInit()) {
            if (gamepad2.bWasPressed()) alliance = AllianceColors.RED;
            if (gamepad2.xWasPressed()) alliance = AllianceColors.BLUE;
            CommandScheduler.getInstance().run(); // subsystem periodic() only; nothing moves
            dropSubsystemTelemetry(panels);
            panels.addLine("=== " + tag + " ===");
            panels.addLine(llHealth.line(alliance)); // follows the alliance choice
            if (!mechanisms) panels.addLine("DRIVE_ONLY_MODE: paths only, no launching or bar");
            panels.addData("Alliance (operator B red / X blue)", alliance);
            panels.addLine("Start LEFT wall, wait for the LEFT CELL to be up, launch from LEFT spot 2,");
            panels.addLine((intakeAtFlower() ? "intake at the LEFT FLOWER, launch again, " : "")
                    + "park LEFT");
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

    // ================================================================ start

    private void beginMatch() {
        boolean red = alliance == AllianceColors.RED;
        CrossOpModeStorage.allianceColor = alliance; // aiming, and TeleOp afterwards
        poses = new Poses(red);

        robot.initialize(Incredibot.OpModeType.AUTO, null, null); // preload count 4, HiveState reset
        follower.holdEnd.set(DynamicAuto.HOLD_POSITION); // false (default): path ends stop with the motors braked
        if (mechanisms) robot.intakeBarSubsystem.raise();

        // The driver's LEFT: start RED_START_FAR_WALL, launch RED_LAUNCH_FAR_CELL_2 into the LEFT CELL
        // (down at the start), park RED_PARK_LEFT (rotated for blue).
        launchPoint = LaunchPoint.LEFT_SPOT_2;
        cell = launchPoint.cell(red);
        LaunchTargets.setForcedCell(cell);

        Pose start = poses.start(Side.LEFT);
        robot.odometrySubsystem.resetPose(start.x(), start.y(), Math.toDegrees(start.heading()));

        matchTimer.reset();
        loggedUpCell = HiveState.getUpCell(alliance);
        log("START " + alliance + ", start pose " + fmt(start) + ", up CELL " + loggedUpCell
                + ", launching into the " + side(cell) + " CELL from " + fmt(poses.launch(launchPoint))
                + ", mechanisms " + (mechanisms ? "on" : "off (DRIVE_ONLY_MODE)")
                + ", " + DriveSubsystem.autoPathLimitsLabel());
        log("Limelight at START: " + llHealth.logLine(alliance));
        driveTo(poses.launch(launchPoint), 1.0);
        setState(State.DRIVE_TO_LAUNCH, "to " + launchPoint.label() + " to wait for the " + side(cell) + " CELL");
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
                startPark("park window, " + reason);
                return;
            }
            if (hurryToLaunch()) return;
        }

        switch (state) {
            case DRIVE_TO_LAUNCH:
                if (pathDone()) setState(State.WAIT_FOR_UP, "at " + launchPoint.label() + ", waiting for the "
                        + side(cell) + " CELL to be up");
                break;

            case WAIT_FOR_UP:
                observeHiveSettle();
                if (!mechanisms) {
                    startPark("DRIVE_ONLY_MODE: no launching");
                } else if (HiveState.getUpCell(alliance) == cell) {
                    tryLaunch();
                } else {
                    cellUpSinceMs = -1;
                    setStatus(side(cell) + " CELL is down (up CELL " + side(HiveState.getUpCell(alliance)) + "), waiting");
                }
                break;

            case LAUNCHING:
                if (!launchCommand.isScheduled()) {
                    robot.applyLaunchRelocalizeNow(); // before the next path is built from follower.pose()
                    launchesDone++;
                    log("launch " + launchesDone + " finished after " + ms(stateTimer) + ", "
                            + robot.intakeSubsystem.getArtifactCount() + " artifacts left");
                    if (launchesDone >= plannedLaunches()) startPark("all " + plannedLaunches() + " launch(es) done");
                    else if (parkTime()) startPark("park window reached during the launch");
                    else driveToIntake();
                }
                break;

            case DRIVE_TO_INTAKE:
                if (pathDone()) {
                    if (mechanisms && INTAKE.needsBar()) {
                        robot.intakeBarSubsystem.lower();
                        barDown = true;
                        setState(State.LOWER_BAR, "at approach, lowering the bar");
                    } else {
                        driveIntoIntake();
                    }
                }
                break;

            case LOWER_BAR:
                if (robot.intakeBarSubsystem.isAtTarget() || stateTimer.milliseconds() >= DynamicAuto.BAR_LOWER_TIMEOUT_MS) {
                    log("bar " + (robot.intakeBarSubsystem.isAtTarget() ? "down" : "lower timed out") + " after " + ms(stateTimer));
                    driveIntoIntake();
                }
                break;

            case DRIVE_INTO_INTAKE:
                // A full count while still driving in ends the drive-in: INTAKING sees full on the next
                // loop and leaves straight away (it used to push on until the path ended).
                if (robot.intakeSubsystem.isFull()) {
                    log("full (" + robot.intakeSubsystem.getArtifactCount() + ") while driving into the FLOWER");
                    setState(State.INTAKING, "full during the drive-in: leaving the FLOWER");
                } else if (pathDone() || stalled()) setState(State.INTAKING, "at the FLOWER, intaking up to "
                        + DynamicAuto.FLOWER_WAIT_MS + " ms (" + robot.intakeSubsystem.getArtifactCount() + " artifacts)");
                break;

            case INTAKING:
                // Move on as soon as the count reads full: the intake's run-on keeps pulling the last one in.
                if (robot.intakeSubsystem.isFull() || stateTimer.milliseconds() >= DynamicAuto.FLOWER_WAIT_MS) {
                    log("intake done: " + (robot.intakeSubsystem.isFull() ? "full" : "FLOWER_WAIT_MS over")
                            + " after " + ms(stateTimer) + ", " + robot.intakeSubsystem.getArtifactCount() + " artifacts");
                    leaveIntake();
                }
                break;

            case BACK_OUT_OF_INTAKE:
                if (pathDone(DynamicAuto.BACK_OUT_END_TOLERANCE_IN)) {
                    if (startFlowerPushIn()) break; // push the ball trapped behind the bar in first
                    raiseBar();
                    driveBackToLaunch();
                }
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

            case DRIVE_BACK_TO_LAUNCH:
                if (pathDone()) {
                    arrivedAtLaunchMs = nowMs();
                    cellUpSinceMs = -1;
                    setState(State.CHECK_CELL, "back at " + launchPoint.label() + ", checking the " + side(cell) + " CELL");
                }
                break;

            case CHECK_CELL:
                updateCheckCell();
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
                if (parkStarted && !parkHoldReleased && DynamicAuto.RELEASE_HOLD_AFTER_PARK
                        && (!follower.isBusy() || stateTimer.milliseconds() >= DynamicAuto.PARK_RELEASE_MS)) {
                    follower.manual(0, 0, 0);
                    parkHoldReleased = true;
                    log("parked: hold released (zero power, brake) | pose " + fmt(follower.pose()));
                }
                break;
        }
    }

    /** Back at the launch spot: launch only if a recent Limelight reading says the CELL is still up. */
    private void updateCheckCell() {
        observeHiveSettle();
        if (robot.intakeSubsystem.getArtifactCount() <= 0) {
            startPark("nothing picked up: no second launch");
            return;
        }
        if (stateTimer.milliseconds() < DynamicAuto.TIP_CHECK_MS) {
            setStatus("looking at the HIVE (TIP_CHECK_MS " + DynamicAuto.TIP_CHECK_MS + ")");
            return;
        }
        long lastReadingMs = HiveState.getLastUpdateMs(alliance);
        boolean fresh = lastReadingMs > 0 && lastReadingMs >= arrivedAtLaunchMs - DynamicAuto.TIP_READING_MAX_AGE_MS;
        if (!fresh && stateTimer.milliseconds() < DynamicAuto.TIP_CHECK_TIMEOUT_MS) {
            setStatus("no recent Limelight reading of our HIVE, waiting (TIP_CHECK_TIMEOUT_MS "
                    + DynamicAuto.TIP_CHECK_TIMEOUT_MS + ")");
            return;
        }
        boolean up = HiveState.getUpCell(alliance) == cell;
        if (!fresh) {
            Log.w(tag, String.format("[%5.2fs] CELL check UNCONFIRMED: no recent Limelight reading, %s",
                    matchTimer.seconds(), DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED && up
                            ? "launching anyway (LAUNCH_IF_TIP_UNCONFIRMED)" : "not launching"));
            if (!DynamicAuto.LAUNCH_IF_TIP_UNCONFIRMED) up = false;
        }
        if (up) {
            tryLaunch();
        } else {
            startPark(side(cell) + " CELL is down (or unconfirmed): can't launch again");
        }
    }

    /** Log the HIVE_UP_SETTLE_MS wait's start / cancel / done. */
    private void observeHiveSettle() {
        String line = hiveSettle.observe(alliance, cell, nowMs());
        if (line != null) log(line);
    }

    /**
     * CELL is up: launch once the HIVE has settled after tipping up (HIVE_UP_SETTLE_MS). Then at once, as
     * TeleOp's RB (LaunchBallsCommand waits for the flywheel / turret). DynamicAuto.WAIT_BEFORE_LAUNCH: once
     * the launcher is also ready, or READY_TIMEOUT_MS after the CELL was seen up / the settle ended (later
     * of the two) anyway.
     */
    private void tryLaunch() {
        if (!DynamicAuto.WAIT_BEFORE_LAUNCH) {
            if (HiveUpSettle.settling(alliance, cell, nowMs())) {
                status = side(cell) + " " + HiveUpSettle.status(alliance, cell, nowMs());
                return;
            }
            startLaunch(robot.launchSubsystem.isReadyToLaunch());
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
        // The HIVE settle wait blocks the launch outright (READY_TIMEOUT_MS can't cut it short) and
        // READY_TIMEOUT_MS counts from its end; the checks above keep running meanwhile.
        if (HiveUpSettle.settling(alliance, cell, nowMs())) {
            // DS only (the ms count changes every loop): the start / cancel / done lines are logged by observeHiveSettle().
            status = side(cell) + " " + HiveUpSettle.status(alliance, cell, nowMs());
            return;
        }
        long readyFromMs = HiveUpSettle.readyClockStartMs(cellUpSinceMs, alliance, cell);
        if (!correctionDone && nowMs() - readyFromMs < DynamicAuto.READY_TIMEOUT_MS) {
            setStatus(side(cell) + " CELL is up, " + (!ready ? "waiting for launcher" + (robot.launchReadinessCommand == null ? ""
                    : " (" + robot.launchReadinessCommand.getNotReadyReason() + ")")
                    : !settled ? "launcher ready, waiting for the robot to settle (" + settle.describe(nowMs()) + ")"
                    : "launcher ready, " + correctionWait.status(visionCorrection(), nowMs())));
            return;
        }
        log("  settle: " + settle.describe(nowMs()));
        log("  vision correction wait: " + correctionWait.outcome(nowMs()));
        startLaunch(ready);
    }

    private void startLaunch(boolean ready) {
        launchCommand = DynamicAuto.newLaunchCommand(robot);
        launchCommand.schedule();
        setState(State.LAUNCHING, "launch " + (launchesDone + 1) + ": " + side(cell) + " CELL is up, "
                + DynamicAuto.launcherNote(robot, ready));
    }

    private void driveToIntake() {
        driveTo(poses.intakeApproach(INTAKE), 1.0);
        setState(State.DRIVE_TO_INTAKE, "to the " + INTAKE.label(alliance == AllianceColors.RED) + " approach");
    }

    private void driveIntoIntake() {
        driveTo(poses.intake(INTAKE), DynamicAuto.INTAKE_DRIVE_IN_SPEED_FRACTION);
        setState(State.DRIVE_INTO_INTAKE, "driving in at " + DynamicAuto.INTAKE_DRIVE_IN_SPEED_FRACTION + " speed");
    }

    /** Done intaking: back straight out first if the bar is down, else straight to the launch spot. */
    private void leaveIntake() {
        if (barDown) {
            driveTo(poses.intakeApproach(INTAKE), 1.0);
            setState(State.BACK_OUT_OF_INTAKE, "bar is down: backing out to the approach pose");
        } else {
            driveBackToLaunch();
        }
    }

    /** DynamicAuto.FLOWER_PUSH_IN_*: after the bar-down back-out, drive back in a little so the bar pushes the trapped ball in. */
    private boolean startFlowerPushIn() {
        String skip = DynamicAuto.flowerPushInSkipReason(barDown, robot.intakeSubsystem.isFull(), parkTime());
        if (skip != null) {
            lastPushIn = "skipped (" + skip + ")";
            log("FLOWER push-in skipped: " + skip);
            return false;
        }
        pushInCountBefore = robot.intakeSubsystem.getArtifactCount();
        pushInStartMs = nowMs();
        Pose target = DynamicAuto.flowerPushInTarget(follower.pose(), poses.intakeApproach(INTAKE), poses.intake(INTAKE));
        log(String.format("FLOWER push-in start: %.1f in forward at %.2f speed, bar down, intake running, %d artifacts",
                DynamicAuto.FLOWER_PUSH_IN_IN, DynamicAuto.FLOWER_PUSH_IN_SPEED_FRACTION, pushInCountBefore));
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

    /** Push-in over (or cut short): log it, bar up, back to the launch spot. */
    private void endFlowerPushIn(String how) {
        lastPushIn = String.format("%s, %d -> %d artifacts, %d ms", how, pushInCountBefore,
                robot.intakeSubsystem.getArtifactCount(), nowMs() - pushInStartMs);
        log("FLOWER push-in end: " + lastPushIn + ", pose " + fmt(follower.pose()));
        raiseBar();
        driveBackToLaunch();
    }

    private void driveBackToLaunch() {
        driveTo(poses.launch(launchPoint), 1.0);
        setState(State.DRIVE_BACK_TO_LAUNCH, "back to " + launchPoint.label() + " with "
                + robot.intakeSubsystem.getArtifactCount() + " artifacts");
    }

    // ================================================================ park

    private boolean parkTime() {
        return matchTimer.seconds() >= DynamicAuto.AUTO_LENGTH_S - DynamicAuto.PARK_WINDOW_S;
    }

    /** Why it can't launch soon (park now), or null if it can. */
    private String noLaunchReason() {
        if (!mechanisms) return "mechanisms off";
        if (launchesDone >= plannedLaunches()) return "all launches done";
        if (robot.intakeSubsystem.getArtifactCount() <= 0) return "no artifacts to launch";
        if ((state == State.WAIT_FOR_UP || state == State.CHECK_CELL) && HiveState.getUpCell(alliance) != cell) {
            return side(cell) + " CELL is down";
        }
        if ((state == State.WAIT_FOR_UP || state == State.CHECK_CELL) && HiveUpSettle.settling(alliance, cell, nowMs())) {
            return side(cell) + " CELL is still settling after tipping up (HIVE_UP_SETTLE_MS)";
        }
        return null;
    }

    /** Park window with artifacts: cut the intake short and go launch. Returns true if it changed state. */
    private boolean hurryToLaunch() {
        switch (state) {
            case DRIVE_TO_INTAKE:
                log("park window: skipping the intake to go launch");
                driveBackToLaunch();
                return true;
            case LOWER_BAR:
            case DRIVE_INTO_INTAKE:
            case INTAKING:
                log("park window: cutting the intake short to go launch");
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
        if (state == State.FLOWER_PUSH_IN || state == State.FLOWER_PUSH_IN_HOLD) {
            lastPushIn = String.format("cut short by the park window (parking), %d -> %d artifacts, %d ms",
                    pushInCountBefore, robot.intakeSubsystem.getArtifactCount(), nowMs() - pushInStartMs);
            log("FLOWER push-in end: " + lastPushIn);
        }
        raiseBar();
        driveTo(poses.park(Side.LEFT), 1.0);
        setState(State.DRIVE_TO_PARK, "parking LEFT: " + reason);
    }

    private void raiseBar() {
        if (barDown) {
            robot.intakeBarSubsystem.raise();
            barDown = false;
        }
    }

    // ================================================================ paths

    /** "Stay here": Pedro's hold with DynamicAuto.HOLD_POSITION, else stop with the motors braked (the default). */
    private void holdHere(Pose p) {
        if (DynamicAuto.HOLD_POSITION) follower.hold(p);
        else follower.stop();
    }

    /** Straight line from the current pose, heading turning linearly; speedFraction < 1 caps the speed. */
    private void driveTo(Pose target, double speedFraction) {
        Pose start = follower.pose();
        if (start.distance(target) < DynamicAuto.MIN_PATH_LENGTH_IN) {
            holdHere(target);
            followingPath = false;
            return;
        }
        Path path = Paths.line(start, target).linear(start, target);
        boolean limited = speedFraction > 0 && speedFraction < 1;
        if (limited) path = path.with(Constants.foresightConfig.maxPathSpeed.at(Math.min(speedFraction, DriveSubsystem.autoSpeedScale())));
        DriveSubsystem.LongPathDecel decel = DriveSubsystem.longPathDecel(path, limited); // AUTO_LONG_PATH_*
        path = decel.applyTo(path);
        follower.follow(path);
        followingPath = true;
        log("  path line " + fmt(start) + " -> " + fmt(target) + String.format(", %.1f in", start.distance(target))
                + (limited ? String.format(", max %.2f of top speed", speedFraction) : "") + ", " + decel.label);
    }

    private boolean pathDone() {
        return pathDone(DynamicAuto.PATH_END_TOLERANCE_IN);
    }

    private boolean pathDone(double endToleranceIn) {
        if (!followingPath) return true;
        double t = stateTimer.milliseconds();
        if (t < DynamicAuto.PATH_MIN_MS) return false;
        if (!follower.isBusy() || follower.remainingDistance() < endToleranceIn) {
            log("  path done in " + ms(stateTimer) + ", pose " + fmt(follower.pose()));
            return true;
        }
        if (t > DynamicAuto.PATH_TIMEOUT_MS) {
            Log.w(tag, String.format("[%5.2fs]   PATH TIMEOUT in %s, %.1f in short, pose %s",
                    matchTimer.seconds(), state, follower.remainingDistance(), fmt(follower.pose())));
            return true;
        }
        return false;
    }

    // ================================================================ telemetry / logging

    private static void dropSubsystemTelemetry(TelemetryManager panels) {
        if (!DynamicAuto.SHOW_TELEMETRY) panels.setLines(new ArrayList<>());
    }

    private void showStatus(TelemetryManager panels) {
        if (DynamicAuto.SHOW_TELEMETRY) {
            panels.addData("Time left (s)", String.format("%.1f", Math.max(0, DynamicAuto.AUTO_LENGTH_S - matchTimer.seconds())));
            panels.addData("State", state + ": " + status);
            panels.addData("Up CELL (Limelight)", side(HiveState.getUpCell(alliance)));
            panels.addData("Artifacts", robot.intakeSubsystem.getArtifactCount());
            panels.addData("Last FLOWER push-in", lastPushIn);
        }
        panels.update(telemetry);
    }

    /**
     * True once the robot has been slower than DynamicAuto.STALL_SPEED_IN_PER_SEC for STALL_MS this
     * state (after PATH_MIN_MS): stuck against the wall or a FLOWER.
     */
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

    private void setState(State next, String why) {
        log(state + " -> " + next + ": " + why + " | pose " + fmt(follower.pose()) + ", "
                + robot.intakeSubsystem.getArtifactCount() + " artifacts, up CELL " + side(HiveState.getUpCell(alliance)));
        state = next;
        status = why;
        loggedStatus = why;
        stateTimer.reset();
        slowSinceMs = -1;
    }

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
        Log.i(tag, String.format("[%5.2fs] %s", matchTimer.seconds(), msg));
    }

    /** A physical CELL (HiveState / LaunchTargets) as the driver's LEFT / RIGHT. */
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
}
