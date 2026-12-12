package org.firstinspires.ftc.teamcode.common;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.commands.LaunchBallsCommand;
import org.firstinspires.ftc.teamcode.commands.LaunchReadinessCommand;

/**
 * Launch feed modes. Picked with DEFAULT_MODE (Panels) for the whole OpMode; the operator dpad right binding
 * that cycled them (2026-12-07) was removed on 2026-12-11, cycle() is kept but nothing calls it.
 * All four use the tuned shot table RPM and P; they only change how the transfer feeds:
 *  - INDEXED (disabled since 2026-12-11, INDEXED_AVAILABLE false: never selected, code kept): one ball at a time (LaunchBallsCommand.INDEXED_*): the transfer feeds
 *    at INDEXED_FEED_POWER, brakes as soon as the ball has gone into the flywheel (flywheel dip seen) and the next
 *    one is at sensor 4, and releases that one once the slower flywheel motor is back within
 *    INDEXED_RESUME_TOLERANCE_RPM and INDEXED_MIN_GAP_MS have passed (at most INDEXED_MAX_WAIT_MS). No stop after
 *    the last ball. Every ball meets a recovered flywheel; a 4-ball burst (first to last contact) takes ~0.8 s instead of ~0.3-0.45 s.
 *  - STANDARD: transfer at the shot row's LaunchReadinessCommand.SHOT_TRANSFER_POWERS (STANDARD_USES_SHOT_TABLE,
 *    since 2026-12-10, frozen with the shot latch while the gate is open; else STANDARD_TRANSFER_POWER), no
 *    first-ball boost, no RPM gate.
 *  - RPM_GATED: the RPM-gated feed (LaunchBallsCommand.GATED_*: stop when a ball pulls the flywheel
 *    down, resume once it has recovered).
 *  - SLOW: transfer at SLOW_TRANSFER_POWER (0.6) with the first ball at SLOW_BOOST_POWER (0.75), and
 *    the stall guard on (SLOW_STALL_GUARD: back to the boost power if the slow transfer jams).
 * The pre-stack and everything else stay as configured in LaunchBallsCommand.
 *
 * ENABLED = false turns the whole feature off: the button does nothing and LaunchBallsCommand /
 * SmartIntakeCommand use their own flags (RPM_GATED_FEED_ENABLED, FIRST_BALL_BOOST_ENABLED,
 * BOOST_POWER) and the shot table's SHOT_TRANSFER_POWERS exactly as before. Every match starts in
 * DEFAULT_MODE (Incredibot.initTeleop / initAuto call reset()). LaunchBallsCommand latches the mode at
 * the press, so a change mid-launch applies from the next launch.
 */
@Configurable
public final class LaunchFeedMode {

    public enum Mode { STANDARD, RPM_GATED, SLOW, INDEXED }

    public static boolean ENABLED = true;
    /** STANDARD (INDEXED was the default for part of 2026-12-11). */
    public static Mode DEFAULT_MODE = Mode.STANDARD;
    /**
     * false (2026-12-11) = INDEXED is disabled: the dpad cycle skips it, a DEFAULT_MODE of INDEXED starts in STANDARD,
     * and indexedFeed() is false. true = selectable again.
     */
    public static boolean INDEXED_AVAILABLE = false;
    /**
     * STANDARD feeds at the shot row's power, LaunchReadinessCommand.SHOT_TRANSFER_POWERS (2026-12-10; that table's
     * comment says how to tune it): SmartIntakeCommand reads it every loop, and LATCH_SHOT_DURING_LAUNCH freezes it
     * from the gate opening. false = STANDARD_TRANSFER_POWER for every distance (the old behavior; before this
     * no mode read SHOT_TRANSFER_POWERS, so FlywheelTuner's RT / LT edits did nothing).
     */
    public static boolean STANDARD_USES_SHOT_TABLE = true;
    /** STANDARD's power when STANDARD_USES_SHOT_TABLE is off (or the shot table is empty). */
    public static double STANDARD_TRANSFER_POWER = 1.0;
    public static double SLOW_TRANSFER_POWER = 0.6;
    public static double SLOW_BOOST_POWER = 0.75;
    public static boolean SLOW_STALL_GUARD = true;

    private static volatile Mode mode = Mode.STANDARD;
    /** Transfer power latched at the last launch press (NaN = use the shot table). */
    private static volatile double latchedTransferPower = Double.NaN;

    private LaunchFeedMode() {}

    public static Mode get() {
        return mode;
    }

    /** Start of every OpMode: back to DEFAULT_MODE. */
    public static void reset() {
        mode = DEFAULT_MODE == Mode.INDEXED && !INDEXED_AVAILABLE ? Mode.STANDARD : DEFAULT_MODE;
    }

    /** Not bound to any button since 2026-12-11 (was operator dpad right): STANDARD -> RPM_GATED -> SLOW (-> INDEXED if INDEXED_AVAILABLE) -> STANDARD, with a banner and a log line. */
    public static void cycle() {
        if (!ENABLED) return;
        Mode[] all = Mode.values();
        do {
            mode = all[(mode.ordinal() + 1) % all.length];
        } while (mode == Mode.INDEXED && !INDEXED_AVAILABLE);
        Log.i("LaunchFeedMode", "operator switched to " + mode);
        DriverBanner.show("FEED: " + mode, describe(), mode == Mode.STANDARD ? "#00E676" : mode == Mode.RPM_GATED ? "#40C4FF"
                : mode == Mode.INDEXED ? "#E040FB" : "#FFD740");
    }

    /** For the Driver Station line. */
    public static String status() {
        return ENABLED ? mode + " (" + describe() + ")" : "OFF (LaunchFeedMode.ENABLED)";
    }

    private static String describe() {
        switch (mode) {
            case RPM_GATED: return "transfer stops until the flywheel recovers";
            case INDEXED: return "one ball at a time, next one waits at sensor 4 for the flywheel";
            case SLOW: return String.format(java.util.Locale.US, "transfer %.2f, first ball %.2f", SLOW_TRANSFER_POWER, SLOW_BOOST_POWER);
            default: return standardUsesShotTable() ? "transfer by shot row (SHOT_TRANSFER_POWERS)"
                    : String.format(java.util.Locale.US, "transfer %.2f", STANDARD_TRANSFER_POWER);
        }
    }

    private static boolean standardUsesShotTable() {
        return STANDARD_USES_SHOT_TABLE && LaunchReadinessCommand.SHOT_TRANSFER_POWERS.length > 0;
    }

    // ---------------------------------------------------------------- what LaunchBallsCommand / SmartIntakeCommand use

    /** RPM-gated feed on? Mode when ENABLED, else LaunchBallsCommand.RPM_GATED_FEED_ENABLED. */
    public static boolean rpmGatedFeed() {
        return ENABLED ? mode == Mode.RPM_GATED : LaunchBallsCommand.RPM_GATED_FEED_ENABLED;
    }

    /** Indexed feed on? Mode when ENABLED, else LaunchBallsCommand.INDEXED_FEED_ENABLED. */
    public static boolean indexedFeed() {
        if (!INDEXED_AVAILABLE) return false;
        return ENABLED ? mode == Mode.INDEXED : LaunchBallsCommand.INDEXED_FEED_ENABLED;
    }

    /** First-ball boost on? Mode when ENABLED, else LaunchBallsCommand.FIRST_BALL_BOOST_ENABLED. */
    public static boolean firstBallBoost() {
        return ENABLED ? mode == Mode.SLOW : LaunchBallsCommand.FIRST_BALL_BOOST_ENABLED;
    }

    /** Stall guard on? SLOW: SLOW_STALL_GUARD; STANDARD / RPM_GATED: off; feature off: LaunchBallsCommand.STALL_GUARD_ENABLED. */
    public static boolean stallGuard() {
        return ENABLED ? mode == Mode.SLOW && SLOW_STALL_GUARD : LaunchBallsCommand.STALL_GUARD_ENABLED;
    }

    /** First-ball boost power. */
    public static double boostPower() {
        return ENABLED && mode == Mode.SLOW ? SLOW_BOOST_POWER : LaunchBallsCommand.BOOST_POWER;
    }

    /** LaunchBallsCommand.initialize(): latches this launch's transfer power. */
    public static void latchForLaunch() {
        latchedTransferPower = transferPowerOverride();
    }

    /** SmartIntakeCommand while launching: the latched power, or NaN to use SHOT_TRANSFER_POWERS. */
    public static double launchTransferPower() {
        return ENABLED ? latchedTransferPower : Double.NaN;
    }

    /**
     * Launch transfer power replacing the shot table's, or NaN to use SHOT_TRANSFER_POWERS (feature off / RPM_GATED).
     * INDEXED: LaunchBallsCommand.INDEXED_FEED_POWER (NaN there = the shot row's). LaunchBallsCommand sets the indexed
     * feed's power through the transfer override anyway; this is for SmartIntakeCommand's fallback and the log.
     */
    public static double transferPowerOverride() {
        if (!ENABLED) return Double.NaN;
        switch (mode) {
            case STANDARD: return standardUsesShotTable() ? Double.NaN : STANDARD_TRANSFER_POWER; // NaN = the shot row's power (SmartIntakeCommand)
            case SLOW: return SLOW_TRANSFER_POWER;
            case INDEXED: return LaunchBallsCommand.INDEXED_FEED_POWER; // NaN = the shot row's
            default: return Double.NaN;
        }
    }

}
