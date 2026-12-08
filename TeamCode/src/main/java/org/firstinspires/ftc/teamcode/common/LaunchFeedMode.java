package org.firstinspires.ftc.teamcode.common;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.commands.LaunchBallsCommand;

/**
 * Launch feed modes the operator picks during a match (gamepad 2 dpad right cycles them, 2026-12-07).
 * All three use the tuned shot table RPM and P; they only change how the transfer feeds:
 *  - STANDARD: transfer at STANDARD_TRANSFER_POWER (1.0), no first-ball boost, no RPM gate.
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

    public enum Mode { STANDARD, RPM_GATED, SLOW }

    public static boolean ENABLED = true;
    public static Mode DEFAULT_MODE = Mode.STANDARD;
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
        mode = DEFAULT_MODE;
    }

    /** Operator dpad right: STANDARD -> RPM_GATED -> SLOW -> STANDARD, with a banner and a log line. */
    public static void cycle() {
        if (!ENABLED) return;
        Mode[] all = Mode.values();
        mode = all[(mode.ordinal() + 1) % all.length];
        Log.i("LaunchFeedMode", "operator switched to " + mode);
        DriverBanner.show("FEED: " + mode, describe(), mode == Mode.STANDARD ? "#00E676" : mode == Mode.RPM_GATED ? "#40C4FF" : "#FFD740");
    }

    /** For the Driver Station line. */
    public static String status() {
        return ENABLED ? mode + " (" + describe() + ")" : "OFF (LaunchFeedMode.ENABLED)";
    }

    private static String describe() {
        switch (mode) {
            case RPM_GATED: return "transfer stops until the flywheel recovers";
            case SLOW: return String.format(java.util.Locale.US, "transfer %.2f, first ball %.2f", SLOW_TRANSFER_POWER, SLOW_BOOST_POWER);
            default: return String.format(java.util.Locale.US, "transfer %.2f", STANDARD_TRANSFER_POWER);
        }
    }

    // ---------------------------------------------------------------- what LaunchBallsCommand / SmartIntakeCommand use

    /** RPM-gated feed on? Mode when ENABLED, else LaunchBallsCommand.RPM_GATED_FEED_ENABLED. */
    public static boolean rpmGatedFeed() {
        return ENABLED ? mode == Mode.RPM_GATED : LaunchBallsCommand.RPM_GATED_FEED_ENABLED;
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

    /** Launch transfer power replacing the shot table's, or NaN to use SHOT_TRANSFER_POWERS (feature off / RPM_GATED). */
    public static double transferPowerOverride() {
        if (!ENABLED) return Double.NaN;
        switch (mode) {
            case STANDARD: return STANDARD_TRANSFER_POWER;
            case SLOW: return SLOW_TRANSFER_POWER;
            default: return Double.NaN;
        }
    }
}
