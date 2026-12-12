package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.commands.LaunchBallsCommand;
import org.firstinspires.ftc.teamcode.common.DebugTelemetry;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.common.CrossOpModeStorage;
import org.firstinspires.ftc.teamcode.common.TurretTracker;

@Configurable
public class LaunchSubsystem extends SubsystemBase {
//
    private final MotorEx leftLaunchMotor;
    private final MotorEx rightLaunchMotor;

    private final SimpleServo turretServo;
    /** Optional (null = not in the robot configuration, e.g. after the 2026-12 rebuild): the light is skipped. */
    private final SimpleServo alignmentIndicatorLight;

    /** Flywheel counts as "at speed" within this many RPM of the target. */
    public static double TARGET_RPM_TOLERANCE = 40; // 2026-12-10 (was 50, briefly 30), matches LaunchBallsCommand.STEADY_TOLERANCE_RPM
    private static final double TURRET_POSITION_TOLERANCE = 0.05;

    // ------------------------------------------------------------------ flywheel control
    // Gains act on ticks/sec error (GoBILDA BARE, 28 CPR). Power is in [0, 1].
    //
    // Two sources of gains:
    //  - FLYWHEEL_* below: the single set used by updateFlywheel(rpm) (no distance), i.e. what
    //    FlywheelTuner edits live.
    //  - The GAIN_TABLE_* arrays: one row per launch distance, used by updateFlywheel(rpm, distance)
    //    from LaunchReadinessCommand. Tune each row with FlywheelTuner at that distance's RPM, then
    //    copy the FLYWHEEL_* values it shows into that row.
    public static double FLYWHEEL_P = 0.015; // FlywheelBenchTuner 2026-11-20, after adding 2 flywheel weights
    public static double FLYWHEEL_I = 0.0;
    public static double FLYWHEEL_D = 0.0;
    /** Static friction: power needed to just start turning. */
    public static double FLYWHEEL_KS = 0.0798839; // FlywheelBenchTuner 2026-12-10: two-point Back fit over 1400-1900 RPM, ~5 RPM under target (was 0.124)
    /** Power per tick/sec needed to hold a speed, measured at NOMINAL_VOLTAGE. */
    public static double FLYWHEEL_KV = 0.0004404570; // FlywheelBenchTuner 2026-12-10, same fit (was 0.00040234)

    /**
     * Gain table, indexed by distance (inches, turret axis to CELL, like LaunchReadinessCommand.SHOT_DISTANCES_IN).
     * All arrays are rows of the same table: same length, GAIN_TABLE_DISTANCES_IN sorted ascending. Between rows
     * each gain is linearly interpolated; outside the table the nearest end row is used (gains are not
     * extrapolated). The shot table and this table are looked up separately, so they don't have to match, but
     * FlywheelTuner only edits a gain row within ROW_SNAP_IN of the robot, so each shot row has its own gain row.
     */
    public static boolean USE_GAIN_TABLE = true;
    // The 6 rows 51.1 .. 86.0 in were retuned 2026-12-10 with FlywheelTuner after the kS / kV refit, at (60, 8), (41.875, 8), (28.6, 8),
    // (12, 12), (114.9, 8), (132, 12), heading 90 (red frame, robot center). Rows 2 and 4 (60 / 75 in) were added
    // 2026-12-10 for the ballistic-model shot rows. Rows 32 / 37 / 42 / 47.1 (2026-12-11, the close shots) are seeded
    // with the 51.1 row's P (what they used before), not tuned yet. Rows 80.5 / 90 (2026-12-11) use the 75 / 86 rows'
    // P (kept after tuning the RPM there).
    public static double[] GAIN_TABLE_DISTANCES_IN = {32.0, 37.0, 42.0, 46.2, 51.1, 54.2, 60.0, 67.3, 75.0, 80.5, 86.0, 90.0};
    public static double[] GAIN_TABLE_P  = {0.0015, 0.0015, 0.0015, 0.0015, 0.0015, 0.0015, 0.00125, 0.00132, 0.002, 0.002, 0.0035, 0.0035}; // FlywheelTuner 2026-12-10 after the kS / kV refit (was 0.002 / 0.002 / 0.0025 / 0.0035 at the 4 old rows)
    public static double[] GAIN_TABLE_I  = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    public static double[] GAIN_TABLE_D  = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    public static double[] GAIN_TABLE_KS = {0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839, 0.0798839}; // 2026-12-10 bench fit 1400-1900 RPM (was 0.124)
    public static double[] GAIN_TABLE_KV = {0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027, 0.0004845027}; // 2026-12-12: +10% (was 0.0004404570, the 2026-12-10 bench fit): the flywheel integral settled at +9..+14% feedforward trim with the new hood, so the first launch of each auto waited READY_TIMEOUT_MS while the trim built up from 0

    /**
     * "Double P" (idea from Stealth Robotics' Shooter, 2026-12-06): while the gate is open (a launch,
     * set by LaunchBallsCommand) the row's P is multiplied by this, so the flywheel fights the
     * per-ball dips harder without a stiff, jittery P between launches. 1.0 = off.
     */
    public static double SHOOTING_P_MULTIPLIER = 10.25; // 2026-12-11, FlywheelTuner (was 1.0)
    private volatile boolean shooting = false;

    /**
     * LaunchBallsCommand: true from the gate opening to the end of the launch (SHOOTING_P_MULTIPLIER; the flywheel
     * integral is held, not integrated, meanwhile). The gate opening logs the integral once (tag LaunchShot).
     */
    public void setShooting(boolean on) {
        if (on && !shooting) {
            android.util.Log.i("LaunchShot", String.format(java.util.Locale.US,
                    "flywheel I %+.3f power (FF trim %+.1f%%)%s", lastIntegralPower, ffTrim * 100.0,
                    FLYWHEEL_I_ENABLED && integralAllowed ? "" : " [I off]"));
        }
        shooting = on;
    }

    // ------------------------------------------------------------------ flywheel integral (2026-12-11)
    // With FF + P only (I = 0) the wheel idled 9-37 RPM (mean ~25) below target before the gate opened (logs of
    // 2026-12-11 14:04-14:19): feedforward ~0.02-0.04 power short, varying with the voltage. This removes it.
    //
    // Form: a MULTIPLICATIVE feedforward trim. power = ff * (1 + ffTrim) + P * error, where ff is the (voltage
    // compensated) kS + kV feedforward. The offset is mostly a constant fraction of the feedforward (kV / voltage
    // error), so storing it as a fraction carries over to a new target (a new spot, a jump of any size) without
    // a reset: at 1450 RPM a +6% trim is ~+0.023 power, at 1900 RPM ~+0.028. It is integrated as power:
    // d(ffTrim * ff)/dt = FLYWHEEL_KI * error, so FLYWHEEL_KI is in power per RPM per second at any target.
    //
    // Integrates only when: FLYWHEEL_I_ENABLED, target > 0, not shooting (gate open), not in bang-bang, not
    // feedforward-only (FlywheelTuner auto kV), |error| < FLYWHEEL_I_ZONE_RPM (two-motor average), at least
    // FLYWHEEL_I_SETTLE_MS since the last bang-bang / shooting / feedforward-only / controller gap (the
    // bang-bang hand-off overshoot and the burst recovery don't wind it), and the output isn't saturated in the
    // error's direction. Held (applied, frozen) otherwise, so it's still there for the next launch.
    // Clamped to +-FLYWHEEL_I_MAX_POWER of power (anti-windup). Reset only by a new LaunchSubsystem (every OpMode
    // start), resetFlywheelIntegral() and FlywheelTuner's auto kV (see setFeedforwardOnly).
    //
    // Gain: the raw two-motor-average error, time-weighted (not the steady window's mean: that adds ~75 ms of lag
    // to the loop, and the integrator already averages the 21.4 RPM steps; one step moves the power by
    // ~0.0004 per loop). Model from the logs: kV 0.00044 / tps -> ~4870 RPM per unit power, ~1.1 s mechanical time
    // constant, P 0.0015 / tps (0.0007 / RPM) -> loop gain ~3.4. PI is critically damped at KI ~0.0009; 0.0008
    // (zeta ~1.07, a bit overdamped against the ~50 ms reading lag) closes a 25 RPM offset in ~1 s from scratch.
    // Rows with a higher P (0.0035 at 86-90 in) close slower but have about half the offset.
    public static boolean FLYWHEEL_I_ENABLED = false; // off by default (user, 2026-12-12); turn on in Panels to compare
    /** Power per RPM of error per second (see above). */
    public static double FLYWHEEL_KI = 0.0008;
    /** Integrates only within this many RPM of the target (two-motor average). */
    public static double FLYWHEEL_I_ZONE_RPM = 60;
    /** Largest power the integral may add or remove. */
    public static double FLYWHEEL_I_MAX_POWER = 0.08;
    /** Wait this long after bang-bang / a launch / feedforward-only before integrating again. */
    public static long FLYWHEEL_I_SETTLE_MS = 250;

    /** The integral, as a fraction of the feedforward. */
    private double ffTrim = 0;
    private String integralState = "off";
    /** Power the integral added on the last control step. */
    private double lastIntegralPower = 0;
    /** Last time (ms) the integral was blocked by bang-bang / shooting / feedforward-only, or the controller resumed. */
    private long integralBlockedMs = 0;
    private long lastIntegralStepNs = 0;
    /** Per instance (FlywheelBenchTuner turns it off: it tunes feedforward). */
    private boolean integralAllowed = true;

    /** Power the flywheel integral added on the last control step (0 when off). */
    public double getFlywheelIntegralPower() {
        return lastIntegralPower;
    }

    /** The flywheel integral as a fraction of the feedforward (+0.06 = feedforward 6% higher). */
    /** What the flywheel integral did on the last control step: integrating / held (why) / off. For tuning telemetry. */
    public String getFlywheelIntegralState() {
        return integralState;
    }

    public double getFlywheelFeedforwardTrim() {
        return ffTrim;
    }

    public void resetFlywheelIntegral() {
        ffTrim = 0;
        lastIntegralPower = 0;
    }

    /** Test OpModes only: false = no integral on this instance (held at 0). FLYWHEEL_I_ENABLED still applies. */
    public void setFlywheelIntegralAllowed(boolean allowed) {
        if (!allowed) resetFlywheelIntegral();
        integralAllowed = allowed;
    }

    public boolean isShooting() {
        return shooting;
    }

    /** Run full power while more than this far below target (fast spin-up and shot recovery). */
    public static boolean FLYWHEEL_BANG_BANG_ENABLED = true;
    public static double FLYWHEEL_BANG_BANG_THRESHOLD_RPM = 150;

    /** Scale feedforward by NOMINAL_VOLTAGE / battery voltage so kV holds as the battery sags. */
    public static boolean FLYWHEEL_VOLTAGE_COMPENSATION = true;
    /** Battery voltage kS/kV were tuned at. */
    public static double NOMINAL_VOLTAGE = 12.0;
    /** Voltage reads are slow hub calls (not bulk cached), so sample at this interval. */
    public static long VOLTAGE_SAMPLE_MS = 250;
    /**
     * Moving average over this many voltage samples (2026-12-12). 1 = off (each sample used as is, the old behavior).
     * E.g. VOLTAGE_SAMPLE_MS 100 with 4 samples: a 0.4 s average, so a reading taken right in a burst's sag doesn't
     * set the feedforward for the next 250 ms on its own.
     */
    public static int VOLTAGE_AVERAGE_SAMPLES = 1;
    /**
     * Hub whose voltage sensor is used (2026-12-12): the one the launch motors are on (biobuzz.xml: Control Hub ports
     * 0 / 1). Before, the first sensor in the hardware map was used, which turned out to be the Expansion Hub's.
     * Falls back to the first sensor if this name isn't found. Read at construction (OpMode start).
     */
    public static String VOLTAGE_SENSOR_HUB = "Control Hub";

    private volatile double targetRPM;
    private volatile double targetTurretPos;
    private volatile boolean shotSolutionReady = true;
    /** Turret settle estimate from LaunchReadinessCommand (servos give no feedback); true when nothing reports it. */
    private volatile boolean turretSettled = true;
    private volatile boolean shotPossible = true;

    public static double ROBOT_NOT_ALIGNED_TO_SHOOT_LIGHT = 0.3;    //RED
    public static double ROBOT_ALIGNED_TO_SHOOT_LIGHT = 0.5;    //GREEN
    public static double ROBOT_ALIGNMENT_NOT_POSSIBLE_LIGHT = 0;

    /**
     * Turret rotation axis relative to the robot center (the odometry / Pedro pose), inches (forward,
     * left). Measured 2026-12-06: 3.62 in behind the center, centered side to side. The ball leaves from
     * here, so LaunchReadinessCommand aims and picks the shot distance from this point
     * (AIM_FROM_TURRET_AXIS); the turret-mounted Limelight uses it too.
     */
    public static double TURRET_AXIS_FORWARD_IN = -3.62;
    public static double TURRET_AXIS_LEFT_IN = 0.0;

    // Usable servo range. 2026-12-10: 0.3 .. 0.7 (was 0.22 .. 1.0) so the turret wiring isn't wound around: about
    // +-95 deg from straight ahead with TURRET_SCALING_FACTOR 1.111. Every setTurretPosition() call is clamped to it.
    public static double TURRET_MIN = 0.3; // 2026-12-10 wiring limit (0.22 from 2026-12-09, 0.4 from 2026-12-08, 0.2 before)
    public static double TURRET_MID = 0.5;
    public static double TURRET_MAX = 0.7; // 2026-12-10 wiring limit (1.0 from 2026-12-09, 0.6 from 2026-12-08)

    /*
     * MECHANICAL CALCULATION:
     * Ratio: 82 teeth (Turret) / 24 teeth (Servo) = 3.417
     * Servo: GoBILDA 5-Turn = 1800 degrees of total travel (0.0 to 1.0)
     *
     * Formula:
     * (TargetDegrees * Ratio) / TotalServoRange
     */
    public static double GEAR_RATIO = 82.0 / 24.0;
    // Servo's rated travel. Usable travel is limited by TURRET_MIN..TURRET_MAX; the hub's default
    // pulse range shortens it further (see LaunchReadinessCommand.TURRET_SCALING_FACTOR).
    public static double TOTAL_SERVO_RANGE = 1800;

    private final PIDController flywheelPID = new PIDController(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D);
    private SimpleMotorFeedforward flywheelFF = new SimpleMotorFeedforward(FLYWHEEL_KS, FLYWHEEL_KV);
    private double ffKs = FLYWHEEL_KS;
    private double ffKv = FLYWHEEL_KV;
    private double activeP = FLYWHEEL_P, activeI = FLYWHEEL_I, activeD = FLYWHEEL_D;

    private final VoltageSensor batteryVoltageSensor;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private long lastVoltageSampleMs = 0;
    private final double[] voltageSamples = new double[16];
    private int voltageSampleCount = 0, voltageSampleNext = 0;

    private double lastFlywheelPower = 0;
    private boolean inBangBang = false;

    /**
     * Flywheel speeds (ticks/s) read ONCE per control step (2026-12-10). With AUTO bulk caching every repeat read
     * of a motor's velocity in the same loop triggers another hub read, and before this each loop read it up to
     * ~19 times (controller, readiness, LaunchBallsCommand, logs, telemetry), each caller seeing a different sample.
     * runFlywheel() refreshes the pair; every getter returns it. A getter refreshes it itself only when it is older
     * than VELOCITY_CACHE_MAX_AGE_MS (controller not running, e.g. FlywheelEncoderTest).
     */
    private double cachedLeftTps = 0, cachedRightTps = 0;
    private long cachedVelocityNs = 0;
    private static final long VELOCITY_CACHE_MAX_AGE_MS = 40;

    /**
     * FlywheelTuner's averaged auto kV (2026-12-10): while true the controller runs feedforward only (no P, no
     * bang-bang), so the measured speed shows feedforward's own error. Set and cleared by FlywheelTuner only.
     */
    private boolean feedforwardOnly = false;
    /** See trackSteady(). */
    private long flywheelSteadySinceMs = -1;
    private long lastSteadyCheckMs = 0;
    /**
     * Steady window (2026-12-11): the last LaunchBallsCommand.STEADY_MS of readings, each the two-motor average's
     * error from the target at that moment (so a slowly changing target doesn't reset it) and |left - right|.
     * Cleared in bang-bang, with no target, and when the target jumps by more than the tolerance.
     */
    private static final int STEADY_WINDOW_MAX = 64;
    private final long[] steadyWinMs = new long[STEADY_WINDOW_MAX];
    private final double[] steadyWinErr = new double[STEADY_WINDOW_MAX];
    private final double[] steadyWinMismatch = new double[STEADY_WINDOW_MAX];
    private int steadyWinStart = 0, steadyWinCount = 0;
    private long steadyWindowSinceMs = -1; // first reading of the current unbroken window
    private double steadyWinLastTarget = Double.NaN;

    /** Turret lock: see setLaunchReadinessLock(). */
    private boolean isLaunchReadinessLocked = false; // unlocked by default again (2026-11-18): auto-aim from the start

    public static boolean SKIP_FLYWHEEL = false;

    /** Non-finite input already logged (once per bad stretch, reset by the next good value). */
    private boolean loggedBadTargetRpm = false, loggedBadPower = false, loggedBadTurret = false;

    private TelemetryManager telemetry;

    public LaunchSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;

        // 2026-12-12: the two launch motors' power + encoder cables were swapped between ports 0 and 1 (to see whether
        // the low speed reading follows the cable or the motor), so "leftLaunchMotor" now drives the physically right
        // motor and the inversion moved with it (was: left inverted, right not).
        leftLaunchMotor = new MotorEx(hardwareMap, "leftLaunchMotor", Motor.GoBILDA.BARE);
        leftLaunchMotor.setRunMode(Motor.RunMode.RawPower);

        rightLaunchMotor = new MotorEx(hardwareMap, "rightLaunchMotor", Motor.GoBILDA.BARE);
        rightLaunchMotor.setRunMode(Motor.RunMode.RawPower);
        rightLaunchMotor.setInverted(true);

        turretServo = new SimpleServo(hardwareMap, "turretServo", 0, 1800);
        if (hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, "alignmentIndicatorLight") != null) {
            alignmentIndicatorLight = new SimpleServo(hardwareMap, "alignmentIndicatorLight", 0, 270);
        } else {
            alignmentIndicatorLight = null;
            android.util.Log.i("LaunchSubsystem", "no alignmentIndicatorLight in the configuration: alignment light off");
        }

        VoltageSensor named = hardwareMap.tryGet(VoltageSensor.class, VOLTAGE_SENSOR_HUB);
        batteryVoltageSensor = named != null ? named
                : hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        String sensorName = batteryVoltageSensor == null ? "none"
                : named != null ? VOLTAGE_SENSOR_HUB
                : hardwareMap.getNamesOf(batteryVoltageSensor).isEmpty() ? "?" : hardwareMap.getNamesOf(batteryVoltageSensor).iterator().next();
        android.util.Log.i("LaunchSubsystem", String.format(java.util.Locale.US,
                "voltage compensation sensor: %s%s, %.2f V | VOLTAGE_SAMPLE_MS %d, VOLTAGE_AVERAGE_SAMPLES %d",
                sensorName, named == null && batteryVoltageSensor != null ? " (" + VOLTAGE_SENSOR_HUB + " not found: first sensor)" : "",
                batteryVoltageSensor == null ? Double.NaN : batteryVoltageSensor.getVoltage(),
                VOLTAGE_SAMPLE_MS, VOLTAGE_AVERAGE_SAMPLES));
    }

    /**
     * Turret lock. When locked, LaunchReadinessCommand moves the turret to TURRET_MID and keeps it
     * there instead of tracking. Everything else keeps running live: target selection, flywheel RPM
     * for the current distance, and shot validity. Readiness ignores turret aim while locked
     * (fully manual turret: aim by turning the robot).
     */
    public void setLaunchReadinessLock(boolean locked) {
        this.isLaunchReadinessLocked = locked;
    }

    public boolean isLaunchReadinessLocked() {
        return isLaunchReadinessLocked;
    }

    /**
     * Runs one step of flywheel control. Call EVERY loop; the flywheel only reacts when this runs.
     *  - Far below target (more than FLYWHEEL_BANG_BANG_THRESHOLD_RPM): full power. This is what
     *    makes spin-up and recovery after a shot fast.
     *  - Near target: feedforward (voltage compensated, times the flywheel integral's trim, FLYWHEEL_I_*) + PID
     *    holds the speed.
     *  - Power is limited to [0, 1]: the flywheel coasts down instead of being braked in reverse.
     * Uses the single FLYWHEEL_* gain set (FlywheelTuner).
     */
    public void updateFlywheel(double targetRPM) {
        applyGains(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_KS, FLYWHEEL_KV);
        runFlywheel(targetRPM);
    }

    /**
     * Same as updateFlywheel(rpm), but gains come from the GAIN_TABLE_* row(s) for this distance to
     * the goal. Falls back to the FLYWHEEL_* set when USE_GAIN_TABLE is off or the table is empty.
     */
    public void updateFlywheel(double targetRPM, double distanceIn) {
        int n = gainTableRows();
        if (!USE_GAIN_TABLE || n == 0) {
            updateFlywheel(targetRPM);
            return;
        }
        applyGains(
                interpolate(GAIN_TABLE_P, distanceIn, n),
                interpolate(GAIN_TABLE_I, distanceIn, n),
                interpolate(GAIN_TABLE_D, distanceIn, n),
                interpolate(GAIN_TABLE_KS, distanceIn, n),
                interpolate(GAIN_TABLE_KV, distanceIn, n));
        runFlywheel(targetRPM);
    }

    /**
     * Same controller as updateFlywheel(rpm), with gains passed in instead of read from FLYWHEEL_*
     * or the gain table. For test OpModes that must freeze a gain set for a trial without editing the shared static
     * tuning values. Match code doesn't call this.
     */
    public void updateFlywheelWithGains(double targetRPM, double p, double i, double d, double ks, double kv) {
        applyGains(p, i, d, ks, kv);
        runFlywheel(targetRPM);
    }

    /** Usable rows: the shortest of the GAIN_TABLE_* arrays (a mismatch shows up in telemetry). */
    private static int gainTableRows() {
        return Math.min(GAIN_TABLE_DISTANCES_IN.length,
                Math.min(Math.min(GAIN_TABLE_P.length, GAIN_TABLE_I.length),
                        Math.min(GAIN_TABLE_D.length, Math.min(GAIN_TABLE_KS.length, GAIN_TABLE_KV.length))));
    }

    /** Linear interpolation of one gain column over distance, clamped to the end rows. */
    private static double interpolate(double[] values, double distanceIn, int n) {
        double[] d = GAIN_TABLE_DISTANCES_IN;
        if (n == 1 || distanceIn <= d[0]) return values[0];
        for (int i = 1; i < n; i++) {
            if (distanceIn <= d[i]) {
                double span = d[i] - d[i - 1];
                double t = span > 0 ? (distanceIn - d[i - 1]) / span : 1.0;
                return values[i - 1] + t * (values[i] - values[i - 1]);
            }
        }
        return values[n - 1];
    }

    private void runFlywheel(double targetRPM) {
        // Defensive (2026-12-11): a NaN / infinite target (bad pose upstream, a bad table value) keeps the previous one.
        if (!Double.isFinite(targetRPM)) {
            double keep = Double.isFinite(this.targetRPM) ? this.targetRPM : 0;
            if (!loggedBadTargetRpm) {
                loggedBadTargetRpm = true;
                android.util.Log.w("LaunchSubsystem", "non-finite flywheel target RPM " + targetRPM + ": keeping " + keep);
            }
            targetRPM = keep;
        } else {
            loggedBadTargetRpm = false;
        }
        this.targetRPM = targetRPM;

        if (targetRPM <= 0) {
            flywheelPID.reset();
            inBangBang = false;
            lastIntegralPower = 0; // the flywheel integral itself is kept for the next spin-up
            clearSteadyWindow();
            setFlywheelPower(0);
            return;
        }

        double targetTPS = rpmToTps(targetRPM);
        readVelocities(); // the one hub read of the flywheel speed this loop
        double leftTPS = cachedLeftTps;
        double rightTPS = cachedRightTps;
        double currentTPS = (leftTPS + rightTPS) / 2.0;
        double errorRPM = targetRPM - tpsToRpm(currentTPS);

        long nowNs = System.nanoTime();
        double stepS = (nowNs - lastIntegralStepNs) / 1e9;
        lastIntegralStepNs = nowNs;
        boolean integralOn = FLYWHEEL_I_ENABLED && integralAllowed;
        if (!integralOn) lastIntegralPower = 0;
        integralState = !integralOn ? "off" : "held";

        double power;
        if (feedforwardOnly) {
            inBangBang = false;
            flywheelPID.reset();
            lastIntegralPower = 0; // pure feedforward (auto kV)
            integralState = "off (feedforward only)";
            integralBlockedMs = nowNs / 1_000_000L;
            power = flywheelFF.calculate(targetTPS);
            if (FLYWHEEL_VOLTAGE_COMPENSATION) power *= NOMINAL_VOLTAGE / getBatteryVoltage();
        } else if (FLYWHEEL_BANG_BANG_ENABLED && errorRPM > FLYWHEEL_BANG_BANG_THRESHOLD_RPM) {
            inBangBang = true;
            flywheelPID.reset(); // don't let I wind up while saturated
            integralBlockedMs = nowNs / 1_000_000L; // flywheel integral held
            if (integralOn) integralState = "held (bang-bang)";
            power = 1.0;
        } else {
            inBangBang = false;
            double ff = flywheelFF.calculate(targetTPS);
            if (FLYWHEEL_VOLTAGE_COMPENSATION) {
                ff *= NOMINAL_VOLTAGE / getBatteryVoltage();
            }
            double pid = flywheelPID.calculate(currentTPS, targetTPS);
            double iPower = 0;
            if (integralOn && ff > 0.01) {
                double maxTrim = FLYWHEEL_I_MAX_POWER / ff;
                long nowMs = nowNs / 1_000_000L;
                if (shooting || stepS > 0.2) integralBlockedMs = nowMs; // held while the gate is open / after a gap
                double unclamped = ff * (1.0 + ffTrim) + pid;
                boolean saturated = (unclamped >= 1.0 && errorRPM > 0) || (unclamped <= 0.0 && errorRPM < 0);
                if (shooting) integralState = "held (shooting)";
                else if (nowMs - integralBlockedMs < FLYWHEEL_I_SETTLE_MS) integralState = "held (settling)";
                else if (Math.abs(errorRPM) >= FLYWHEEL_I_ZONE_RPM) integralState = "held (outside I zone)";
                else if (saturated) integralState = "held (power saturated)";
                if (nowMs - integralBlockedMs >= FLYWHEEL_I_SETTLE_MS && Math.abs(errorRPM) < FLYWHEEL_I_ZONE_RPM
                        && !saturated && stepS > 0) {
                    ffTrim += FLYWHEEL_KI * errorRPM * Math.min(stepS, 0.05) / ff;
                    integralState = "integrating";
                }
                ffTrim = Math.max(-maxTrim, Math.min(maxTrim, ffTrim)); // anti-windup (also if I_MAX_POWER was lowered)
                iPower = ff * ffTrim;
            }
            lastIntegralPower = iPower;
            power = ff + iPower + pid;
        }

        setFlywheelPower(Math.max(0.0, Math.min(1.0, power)));
        trackSteady(tpsToRpm(leftTPS), tpsToRpm(rightTPS));
    }

    /** Reads both flywheel motor velocities from the hub into the cache. */
    private void readVelocities() {
        cachedLeftTps = leftLaunchMotor.getVelocity();
        cachedRightTps = rightLaunchMotor.getVelocity();
        cachedVelocityNs = System.nanoTime();
    }

    /** Refreshes the cache only if the controller hasn't this loop (older than VELOCITY_CACHE_MAX_AGE_MS). */
    private void ensureFreshVelocities() {
        if ((System.nanoTime() - cachedVelocityNs) / 1_000_000L > VELOCITY_CACHE_MAX_AGE_MS) readVelocities();
    }

    /**
     * FlywheelTuner only: feedforward-only control (no P, no bang-bang, no flywheel integral) while measuring kV.
     * Both switches reset the integral: on, so the measurement is pure feedforward; off, because kV was just
     * rescaled and the old trim would correct an error that is gone.
     */
    public void setFeedforwardOnly(boolean on) {
        if (on != feedforwardOnly) resetFlywheelIntegral();
        feedforwardOnly = on;
    }

    public boolean isFeedforwardOnly() {
        return feedforwardOnly;
    }

    /**
     * Keeps track, every control update, of how long both flywheel motors have been within
     * LaunchBallsCommand.STEADY_TOLERANCE_RPM of the target and out of bang-bang, so a launch press
     * on an already-steady flywheel doesn't have to wait STEADY_MS again.
     */
    private void trackSteady(double leftRpm, double rightRpm) {
        long now = System.nanoTime() / 1_000_000L;
        double tol = LaunchBallsCommand.STEADY_TOLERANCE_RPM;
        boolean gap = now - lastSteadyCheckMs > 200; // controller wasn't running: old readings don't count
        lastSteadyCheckMs = now;
        if (gap) clearSteadyWindow();
        if (!LaunchBallsCommand.STEADY_USE_WINDOW_AVERAGE) {
            // Old rule: every single reading of both motors within the tolerance.
            boolean steady = !inBangBang && Math.abs(leftRpm - targetRPM) <= tol && Math.abs(rightRpm - targetRPM) <= tol;
            if (!steady) flywheelSteadySinceMs = -1;
            else if (flywheelSteadySinceMs < 0) flywheelSteadySinceMs = now;
            return;
        }
        boolean targetJump = !Double.isNaN(steadyWinLastTarget) && Math.abs(targetRPM - steadyWinLastTarget) > tol;
        steadyWinLastTarget = targetRPM;
        if (inBangBang || targetRPM <= 0 || targetJump) {
            clearSteadyWindow();
            return;
        }
        addSteadyReading(now, (leftRpm + rightRpm) / 2.0 - targetRPM, Math.abs(leftRpm - rightRpm));
        if (steadyWindowSinceMs < 0) steadyWindowSinceMs = now;
        boolean steady = now - steadyWindowSinceMs >= LaunchBallsCommand.STEADY_MS && steadyWindowPasses(now);
        if (!steady) flywheelSteadySinceMs = -1;
        else if (flywheelSteadySinceMs < 0) flywheelSteadySinceMs = now;
    }

    private void clearSteadyWindow() {
        steadyWinStart = 0;
        steadyWinCount = 0;
        steadyWindowSinceMs = -1;
        flywheelSteadySinceMs = -1;
    }

    private void addSteadyReading(long now, double err, double mismatch) {
        if (steadyWinCount == STEADY_WINDOW_MAX) { // full: drop the oldest
            steadyWinStart = (steadyWinStart + 1) % STEADY_WINDOW_MAX;
            steadyWinCount--;
        }
        int i = (steadyWinStart + steadyWinCount) % STEADY_WINDOW_MAX;
        steadyWinMs[i] = now;
        steadyWinErr[i] = err;
        steadyWinMismatch[i] = mismatch;
        steadyWinCount++;
        // keep only the last STEADY_MS
        while (steadyWinCount > 1 && now - steadyWinMs[steadyWinStart] > LaunchBallsCommand.STEADY_MS) {
            steadyWinStart = (steadyWinStart + 1) % STEADY_WINDOW_MAX;
            steadyWinCount--;
        }
    }

    /**
     * The window's readings: mean error within STEADY_TOLERANCE_RPM, no single reading more than
     * STEADY_MAX_SAMPLE_ERROR_FACTOR x the tolerance off (a real dip or overshoot still blocks), and the two motors
     * never more than STEADY_MAX_MOTOR_MISMATCH_RPM apart.
     */
    private boolean steadyWindowPasses(long now) {
        if (steadyWinCount == 0 || now - lastSteadyCheckMs > 200) return false;
        double tol = LaunchBallsCommand.STEADY_TOLERANCE_RPM;
        double maxSample = tol * LaunchBallsCommand.STEADY_MAX_SAMPLE_ERROR_FACTOR;
        double sum = 0;
        for (int k = 0; k < steadyWinCount; k++) {
            int i = (steadyWinStart + k) % STEADY_WINDOW_MAX;
            if (Math.abs(steadyWinErr[i]) > maxSample) return false;
            if (steadyWinMismatch[i] > LaunchBallsCommand.STEADY_MAX_MOTOR_MISMATCH_RPM) return false;
            sum += steadyWinErr[i];
        }
        return Math.abs(sum / steadyWinCount) <= tol;
    }

    /** Mean error (two-motor average minus target, RPM) over the steady window, or NaN if it is empty / stale. */
    public double getSteadyWindowMeanError() {
        long now = System.nanoTime() / 1_000_000L;
        if (steadyWinCount == 0 || now - lastSteadyCheckMs > 200) return Double.NaN;
        double sum = 0;
        for (int k = 0; k < steadyWinCount; k++) sum += steadyWinErr[(steadyWinStart + k) % STEADY_WINDOW_MAX];
        return sum / steadyWinCount;
    }

    /** Readings in the steady window. */
    public int getSteadyWindowCount() {
        return steadyWinCount;
    }

    /** True once the flywheel has been steady (see trackSteady) for the whole STEADY_MS window. */
    public boolean isFlywheelSteady() {
        return getFlywheelSteadySinceMs() >= 0;
    }

    /**
     * Since when (System.nanoTime() in ms) the flywheel has been steady, or -1: not steady, or the
     * controller hasn't run in the last 200 ms (then the caller must time it itself).
     */
    public long getFlywheelSteadySinceMs() {
        long now = System.nanoTime() / 1_000_000L;
        return now - lastSteadyCheckMs > 200 ? -1 : flywheelSteadySinceMs;
    }

    private void setFlywheelPower(double power) {
        // Defensive (2026-12-11): a NaN / infinite power (e.g. a NaN gain from Panels) keeps the previous power.
        if (!Double.isFinite(power)) {
            if (!loggedBadPower) {
                loggedBadPower = true;
                android.util.Log.w("LaunchSubsystem", "non-finite flywheel power " + power + ": keeping " + lastFlywheelPower);
            }
            power = lastFlywheelPower;
        } else {
            loggedBadPower = false;
        }
        lastFlywheelPower = power;
        if (!SKIP_FLYWHEEL) {
            leftLaunchMotor.set(power);
            rightLaunchMotor.set(power);
        }
    }

    /**
     * TEST ONLY (FlywheelEncoderTest): raw power to each flywheel motor separately, bypassing the
     * controller. Never use in match code: the two motors drive one flywheel and must match.
     */
    public void setFlywheelPowersForTest(double leftPower, double rightPower) {
        lastFlywheelPower = Math.max(leftPower, rightPower);
        leftLaunchMotor.set(leftPower);
        rightLaunchMotor.set(rightPower);
    }

    /** Loads the gains for this loop (picks up live Panels / FlywheelTuner edits too). */
    private void applyGains(double p, double i, double d, double ks, double kv) {
        if (shooting) p *= SHOOTING_P_MULTIPLIER; // stiffer while balls go through (LaunchBallsCommand)
        activeP = p;
        activeI = i;
        activeD = d;
        flywheelPID.setPID(p, i, d);
        if (ffKs != ks || ffKv != kv) {
            ffKs = ks;
            ffKv = kv;
            flywheelFF = new SimpleMotorFeedforward(ffKs, ffKv);
        }
    }

    /** Gains used on the last flywheel update, as {P, I, D, kS, kV}. */
    public double[] getActiveFlywheelGains() {
        return new double[]{activeP, activeI, activeD, ffKs, ffKv};
    }

    /** Battery voltage, sampled every VOLTAGE_SAMPLE_MS. Falls back to NOMINAL_VOLTAGE if unavailable. */
    public double getBatteryVoltage() {
        long now = System.nanoTime() / 1_000_000L;
        if (batteryVoltageSensor != null && now - lastVoltageSampleMs >= VOLTAGE_SAMPLE_MS) {
            double v = batteryVoltageSensor.getVoltage();
            if (v > 6.0) { // ignore bogus 0 readings
                int n = Math.max(1, Math.min(voltageSamples.length, VOLTAGE_AVERAGE_SAMPLES));
                if (n == 1) {
                    batteryVoltage = v;
                    voltageSampleCount = 0;
                } else {
                    voltageSamples[voltageSampleNext] = v;
                    voltageSampleNext = (voltageSampleNext + 1) % voltageSamples.length;
                    voltageSampleCount = Math.min(voltageSampleCount + 1, voltageSamples.length);
                    int use = Math.min(n, voltageSampleCount);
                    double sum = 0;
                    for (int k = 1; k <= use; k++) sum += voltageSamples[(voltageSampleNext - k + voltageSamples.length) % voltageSamples.length];
                    batteryVoltage = sum / use;
                }
            }
            lastVoltageSampleMs = now;
        }
        return batteryVoltage;
    }

    public double getLastFlywheelPower() {
        return lastFlywheelPower;
    }

    public boolean isFlywheelInBangBang() {
        return inBangBang;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    /**
     * At speed: the steady window's mean error within TARGET_RPM_TOLERANCE (2026-12-11, so a single reading one
     * ~43 RPM step off doesn't flip it), or the current two-motor speed if the window is empty or turned off.
     */
    public boolean isFlywheelAtSpeed() {
        if (targetRPM <= 0) return false;
        double windowErr = LaunchBallsCommand.STEADY_USE_WINDOW_AVERAGE ? getSteadyWindowMeanError() : Double.NaN;
        double err = Double.isNaN(windowErr) ? getCurrentFlywheelRPM() - targetRPM : windowErr;
        return Math.abs(err) < TARGET_RPM_TOLERANCE;
    }

    public static double rpmToTps(double rpm) {
        return rpm * Motor.GoBILDA.BARE.getCPR() / 60.0;
    }

    public static double tpsToRpm(double tps) {
        return tps * 60.0 / Motor.GoBILDA.BARE.getCPR();
    }


    public void setAlignmentLightColor(double color) {
        if (alignmentIndicatorLight == null) return;
        alignmentIndicatorLight.setPosition(color);
    }

    /**
     * Commands the turret, clamped to TURRET_MIN..TURRET_MAX (the wiring limit) whoever calls it. A NaN / infinite
     * position is ignored (the servo keeps its last command, logged once per bad stretch; 2026-12-11).
     */
    public void setTurretPosition(double position) {
        if (!Double.isFinite(position)) {
            if (!loggedBadTurret) {
                loggedBadTurret = true;
                android.util.Log.w("LaunchSubsystem", "non-finite turret position " + position + ": ignored, servo stays at " + targetTurretPos);
            }
            return;
        }
        loggedBadTurret = false;
        position = Math.max(TURRET_MIN, Math.min(TURRET_MAX, position));
        this.targetTurretPos = position;
        TurretTracker.commanded(position); // for the turret-mounted Limelight
        turretServo.setPosition(position);
        CrossOpModeStorage.turretPosition = position;
    }

    public double getTurretPosition() {
        return turretServo.getPosition();
    }

    public double getFlywheelVelocityTPS() {
        ensureFreshVelocities();
        return (cachedLeftTps + cachedRightTps) / 2.0;
    }
    public double getCurrentFlywheelRPM() {
        return tpsToRpm(getFlywheelVelocityTPS());
    }

    /** Per-motor RPM: if one reads ~0 while the other is at speed, check that encoder cable. */
    public double getLeftFlywheelRPM() {
        ensureFreshVelocities();
        return tpsToRpm(cachedLeftTps);
    }

    public double getRightFlywheelRPM() {
        ensureFreshVelocities();
        return tpsToRpm(cachedRightTps);
    }

    public void setShotSolutionReady(boolean shotSolutionReady) {
        this.shotSolutionReady = shotSolutionReady;
    }

    public void setTurretSettled(boolean settled) {
        this.turretSettled = settled;
    }

    /** LaunchReadinessCommand's estimate that the turret has reached its commanded position. */
    public boolean isTurretSettled() {
        return turretSettled;
    }

    public boolean isShotSolutionReady() {
        return shotSolutionReady;
    }

    /** False when no shot is possible from the current position (turret can't reach). */
    public void setShotPossible(boolean shotPossible) {
        this.shotPossible = shotPossible;
    }

    public boolean isShotPossible() {
        return shotPossible;
    }

    public void stop() {
        this.targetRPM = 0;
        flywheelPID.reset();
        inBangBang = false;
        clearSteadyWindow();
        steadyWinLastTarget = Double.NaN;
        setFlywheelPower(0);
    }

    /**
     * Checks if the flywheel and turret are both within acceptable tolerances
     * to ensure a successful shot.
     *
     * @return true if all systems are ready
     */
    public boolean isReadyToLaunch() {
        // 1. Check Flywheel RPM
        boolean flywheelReady = isFlywheelAtSpeed();

        // 2. Check Turret Alignment
        // Servos move fast, but we check if it has reached the target
        // A small tolerance is used for servo positioning
        boolean turretReady = Math.abs(getTurretPosition() - targetTurretPos) < TURRET_POSITION_TOLERANCE;

        return flywheelReady && turretReady && shotSolutionReady;
    }

    /*
     * This method is called periodically by the CommandScheduler. Useful for updating subsystem-specific state that you don't want to offload to a Command.
     * Teams should try to be consistent within their own codebases about which responsibilities will be handled by Commands, and which will be handled here.
     * Excellent for sending telemetry or updating dashboards, but optional!
     * */
    @Override
    public void periodic() {
        TurretTracker.update(); // first: the Limelight (registered later) reads it this loop

        //handle the alignment indicator light
        if (!shotPossible)
            setAlignmentLightColor(ROBOT_ALIGNMENT_NOT_POSSIBLE_LIGHT); // reposition, waiting won't help
        else if (isReadyToLaunch())
            setAlignmentLightColor(ROBOT_ALIGNED_TO_SHOOT_LIGHT);
        else
            setAlignmentLightColor(ROBOT_NOT_ALIGNED_TO_SHOOT_LIGHT);

        // (You would pass a telemetry object into the subsystem constructor to use this)
        // telemetry.addData("Launcher Ready", isReady);
        // telemetry.addData("Current Speed", getCurrentVelocity());
        if (DebugTelemetry.ENABLED) telemetry.addData("Flywheel Target RPM: ", targetRPM);
        if (DebugTelemetry.ENABLED) telemetry.addData("Flywheel I (power / FF trim)", FLYWHEEL_I_ENABLED && integralAllowed
                ? String.format(java.util.Locale.US, "%+.3f / %+.1f%%", lastIntegralPower, ffTrim * 100.0) : "off");
        if (DebugTelemetry.ENABLED) telemetry.addData("Flywheel gains P/I/D/kS/kV", String.format("%.4f / %.4f / %.4f / %.3f / %.6f",
                activeP, activeI, activeD, ffKs, ffKv));
        if (USE_GAIN_TABLE && gainTableRows() < GAIN_TABLE_DISTANCES_IN.length) {
            if (DebugTelemetry.ENABLED) telemetry.addData("Flywheel gain table", "WARNING: GAIN_TABLE_* arrays differ in length; extra rows ignored");
        }
    }
}
