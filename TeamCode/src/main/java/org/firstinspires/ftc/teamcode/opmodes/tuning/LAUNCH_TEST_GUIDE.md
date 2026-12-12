# Launch and auto test guide (changes of 2026-12-11)

Test in this order. Each stage changes one thing, so a regression points at one commit. Every
change has a Panels switch to turn it off, so you rarely need to revert a commit at the field.
Panels values last until the app restarts: copy the values you keep into code afterwards.

Before each session:
- Battery charged (note the voltage at the start of each stage). Panels: `adb forward tcp:8001 tcp:8001`
  and `adb forward tcp:8002 tcp:8002`, then http://localhost:8001.
- A score sheet: for every launch write the spot and, per ball **by index (1-4)**, hit / miss
  (and high / low / left / right if you can see it). Most of today's analysis can only be
  confirmed against hits by ball index.
- After each stage pull the logs (`adb pull /sdcard/robotControllerLog.txt` and
  `/sdcard/FIRST/matchlogs/`) and keep them with the score sheet. Note the clock time of each run.

| Commit | Change | Switch to turn it off (Panels) |
|---|---|---|
| `c30a494` | Flywheel integral (feedforward trim) | `LaunchSubsystem.FLYWHEEL_I_ENABLED` = false |
| `3d6df37` | Indexed feed (new default) | `LaunchFeedMode.DEFAULT_MODE` = STANDARD |
| `d8f054b` | Even vision correction in autos | `TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO` / `SNAP_WHEN_STILL_IN_AUTO` = false; `ENABLED_IN_AUTO` = false = odometry only |
| `5fe1fad` | Autos skip the 2nd turret wait | (code only) |
| `602f0e6` | Bad-pose guard, turret parks at the limit | `LaunchReadinessCommand.TEST_BAD_POSE` (test hook) |
| `2b130ed` | Final LEFT spot 3 only from the LEFT side; park beats launch | `DynamicAuto.FINAL_LAUNCH_AT_LEFT_SPOT_3` |
| `12b25c2` | Limelight health line | (display only) |
| `d30c129` / `22c5384` | THROUGH lane / AROUND control points | INIT trigger choice |
| `88a9d5f` | Park RIGHT {16, 96, 0} | `Poses.RED_PARK_RIGHT` |

## Stage 0: mechanical checks (no code)

1. **Left flywheel side.** Power off: compare left / right belt tension, check the set screws on all
   four pulleys, look for worn or skipped teeth. Paint a line across each belt and pulley, run 5
   launches, see if a mark moved. Optional: swap the motors (or ports) and see if the current gap
   follows the motor. (Logs showed the left encoder reading up to 340 RPM above the right during
   bursts, and the right motor drawing more current even at idle.)
2. **Sensor 3 baseline.** With the transfer empty, read sensor 3's distance (PollenTransferTest
   or the intake telemetry). It cleared at 105-108 mm against a 105 mm threshold. If empty
   reads under ~110, lower `IntakeSubsystem.BALL_SENSOR_BASELINE_MM[2]` / the clear threshold.

## Stage 1: flywheel integral, no balls (FlywheelTuner)

Feed mode doesn't matter here. Keep the shot table as it is.
1. Stand at a row (e.g. 51.1 in), let the flywheel idle 3-5 s. The DS "flywheel I" line should
   settle at about +0.02 to +0.04 power (a few % trim) and stay there; the RPM error should
   sit at about 0 (was about -25). No slow swinging.
2. Repeat at a far row (86 in) and, if you can, on a weaker battery (~12.0 V).
3. Fire a launch: the `LaunchShot` "flywheel I" line appears once; the trim shows "held"
   during the launch and doesn't jump afterwards.

Pass: idle error within about one reading step (±21 RPM on the two-motor average), no oscillation.
If it swings: halve `FLYWHEEL_KI`. If it's slow (> 2 s): raise it by 50%.

## Stage 2: indexed feed (FlywheelTuner, real balls)

Compare against STANDARD at the same spot, same battery, I on.
1. 10 launches of 4 balls with INDEXED (the default), then 10 with STANDARD (operator dpad right
   cycles the mode; the DS banner shows it).
2. In the log, every INDEXED launch should have 4 `LaunchShot` "ball N" lines. Balls 1-3 say
   how the next ball was stopped; each release says RECOVERED (not TIMEOUT) most of the time;
   no "contact NOT seen".
3. **Watch the 4th ball.** If it gets left behind (stays at sensor 4, launch ends on MAX_FIRE_MS),
   try `INDEXED_MAX_STOPS` = 2 (the last two balls go together), then report it.
4. Burst time: expect about 1.6-1.7 s per 4-ball launch (STANDARD was about 1.1 s).
5. Score sheet: the spread of the 4 balls should shrink, mainly balls 2-4.

Tuning knobs if needed:
- Too slow: `INDEXED_MIN_GAP_MS` 150 -> 120, or `INDEXED_RESUME_TOLERANCE_RPM` 45 -> 60.
- Ball 2-4 still low: `INDEXED_RESUME_TOLERANCE_RPM` 45 -> 30.
- A ball stopped too early (in the trace, samples ending in `h` before the dip): raise `INDEXED_CONTACT_DROP_RPM`.

## Stage 3: retune the shot table (FlywheelTuner, I on, INDEXED)

With the integral on, the wheel now runs about 25 RPM faster than when the table was tuned, so
shots will land a little long. Retune the rows you use (37 / 42 / 47.1 / 51.1 / 54.2 in for the
autos and close TeleOp shots; 60 in is still untuned) at the usual tuning spots (see
`FLYWHEEL_TUNING.md`). Expect each row about 25 RPM lower. Press gamepad 1 Y at the end and
copy the logged rows into code.

## Stage 4: pre-stack A/B

INDEXED on. 10 launches with `LaunchBallsCommand.PRESTACK_ENABLED` = true, 10 with false.
The logs showed the pre-stack never stalls (it always runs its 250 ms). If ball 1's hits and its
timing (first dip about 310 ms after the gate opens, in the LaunchTrace) are the same without it,
leave it off: each launch gets about 0.3 s faster. Otherwise try `PRESTACK_POWER` 0.6-0.7.

## Stage 5: TeleOp checks

1. **Turret limit:** turret unlocked, turn until the CELL is behind the robot's side. The turret
   should sit at 0.3 or 0.7 on the CELL's side, the DS says "turret can't reach", it doesn't flip
   between limits with the CELL straight behind, and **RB still fires at once**.
2. **Bad pose (pit):** set `LaunchReadinessCommand.TEST_BAD_POSE` = true: one LaunchShot
   "bad input" line, the flywheel holds its RPM, the turret doesn't move, RB still fires. Set it
   false: "shot inputs good again". Any "bad input" in a real run = report it.
3. Normal driving and shooting from the usual spots with INDEXED: check the feel of the slower burst.

## Stage 6: autos (run each at low `DriveSubsystem.AUTO_DRIVE_SPEED_SCALE` first, then full)

1. **INIT:** the line under the title says `Limelight: OK, our HIVE seen ...`. Unplug the camera
   once: it must say `>> LIMELIGHT NOT CONNECTED`. Point it away: `>> frames but no HIVE tags`.
2. **Every launch** in the log:
   - `vision correction wait: ready after N ms` (expect about 250-450 ms; TIMEOUT 600 = it didn't
     converge; "skipped" = blind or off);
   - the "shot latched" line shows the correction (x, y), its frames and "converged" / "snapped".
     The same spot should latch about the same correction in every run, LEFT and RIGHT;
   - "turret wait skipped (auto already waited)"; per-ball INDEXED lines; "flywheel I".
   - A/B: a few runs with `TurretVisionCorrection.ENABLED_IN_AUTO` = false; compare hits.
3. **DynamicAuto routing:**
   - THROUGH (R trigger): the robot runs straight up the x 60 lane under the HIVE, no stop at the
     waypoints (60, 32) / (60, 112), clear of the HIVE frame (tightest: to / from the
     alliance-wall FLOWER, about 3.5 in on paper). Watch for corner cutting.
   - AROUND (L trigger): the spline via (23, 22) / (23, 122) stays clear of the HIVE corner
     and the wall / FLOWER (tightest about 3 in on paper).
   - Last intake at the rear-wall FLOWER: `final launch at LEFT spot 3 (on the LEFT side)`;
     last intake at the GARDEN / alliance-wall FLOWER: `back to <plan point>, no LEFT spot 3`.
   - Park window: in the last 3 s (5 s with THROUGH from the RIGHT side) it parks, cutting an
     intake or a wait short; a launch already firing finishes first. Time the far-side parks.
   - Park RIGHT now ends at {16, 96, 0}: check it's in the LOADING ZONE (about 3 in) and off the wall.
4. **Right3Tip** with the partner: the start launch fires at once; at the RIGHT spot it waits while
   the CELL is down and launches when the partner tips it back; check the 30 s budget (about
   21-23 s with no waiting) and the park.
5. **LeftWallAuto / NoFlower:** one run each to check nothing regressed.

## Stage 7: before competition

- Re-add `@Disabled` to FlywheelTuner, FlywheelBenchTuner, ServoPositionTuner, PollenTransferTest.
- `PowerMonitorSubsystem.ENABLED` = false, `LaunchBallsCommand.LOG_RPM_TRACE` = false.
- Copy every Panels value you kept into code; Panels is illegal in matches (R704).
- See TODO.md "Before competition".

## If something goes wrong

| Symptom | First thing to try |
|---|---|
| Flywheel hunts / oscillates at idle | `FLYWHEEL_I_ENABLED` = false, then lower `FLYWHEEL_KI` |
| Shots long everywhere | Stage 3 (table ~25 RPM lower), or I off |
| 4th ball left behind, launches end on MAX_FIRE_MS | `INDEXED_MAX_STOPS` = 2, or `DEFAULT_MODE` = STANDARD |
| Launches much too slow | `INDEXED_MIN_GAP_MS` / `INDEXED_RESUME_TOLERANCE_RPM` (Stage 2), or STANDARD |
| Autos wait long before each launch | `WAIT_FOR_CORRECTION_IN_AUTO` = false |
| Auto shots off sideways at one spot | `ENABLED_IN_AUTO` = false A/B; bench-check the turret angle at -41 / -82 deg |
| Robot clips the HIVE | lower `AUTO_DRIVE_SPEED_SCALE`, switch AROUND / THROUGH, report the pose from the log |

Revert a whole change with `git revert <commit>` (the table above), then build and install.
