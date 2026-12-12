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
| `3d6df37` | Indexed feed (disabled since: `LaunchFeedMode.INDEXED_AVAILABLE` = false) | `INDEXED_AVAILABLE` = true to try it again |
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
2. **Slot sensor baselines** (done 2026-12-11: {96, 103, 106, 97}). Check the ball count after 1 / 2 / 3 / 4
   balls, and that no slot reads a ball with the transfer empty (PollenTransferTest or the intake telemetry).

## Stage 1: flywheel feedforward, then the integral (no balls)

Signs: **error = target - actual** (positive = wheel too slow). The two-motor average moves in
~21 RPM steps (each motor in 42.9), so a single reading jumps around: **judge on the window
mean**, never on one reading. The integral is shown as power (`flywheel I`), which is
`feedforward x trim`; a wander of a few thousandths is normal (one step of error moves it about
0.0004 per loop). What matters is the mean error.

FlywheelTuner now shows `RPM error now / window mean`, a graph key `error`, and `flywheel I`
with its state: `integrating`, or `held (shooting / settling / outside I zone / bang-bang /
power saturated)`, or `off`. It also logs a line every 250 ms with tag `FlywheelI`
(`I_LOG_MS`) with target, L/R, error, mean error, power, I, state and voltage: send me those.

**1a. Redo kV first (the belt fix changed the drag).** FlywheelBenchTuner (`USE_FLYWHEEL_I`
stays false), at about 1450 RPM: press Back (auto kV), then check the "avg error" stays within
about +-10 RPM for 5 s. Do it at 1450 and 1650. Copy kS / kV into the gain table (every row
uses the same kS / kV). The integral should only clean up what is left, not do kV's job.

**1b. Baseline with the integral off.** FlywheelTuner, `FLYWHEEL_I_ENABLED` = false, stand at
the 51.1 in row, no balls, let it idle 10 s. Write down the window mean error. This is the
offset the integral has to remove. If it is already within about +-10 RPM, the integral will sit
near 0 (that is fine: +0.001..+0.005 power, as you saw, means it has almost nothing to do).

**1c. Integral on.** `FLYWHEEL_I_ENABLED` = true (it is on by default since 2026-12-12). Restart the OpMode (the trim starts at 0) and
idle 10 s at the same row. Watch:
- the state says `integrating` most of the time (if it stays `held (outside I zone)`, the
  offset is over 60 RPM: redo 1a);
- the window mean error goes to within about +-10 RPM in about 1-2 s and stays there;
- the trim settles (it keeps wandering by about +-0.3 %, that's the quantization).

**1d. Step test.** Change the row (or set `LaunchReadinessCommand.TUNING_DISTANCE_OVERRIDE_IN`
from 51.1 to 67.3 and back): the mean error should come back to about 0 within about 2 s,
without swinging past by more than about 20 RPM.

**1e. Launches.** Fire 3 launches: the trim must show `held (shooting)` during each and must not
jump afterwards (`held (settling)` for 250 ms, then `integrating`).

How to change `FLYWHEEL_KI` (default 0.0008):
| You see | Change |
|---|---|
| Mean error swings back and forth by more than about 20 RPM, period about 1-3 s | halve `FLYWHEEL_KI` |
| Mean error takes more than about 3 s to reach +-10 | raise `FLYWHEEL_KI` by 50 % |
| Trim keeps growing toward the clamp (`FLYWHEEL_I_MAX_POWER` 0.08) | feedforward is far off: redo 1a |
| State mostly `held (settling)` | something keeps blocking it (bang-bang flicker): send the FlywheelI log |

Pass: mean error within about +-10 RPM at 51.1 and 67.3 in, no oscillation, steady through launches.
If you can't get there, set `FLYWHEEL_I_ENABLED` = false and go on: the indexed feed (Stage 2)
doesn't depend on it.

> Stage 2 is on hold: the indexed feed is disabled (`LaunchFeedMode.INDEXED_AVAILABLE` = false). To run it, set it true and set `DEFAULT_MODE` = INDEXED.

## Stage 2: indexed feed (FlywheelTuner, real balls)

Compare against STANDARD at the same spot, same battery, I on.
1. 10 launches of 4 balls with INDEXED (the default), then 10 with STANDARD (set `LaunchFeedMode.DEFAULT_MODE` in Panels and restart the OpMode; there is no button any more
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
shots will land a little long. Retune the rows you use (37 / 42 / 46.2 / 51.1 / 54.2 in for the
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
   - Decel limit (since 2026-12-12): `DriveSubsystem.AUTO_MAX_DECEL_IN_PER_S2` is 0 (off) for every
     path; only long forward paths get `AUTO_LONG_PATH_DECEL_IN_PER_S2` 60 (at least
     `AUTO_LONG_PATH_MIN_IN` 60 in, heading within 45 deg of the travel direction at the end). Every
     path line in the log ends with "long-path decel: ...". THROUGH from the LEFT side to the
     alliance-wall FLOWER / GARDEN approach (forward) should log "60 in/s^2 on segments 2-3/3" (lane +
     last segment): full speed on the first segment, it coasts down the lane to (60, 32), then stops
     gently, no back-wheel lift. Every other path ("long-path decel: no (...)") runs at full power and
     brakes at the end as fast as before the 60-for-everything test: e.g. start -> GARDEN approach
     ~1.1 s, RIGHT -> LEFT THROUGH (backward) not slower than before.
   - THROUGH heading (since 2026-12-11, after a tip): it turns to the lane heading nearest the
     TARGET heading on the first segment (`THROUGH_ENTRY_TURN_FRACTION` 0.9), drives the lane
     straight, and turns at most 90 deg after it. RIGHT spot 2 -> LEFT spot 2 should log
     "lane heading 270 ... turns +/-180 / 0 deg" and do the 180 before (60, 32), not at the far end.
     Run it at full speed (`AUTO_DRIVE_SPEED_SCALE` 1.0): no wheel lift when it stops. The START
     line shows "drive limits: speed scale ..., max accel off, max decel off, brake aggression
     1.00, long-path decel 60 in/s^2 (from 60 in, forward only, 45 deg, over the last 100 in)".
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
