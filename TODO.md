# TODO

Open work items. Check items off (or delete them) when done; add the date when you add one.

## POLLEN-only transfer (rebuilt 2026-12)

Entry beam break (`intakeBeamBreak`) + 4 analog slot sensors (`ballSensor1`-`4`, bottom to top); the
count is event-based (+1 per fill run, the sensors only check it: floor / all-4 / settled recount), fills use
the BEAM_CLEAR rule in `SmartIntakeCommand`.
Bench tool: `PollenTransferTest` (its own `pollen_transfer_test` config).
- [x] **Robot configuration (2026-12-06).** All in `res/xml/biobuzz.xml` (checked 2026-12-10). Device names the code needs: `intakeBeamBreak` (digital),
      `ballSensor1`-`ballSensor4` (analog), `transferMotor` with its encoder cable, `intakeMotor`.
- [x] **Slot sensor baselines** re-measured on the robot 2026-12-11 (PollenTransferTest, transfer empty):
      `IntakeSubsystem.BALL_SENSOR_BASELINE_MM` = {96, 103, 106, 97} (was {99, 98, 113, 94}); sensor 2's
      present / clear depths 10 / 5 -> 15 / 8 so its ball threshold stays at 88 mm. Check the ball count after
      1 / 2 / 3 / 4 balls and that sensor 2 never reads a ball with the transfer empty.
- [ ] **First ball not gripped (2026-12-02 bench).** With hand feeding, the first ball often sat in the
      beam without touching the transfer ("ball not gripped, NOT counted"). Check that the intake roller
      pushes it in on the robot; if not, move the beam break to where the transfer grips the ball.
- [ ] **Grouped balls (2026-12-06).** Touching balls go through the entry beam as one; the pair-time and
      all-4-sensors rules fix most undercounts, but 3 fast-fed balls can read 4 (accepted: overcount is the
      safe side). Real fixes if it costs balls in matches: entry beam off the ball's centre line, or faster
      entry runs so balls separate.
- [ ] **Check the count.** After each intake the newest ball waits in the gap above the beam (no sensor);
      check the count against reality after 1/2/3 balls, after a launch, after operator BACK (reverse,
      settled recount) and after BACK held 2 s (reset to 0), log tag `IntakeCount`.
- [ ] **Sensor 2** read balls only 10-29 mm deep on the bench (others 40-85): re-aim it at the middle of
      the ball path, or keep `BALL_PRESENT_DEPTH_MM[1]` = 10.
- [ ] **Measure the loop time** (average and max) in TeleOp and the autos; under ~20 ms is fine for the
      fill runs (they stop on the beam / encoder each loop).

## Turret-mounted Limelight (2026-12-06)

- [x] **Limelight UI camera pose** (relative to the turret axis): 5.39 in (0.137 m) forward, 0 side,
      325 mm up, pitch +45 deg (2026-12-06).
- [x] **Turret axis offset:** `TURRET_AXIS_FORWARD_IN` -3.62 (3.62 in behind the robot center), left 0.
- [ ] **Check on the robot:** at a known pose, turn the turret (or the robot) and watch the "Limelight:
      first tag" line / relocalize result stay put; re-check `ROBOT_SPACE_CAMERA_AXES`. Turret angle
      errors now become position errors (~0.9 in per degree at 50 in), so check `TurretAimTest` too.
- [x] **Limelight health in INIT (2026-12-11):** all three match autos show one "Limelight" line in INIT
      (NOT CONNECTED / no frames / frames but no HIVE tags + the IDs it sees / OK with the up CELL) and log it
      at START and on every change (`opmodes/auto/LimelightHealth`).
- [ ] **Check the health line on the robot (2026-12-11)**: unplugged, pointed away from the HIVE, at the HIVE
      (red and blue), and that the START / change lines show up in the log. Then find out why the last TeleOp
      logs had no Limelight data at all, with `HiveDriveTest`: USB cable / hub port, `LL_PIPELINE` (and the
      pipeline the camera reports), the turret mount (camera pose, does it see the HIVE).
- [ ] **Field-test the auto correction wait (2026-12-11)** (`TurretVisionCorrection.WAIT_FOR_CORRECTION_IN_AUTO`,
      standstill snap): compare the `LaunchShot` "shot latched" corrections (x, y, weight, frames, converged)
      across spots (RIGHT spot 2 vs LEFT spots, start pose) and across runs: same spot should latch the same
      full correction; count "standstill snap" lines. Check how long the `vision correction wait:` lines add
      (ready after N ms; TIMEOUT / blind skips mean `CORRECTION_WAIT_TIMEOUT_MS` 600 or the camera needs a look).
      Then A/B with `ENABLED_IN_AUTO` false (odometry only) and compare hit rates per spot. If the snap works,
      consider it for TeleOp launches too (TeleOp is unchanged).

## Shooting on the move (added 2026-12-06, ideas from Stealth Robotics' ShotCalculator)

Code ready 2026-12-07 (`LaunchReadinessCommand`, operator X toggles `ENABLE_MOVING_SHOT_COMPENSATION`):
turret-axis velocity incl. rotation, flight-time table, iterated lead, pose predicted
`MOVING_LATENCY_S` ahead, smoothed velocity / turn rate, speed / turn limits.
- [x] **Measure flight times** per row (video, 2026-12-09): `FLIGHT_TIME_S` = 0.32 / 0.43 / 0.73 / 0.82 s
      (medians of balls that went in, from (60, 8) / (41.875, 8) / (12, 12) / (132, 12)).
- [x] **Re-filmed all six spots** (60 fps, 2026-12-10, at the retuned RPMs): `FLIGHT_TIME_S` now has 6 rows,
      PROVISIONAL 0.52 / 0.53 / 0.56 / 0.60 / 0.62 / 0.68 s (details in the comment above it). The far rows came
      out 0.10-0.16 s shorter than the old 0.73 / 0.82.
- [ ] **Re-film 60 and 67.3 in** (only 1 usable ball at 60; the CELL opening was out of frame at 67.3) and more
      bursts at 75 / 86: whole CELL opening in frame, camera square to the shot line, 3+ bursts, 240 fps if possible.
- [ ] **Tune `MOVING_LATENCY_S`** (0.05): strafe past the HIVE at a steady speed and shoot; landing
      behind the direction of travel = raise it, ahead = lower it.
- [ ] Check readiness while moving: "turret settling" / the steady-flywheel wait must not block shots
      (the target RPM changes with distance).
- [ ] Raise `MAX_MOVING_SHOT_SPEED_IN_PER_SEC` (40) / `_TURN_DEG_PER_SEC` (120) once it works.
- [ ] Optional: turret rate feedforward (servo: no velocity control; MOVING_LATENCY_S covers its lag).

## Flywheel consistency (added 2026-11-17, POLLEN only)

Hardware: 2x Rhino 30A + 4 steel flywheels, 1:1 belt, 2 free hood rollers, 6 mm compression.
Estimate: ~2-3% RPM drop per ball, ~20-30 ms full-power recovery. Balls stream with no metering.

- [ ] **Build a target** at CELL distance/height; mark impacts by shot index (1-4) for 1/2/3/4-ball
      loads. Spread of impact height per index is the metric.
- [ ] **Log at loop rate** during bursts: flywheel RPM, battery voltage, sensor 4 exit timestamps.
      Get per-ball RPM dip, recovery time, ball spacing, and the sensor 4 -> wheel contact delay.
- [ ] **Measure the inertia** (power step, angular acceleration); estimate ~3650 g·cm².
- [ ] **Set the spacing with transfer power** (`LaunchReadinessCommand.SHOT_TRANSFER_POWERS`, per row; `SmartIntakeCommand.LAUNCH_TRANSFER_POWER` is only the fallback): spacing
      >= 2-3x recovery, without the last ball stalling in the dead zone.
- [ ] **Pre-ball boost:** full power timed from sensor 4 + the measured delay, for about the recovery time.
- [ ] **Ball-1 offset** if shot 1 still hits low (rollers at rest, starts from rest at the gate).
- [ ] **Dead zone:** look at a driven roller/flap so the last/lone ball arrives at transfer speed.
- [ ] **Hood rollers:** light and free-spinning (spin by hand, coast evenly).
- [ ] **Caliper 10-20 POLLEN**; check the 30A tread each event; buy spare 30A wheels.
- [ ] **Repeat at 12.0 / 12.8 / 13.5 V**, then rebuild `SHOT_DISTANCES_IN`/`SHOT_RPMS` from burst means.
- [ ] Optional: A/B test 70A Rhino (3601) wheels (both wheels, compression re-set).

## Ballistic model (added 2026-12-10)

`tools/ballistics/shot_model.py` fits a physics model (gravity, drag, spin lift; measured geometry:
wheel axle 13 in high, 72 mm wheel, 2 mm hood compression, hood exit 28.9 deg from vertical, wheel 80 mm
ahead of the turret axis) to logged shots and prints the RPM, the scoring window and the flight time at
any distance. See `tools/ballistics/README.md`.
- [ ] **A/B test the model's far rows:** 67.3 in at 1565 (was 1535) and 86 in at 1700 (was 1725),
      ~10 bursts each, record hits and high/low by ball index.
- [ ] **Impact board:** mock CELL with a marked board behind the opening; log impact height per shot in a
      CSV and refit. Impact heights fit far better than hit/miss.
- [ ] **Ball size test:** caliper the POLLEN, shoot the 4 smallest vs the 4 largest at one spot and RPM.
      The top roller only reaches 1 mm into the ball path, so a small ball may get less drive from it
      (slower exit, lands low). If so, raise the roller intrusion to ~2-3 mm.
- [ ] **Exit speed:** one 240 fps clip of the hood exit next to a ruler, to check the fitted efficiency
      (~0.98-1.00 of wheel surface speed; ideal rolling with the 1.06x roller gives 1.03).
- [ ] Validate below 51 in: the model says the RPM flattens out (~1490 at 45 in), the table extrapolates down
      along the curve's end slope (~1460 at 43.5 in, inside the model's window ~1415-1555).
- [ ] **Check the model rows** at 60 and 75 in (1526 / 1618, added 2026-12-10, not shot yet) with FlywheelTuner at
      (28.6, 8, 90) and (114.9, 8, 90) (red frame, robot center; 60.0 / 75.0 in from the turret axis to the audience
      CELL). Gain rows exist there since 2026-12-10, seeded with interpolated P (0.0022214 / 0.0029118).
- [x] **Smooth shot curve** (2026-12-10): `SMOOTH_SHOT_CURVE` (on) runs a monotone cubic through the rows
      of `SHOT_RPMS` and `FLIGHT_TIME_S` (`common/ShotCurve`, checked against SciPy's PCHIP). Rows keep their
      exact values; false = straight lines.

## Flywheel software (2026-12-10)

- [x] Flywheel speed read once per control step and cached (`LaunchSubsystem`), was up to ~19 hub reads a loop.
- [x] STANDARD feed uses `SHOT_TRANSFER_POWERS` per row (`LaunchFeedMode.STANDARD_USES_SHOT_TABLE`); tuning guide in
      that array's comment. All rows are 1.0, so nothing changes until a row is tuned.
- [x] FlywheelTuner Back = averaged auto kV (feedforward only, settle 1.5 s, average 1.5 s).
- [x] Operator RPM trim (`LaunchReadinessCommand.RPM_TRIM_ENABLED`, off): operator dpad up / down / left.
- [ ] **Tune `SHOT_TRANSFER_POWERS`** per row (guide in its comment, step 4); compare with the SLOW mode (0.6).
- [ ] **Per-ball flywheel boost** (not written yet): needs the delay from sensor 4 clearing to the ball hitting the
      wheel. Read it off `LaunchTrace` logs (ms : L/R RPM / count per loop): time from each count drop to the RPM drop.
- [ ] Before competition: confirm `RPM_TRIM_ENABLED` is what you want (Panels values last until the app restarts).
- [x] Flywheel integral (2026-12-11, `LaunchSubsystem.FLYWHEEL_I_*`, `FLYWHEEL_I_ENABLED` off by default (2026-12-12); Panels to turn off): removes the ~25 RPM idle shortfall that
      FF + P left (mean -25, -9..-37 before the gate opened in the 2026-12-11 auto logs). Feedforward trim, held while
      the gate is open and in bang-bang, KI 0.0008, zone 60 RPM, max 0.08 power. Logged at each gate opening (tag
      `LaunchShot`, "flywheel I +0.0xx power").
- [ ] **Bench check the flywheel integral** in FlywheelTuner (it shows "flywheel I"): at a row, idle 3-5 s, then the
      `avg error` / steady-window mean should sit near 0 instead of ~-25, the I should settle (about +0.02-0.04
      power) without the speed swinging, and stay put through a launch ("held"). Watch it at a far row (higher P,
      slower) and at low battery. If it oscillates: lower `FLYWHEEL_KI`; if it's slow (> 2 s): raise it a little.
- [ ] **Retune the shot table after the flywheel integral.** Every row was tuned with the wheel ~25 RPM under its
      target; now it reaches the target, so every shot runs ~25 RPM faster than before. Expect the rows to come out
      ~25 RPM lower (gate-open speed was 0..-40 below target, so ball 1 also gets more consistent: re-score it).

## Launcher guards (2026-12-11, from the code review)

- [x] Bad-pose guard in `LaunchReadinessCommand` (NaN / infinite pose, distance, angle, lead: hold the last shot) and
      `LaunchSubsystem` ignoring a non-finite target RPM / power / turret position.
- [x] Unreachable aim parks the turret at the nearest limit (still "turret can't reach").
- [ ] **Field check, limit:** TeleOp, turret unlocked, drive / turn until the aim is past ±95 deg (CELL behind the robot's
      side): the turret should sit at 0.3 or 0.7 on the side the CELL is on, the DS says "turret can't reach", and it
      swings back to aiming once the robot turns toward the CELL. With the CELL straight behind, check it doesn't
      flip between the limits (`UNREACHABLE_LIMIT_SWITCH_DEG`). Press RB there: the launch must still fire at once.
- [ ] **Bad-pose check (pit):** in TeleOp set `LaunchReadinessCommand.TEST_BAD_POSE` = true in Panels: one LaunchShot
      line "bad input: odometry pose not finite ... holding the last shot: N RPM ...", the flywheel stays at that RPM,
      the turret doesn't move, RB still fires; set it false: "shot inputs good again after N ms". In real logs, any
      "bad input" / "follower pose not finite" line means the Pinpoint or a vision reset went bad: report it.
- [x] Autos no longer wait twice for the turret: `LaunchBallsCommand.skipTurretWait()` in `DynamicAuto`,
      `LeftWallAuto` (and `NoFlower`) and `Right3Tip`, which already wait for `isReadyToLaunch()` up to `READY_TIMEOUT_MS`.
- [ ] **Field check, auto turret wait:** in an auto, each `LaunchShot` "gate open" line (and the `LaunchBallsCommand`
      "Launch:" line) ends its reason with "turret wait skipped (auto already waited)", there is no "Turret not settled
      after ... firing anyway" line, and the "waited N ms" is only pre-stack / steady flywheel (about 250-400 ms, at most
      `MAX_STEADY_WAIT_MS`), i.e. the launch starts right after the auto's own ready wait. In TeleOp RB the note is absent.

## Indexed feed (2026-12-11)

- [x] `LaunchFeedMode.INDEXED` (now `DEFAULT_MODE`; set `DEFAULT_MODE` = STANDARD in Panels to go back): one ball at a
      time, the next one braked at sensor 4 until the slower flywheel motor has recovered (`LaunchBallsCommand.INDEXED_*`).
- [ ] **Bench (FlywheelTuner, 4 balls, 10 launches):** per launch 4 `LaunchShot` "ball N" lines; balls 1-3 "next ball
      stopped ... by sensor 4 edge" (a "touching" stop or "slid past sensor 4" now and then is OK; often = raise
      `INDEXED_TOUCHING_AFTER_DIP_MS` or lower `INDEXED_FEED_POWER`), ball 4 "no stop". Releases "recovered", not
      TIMEOUT; the slower motor at release within ~45 RPM. Watch on video that the stop never leaves a ball sitting in
      the dead zone, and that the LAST ball (started from standstill at sensor 4) always goes in (it was left behind
      at 0.5-0.6 power). If one does stay behind: `INDEXED_FEED_POWER` 1.0 is already the max, so set `INDEXED_MAX_STOPS`
      = 2 (no stop before the 4th ball) or go back to STANDARD, and add a "don't stop before the last ball" rule.
- [ ] **Bench, signals:** in the LaunchTrace (samples ending in `h` = holding), each ball's dip should start within
      ~50-100 ms of its release, and no dip should start while holding (= a ball went in on the stop). "contact NOT
      seen" on a ball that did go in = `INDEXED_CONTACT_DROP_RPM` (80) too high for that RPM; a stop before a ball went
      in (two dips per release, or a release followed by a ball and no dip) = too low.
- [ ] **Score it:** compare the spread of the 4 shots' landing points against STANDARD at the same spot (51.1 / 67.3 in).
      Expected burst: ball 1 contact ~+310 ms after the gate opens (unchanged), then one ball every ~240-290 ms
      (recovery ~170-200 ms + ~60-90 ms travel from sensor 4), so the last contact at ~+1.1 s and done at ~+1.6-1.7 s
      (STANDARD: done at ~+1.1 s). Tune `INDEXED_MIN_GAP_MS` / `INDEXED_RESUME_TOLERANCE_RPM` down if the shots stay
      consistent, to win the time back. Check the autos' timing still fits (`DynamicAuto` launches take ~0.5 s longer).
- [ ] **Field check:** an auto and a TeleOp run log "indexed feed" and "mode INDEXED" on the "Launch:" line, every
      launch ends "done (empty)", none at `MAX_FIRE_MS`; dpad right still cycles STANDARD -> RPM_GATED -> SLOW -> INDEXED.

## Shot table tuning (added 2026-11-18, reworked 2026-11-19, rows updated 2026-12-10)

After the 2026-12 rebuild the robot is 12.25 in wide (was 13): the 54.2 in tuning spot is
(41.875, 8) (48 - 6.125), the same place as `Poses.RED_START_AUDIENCE_WALL`. Distances are from the turret
axis (3.62 in behind the center) since 2026-12-06.

`SHOT_DISTANCES_IN` / `SHOT_RPMS` (12 rows since 2026-12-11): 32 / 37 / 42 / 47.1 / 51.1 / 54.2 / 60 / 67.3 / 75 /
80.5 / 86.0 / 90 in at 1400 / 1430 / 1440 / 1450 / 1460 / 1460 / 1510 / 1530 / 1610 / 1620 / 1660 / 1670 RPM (the code
comment above `SHOT_DISTANCES_IN` says where each row comes from; 32 in is too close for the hood angle). The gain
table (`GAIN_TABLE_*`) has the same 12 rows (P 0.0015 x 6 / 0.00125 / 0.00132 / 0.002 / 0.002 / 0.0035 / 0.0035, kS
0.0798839, kV 0.0004845027 (+10% on 2026-12-12 over the 2026-12-10 bench fit 0.00044045704 over 1400-1900 RPM); the 32-47.1 rows' P is seeded from
the 51.1 row, not tuned). RPM follows a smooth
curve through the rows (`SMOOTH_SHOT_CURVE`) and is extrapolated outside them (`EXTRAPOLATE_SHOT_RPM`, limited to
`MIN/MAX_SHOT_RPM` 1400 / 2000); gains hold the nearest end row. FlywheelTuner only edits rows within
`ROW_SNAP_IN` (3 in) of the robot. Press gamepad 1 Y at the end and copy the logged rows into code.

- [x] Old center-distance rows (47 / 52 / 66 / 88 in, ~2600-3200 RPM, 2026-11-18/19) replaced by the
      2026-12-08 retune after the rebuild and the hood-roller removal.
- [ ] Check the extrapolated close shots: the spot-1 poses (`RED_LAUNCH_AUDIENCE_CELL_1` (60, 12, 90) and its
      mirror) are ~47.1 in from the turret axis, below the table (~1467 RPM). Add a row there if they miss.
- [ ] **Tune the 60 / 75 in gain rows** (added 2026-12-10, seeded by interpolation): P for recovery, then check kV with Back.
- [x] kS / kV re-fit 2026-12-10 (two Back measurements at 1400 / 1900 RPM, kS fixed, line through the two powers): kS 0.0798839, kV 0.0004404570 in every row.
- [x] **Retune every row** (2026-12-10, new feedforward, FlywheelTuner): 1460 / 1460 / 1510 / 1530 / 1610 / 1660 RPM, P 0.0015 / 0.0015 / 0.00125 / 0.00132 / 0.002 / 0.0035, transfer 0.8 in every row (autos too).

- [x] **Tune the close rows** (2026-12-11): 32 / 37 / 42 / 47.1 in = 1400 / 1430 / 1440 / 1450 RPM (P 0.0015,
      transfer 0.8) at (60, 27.1 / 22.1 / 17.1 / 12, 90).
- [x] **32 in is too close for the fixed hood angle** (2026-12-11): most balls hit the CELL's bottom edge. Drivers
      shoot from ~37 in or farther. The 32 in row (1400) stays so the curve keeps falling below 37 in.
- [ ] Optional: a Driver Station warning ("too close") below ~35 in.
- [x] **Far rows tuned** (2026-12-11): 80.5 in = 1620 RPM at (122.2, 8, 90), 90 in = 1670 at (134.1, 8, 90)
      (P / transfer as the 75 / 86 rows).

## Autonomous paths (added 2026-12-11)

- [ ] **Field-test the 2026-12-17 Foresight tune** (`pedro/Constants.foresightConfig`, autotuned in the Pedro Quickstart
      project). Run DynamicAuto and watch for wobble between points: strafe P is 0.842 (0.731 was smooth, 0.889 wobbled on
      2026-12-10). Wobble: strafe P back to 0.731 / 0.270, or the 2026-12-10 tune (commented out above it). Also find out
      why max forward velocity measured 63 in/s instead of 81-85 (battery, floor, drivetrain): re-run the tuner on a
      full battery. Until then the intake drive-ins (speed fractions of it) are ~23% slower.
- [ ] **Check the AROUND clearance on the field** (`Poses.RED_CONTROL_AROUND_HIVE_AUDIENCE` / `_FAR`, back to two
      control points, now {23, 22} / {23, 122}; was {17, 50} / {17, 98}, then the single {24, 72}). Run DynamicAuto
      with AROUND at low `AUTO_DRIVE_SPEED_SCALE` and watch the gaps: RIGHT spot 2 <-> LEFT spot 2 (paper: 12 in
      from the HIVE frame, 10 in from the wall), from the GARDEN intake pose past the alliance-wall FLOWER (paper:
      ~3 in), RIGHT spot 1 / the RIGHT start -> LEFT spot 1 (paper: ~3 in from the HIVE corner; use THROUGH there
      if it is tight), and the gap to a partner parked in the LOADING ZONE (paper: 4.5 in to the zone tape from
      LEFT spot 2). Paper numbers and assumptions: `opmodes/auto/README.md`, section 6. Try blue too.
- [ ] **Test THROUGH on the field** (2026-12-11: one path via the lane waypoints `Poses.RED_THROUGH_HIVE_WAYPOINT_AUDIENCE`
      / `_FAR` (60, 32) / (60, 112), no stop at them). Start at low `AUTO_DRIVE_SPEED_SCALE`, then full speed:
      (1) clearance under the HIVE: the robot should run straight up x 60 at heading 90 / 270 (paper: 6.6 in from
      the frame triangle each side; check the base rails at x 47.3 aren't a bump, and nothing hangs low enough
      to touch the robot); moves to / from the alliance-wall FLOWER are the tightest (paper: 3.5 in arriving,
      4.4 in leaving, at the frame corner (47.3, 52.5)); (2) speed through the waypoints: the log should show
      one path per crossing and no hold at (60, 32) / (60, 112) (with `AUTO_MAX_DECEL_IN_PER_S2` on it slows,
      coasting, into each waypoint, see the next item); watch how much Foresight cuts
      the corners there (`pathSkip`) and whether it ever swings toward the frame or into the AROUND space
      (x < 45 beside the HIVE); the waypoint is skipped from RIGHT spot 1 / the RIGHT start / to LEFT spot 1;
      (3) the heading profile (since 2026-12-11: lane heading nearest the TARGET heading, turned on the first
      segment, see the next item);
      (4) park timing from the RIGHT side with `PARK_WINDOW_THROUGH_S` (5 s): time the GARDEN -> park LEFT
      (192 in on paper) and RIGHT spot 2 -> park LEFT trips from the log, and tune the window; (5) the final
      LEFT spot 3 trip from the GARDEN / wall FLOWER with THROUGH. Paper numbers: `opmodes/auto/README.md`,
      section 6a. Try blue too.

- [ ] **Field test: long-path decel limit only on long forward paths** (2026-12-12). `DriveSubsystem.AUTO_MAX_DECEL_IN_PER_S2`
      is now 0 (off) for every path (60 everywhere made the auto much slower: start -> GARDEN approach 1.10 -> 2.08 s,
      THROUGH 143 in 5.9 s), and only a path of at least `AUTO_LONG_PATH_MIN_IN` (60 in) that ends driving forward
      (heading within `AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG` 45 of the travel direction) gets
      `AUTO_LONG_PATH_DECEL_IN_PER_S2` (60), on its last segments covering `AUTO_LONG_PATH_DECEL_SPAN_IN` (100 in).
      With today's poses that is only DynamicAuto THROUGH from the LEFT side to the alliance-wall FLOWER / GARDEN
      approach (log: "long-path decel: 60 in/s^2 on segments 2-3/3"). Check: (1) the forward THROUGH back to the
      alliance-wall FLOWER (e.g. LEFT spot 2 -> wall FLOWER) stops without lifting the back wheels, and note its time;
      (2) every other path logs "long-path decel: no (...)" and is as fast as before the 60-for-everything run
      (start -> GARDEN approach ~1.1 s; RIGHT -> LEFT THROUGH, AROUND, Right3Tip, LeftWallAuto unchanged);
      (3) tune: lower `AUTO_LONG_PATH_DECEL_SPAN_IN` (0 = last segment only) if the lane coast is too slow, but on
      the ~40 in last segment alone it still brakes hard from ~75 in/s; raise `AUTO_LONG_PATH_MIN_IN` or set
      `AUTO_LONG_PATH_DECEL_IN_PER_S2` 0 to turn it off. If a long sideways / backward run ever lifts a wheel, set
      `AUTO_LONG_PATH_FORWARD_ONLY` false.
- [ ] **Field test: THROUGH at full speed with the new heading rule, no tip** (2026-12-11, after the robot tipped
      going RIGHT spot 2 -> LEFT spot 2: it held 90 up the lane and spun 180 deg over the last ~25 in while braking
      at full speed). Now the lane heading is the one nearest the target heading and the big turn is done on the
      first segment (`DynamicAuto.THROUGH_ENTRY_TURN_FRACTION` 0.9), only a turn of at most 90 deg after the lane;
      and every auto sets Foresight's decel limit (`DriveSubsystem.AUTO_MAX_DECEL_IN_PER_S2` 60, off since 2026-12-12,
      see the long-path item above: paths coast to
      each segment end at about the natural ~33 in/s^2 instead of full power then a ~140 in/s^2 brake). With
      `AUTO_DRIVE_SPEED_SCALE` 1.0 run RIGHT spot 2 <-> LEFT spot 2 and RIGHT spot 1 <-> LEFT spot 1 (DynamicAuto
      THROUGH, Right3Tip park THROUGH): the log line should read "lane heading 270" for RIGHT -> LEFT spot 2
      ("turns +/-180 / 0 deg"); watch that the turn is done before the lane (heading lag at speed: lower
      `THROUGH_ENTRY_TURN_FRACTION` if it is still turning at (60, 32), paper clearance stays >= 3.7 in down to
      0.75), no wheel lift at the end. Then tune: `AUTO_MAX_DECEL_IN_PER_S2` (lower = full power ends earlier,
      gentler; 0 = off = the old hard brake; the realized decel can't go above the natural ~33 in/s^2 while
      coasting), `AUTO_BRAKE_AGGRESSION` (1.0) only if the final brake is still harsh. `AUTO_MAX_ACCEL_IN_PER_S2`
      is off: Pedro 3.0.2 caps the target at measured speed + accel x dt, which with the feedforward coast
      controller barely speeds the robot up; if you try it, try it on blocks first. Check path times didn't get
      too long: compare the crossing / park times in the log with today's (e.g. 143 in RIGHT spot 2 -> LEFT
      spot 2), the intake drive-ins (they coast into the intake pose now: does the GARDEN sweep still reach the
      wall?) and `PARK_WINDOW_S` / `PARK_WINDOW_THROUGH_S`; also check the 30 s budget of Right3Tip.

- [ ] **Field test: LeftWallAuto HIVE tip-up settle** (added 2026-12-12). `LeftWallAuto.HIVE_UP_SETTLE_MS` (1500):
      after HiveState sees the LEFT CELL change down -> up, no launch for that long. Run `LeftWallAuto` /
      `NoFlower` with a partner tipping the HIVE: (1) log `HIVE settle START` (with how long ago the CELL came up)
      then `HIVE settle done` and the launch only after the HIVE is fully up; (2) shorten the time if the HIVE
      settles sooner, lengthen it if a launch still goes in while it moves; (3) a TIP seen while driving to LEFT
      spot 2 shortens the wait at arrival; (4) the second launch after the FLOWER has no wait unless the HIVE
      tipped again; (5) near the end of the auto a settling CELL in the park window parks instead.
- [ ] **Test Right3Tip on the field with a partner** (added 2026-12-11). Run it with the partner's LEFT-side
      auto: (1) the start launch fires at once (RIGHT CELL up at the match start); (2) at the RIGHT spot the log's
      `CELL check` line shows a fresh reading, and the robot waits while the CELL is down and launches when the
      partner tips it back (the TIP shows as `HIVE up CELL changed`); (3) check the 30 s budget: about 21 s
      (spot 2, AROUND) / 23 s (THROUGH) on paper with no waiting, so only ~7-9 s of waiting for the partner in
      total; time each leg from the log; (4) park timing to `RED_PARK_RIGHT` (on the LEFT half: AROUND ~85 in,
      THROUGH 152 / 164 in from spot 1 / 2) against `PARK_WINDOW_S` 3 s / `PARK_WINDOW_THROUGH_S` 5 s, and whether
      AROUND meets the partner (it runs through the space beside the HIVE); (5) RIGHT spot 1 vs 2; try blue too.
- [ ] **Test the DynamicAuto final trip and park window on the field** (added 2026-12-11). (1) Last intake
      at the rear-wall FLOWER (LEFT side): the log says `final launch at LEFT spot 3 (on the LEFT side)` and it
      goes there (straight line) and does the first-visit check; (2) last intake at the GARDEN / alliance-wall
      FLOWER: `last intake on the RIGHT side: back to <plan point>, no LEFT spot 3`, the TIP check runs there and
      it never drives toward the LOADING ZONE; (3) park window (`PARK_WINDOW_S` / `PARK_WINDOW_THROUGH_S`): an
      intake running then stops and parks (bar down: backs out first), a wait at a launch point (CELL down,
      launcher not ready, settle, TIP check) ends in a park with no launch, a launch already running finishes
      then parks; check it still parks in time from the GARDEN with THROUGH.
- [ ] **Field-test the FLOWER push-in (2026-12-12)** (`DynamicAuto.FLOWER_PUSH_IN_*`, DynamicAuto both FLOWERS,
      LeftWallAuto, Right3Tip): the ball that sat between the robot and the bar after the back-out gets pulled
      in at both FLOWERS (log `FLOWER push-in end: ..., N -> N+1 artifacts`); the bar doesn't catch the FLOWER
      when it comes back in (the back-out ends `BACK_OUT_END_TOLERANCE_IN` 6 in before the approach, so ~6 / 8 in
      out of the wall / rear FLOWER, minus 2.5); the time it adds (`ms` in the end line, ~0.5-1 s expected) and
      whether it ends "done" rather than "stalled" / "timed out"; tune `FLOWER_PUSH_IN_IN` / `_SPEED_FRACTION` /
      `_HOLD_MS`. Check no 5th ball comes in when it reads 3 and two were trapped.
- [ ] **Autos launch like TeleOp (2026-12-12, all autos):** no pre-launch wait (`DynamicAuto.WAIT_BEFORE_LAUNCH`
      false: no `READY_TIMEOUT_MS` / settle / vision-correction wait), `LaunchBallsCommand`'s own steady-flywheel
      and turret waits, the vision correction without the snap (`SNAP_WHEN_STILL_IN_AUTO` / `WAIT_FOR_CORRECTION_IN_AUTO`
      false), and `LaunchRelocalizeCommand` after each launch (`ENABLED_IN_AUTO` true). Field test: time from the
      arrival / CELL up to the gate opening (log `launching at once` -> `LaunchShot` gate-open line) and hits per
      launch vs the 2026-12-11 runs and vs TeleOp at the same spots; whether the turret wait ever hits
      `MAX_TURRET_WAIT_MS`. Relocalize in auto: the `LaunchRelocalize` lines after each launch (moved N in /
      already within / dropped: a path was already running) and that the next path doesn't jerk at its start;
      a dropped one should never happen. If the hits get worse, switch parts back one at a time in Panels.
- [ ] **No Pedro hold in the autos (2026-12-12, `DynamicAuto.HOLD_POSITION` false, now really applied in all
      three autos):** path ends stop with the motors braked, and the launches happen with the robot braked, not
      held. Field test: the robot stops cleanly at each path end (no drift / roll-on, no lifted wheels; check the
      pose in the next path's log line vs the target), stays put while launching (also when bumped), the FLOWER
      push-in / back-out / GARDEN legs still end (`path done` / `stalled`, no PATH TIMEOUT), the turn in place at
      an intake approach still works, and parking ends stopped. GARDEN: the intake pose is 1.5 in past the
      alliance wall so the hold pushes against it during `GARDEN_WAIT_MS`: since 2026-12-12 the GARDEN drive-in
      still holds its end (`DynamicAuto.GARDEN_HOLD_AT_INTAKE`, DynamicAuto + Right3Tip); check the corner POLLEN comes in.

- [ ] **New hood (2026-12-11): compression 2 mm + 1 mm at the backspin roller (was 2 + 3.7).** Every row needed about
      +6.8 %: tuned 37 / 42 / 46.2 / 51.1 / 54.2 / 60 / 67.3 / 75 / 80.5 / 86 / 90 in = 1530 / 1540 / 1550 / 1560 / 1565 / 1613 / 1640 / 1720 / 1730 / 1773 / 1780 (60 in at (105.5, 20, 90)); the other rows are old x 1.068 in `SHOT_RPMS`.
      42 in confirmed (1540 vs 1538 scaled); score the autos' spots. With only 3 mm of
      compression, ball-size variation matters more: caliper 10-20 POLLEN if the spread grows.

## Before competition

- [x] **DynamicAuto: parking trumps launching (2026-12-11).** In the park window it no longer keeps going to
      launch when it holds artifacts (the old `launchTakesPriority` / `hurryToLaunch`, which cut intakes short
      to go launch); it parks, letting only a launch already running finish. Field check: the test item above.

- [x] **After the 2026-12 tuning days** (done 2026-12-12): every test / tuning OpMode `@Disabled` again,
      `PowerMonitorSubsystem.ENABLED` and `LaunchBallsCommand.LOG_RPM_TRACE` false (both still in Panels for practice runs).
- [x] **Moving-shot flag carries over (2026-12-10; fixed: reset to false in `initTeleop()` and `initAuto()`).** `LaunchReadinessCommand.ENABLE_MOVING_SHOT_COMPENSATION`
      (operator X) is never reset at OpMode start: left on, the next auto shoots with moving-shot lead and no
      shot latch. Reset it in `initAuto()` (and probably `initTeleop()`).
- [ ] **RPM trim past the clamp (2026-12-10).** The trim is added after `MIN/MAX_SHOT_RPM`, so a shot can reach
      2100 RPM; clamp after the trim if that matters.

- [x] **Re-add `@Disabled`** to every test / tuning OpMode (2026-11-21: `FlywheelTuner`, `FlywheelBenchTuner`,
      `LaserIntakeTuner`, `CameraLaunchTuner`, `IntakeTransferRattleTest`, `TurretVisionTuner`, `OdometryDriftTest`,
      `HoldPoseCurrentTest`; the rest already were). Only DynamicAuto, LeftWallAuto, LeftWallAutoNoFlower, Right3Tip (added 2026-12-11) and
      IncredibotsMecanumDrive show on the DS. Panels is illegal in matches (R704). (Four were enabled again for
      the 2026-12 tuning days, see the item above.)
- [x] ~~Continue camera tuning at `rightstart` (2026-11-18).~~ Moot: CameraLaunchTuner was removed on 2026-12-06.
- [x] **CameraLaunchTuner** removed 2026-12-06 (abandoned for manual FlywheelTuner tuning). Old item:
      **CameraLaunchTuner first run (2026-11-17).** On the robot: check INIT shows sensors with nothing
      moving, both flywheel encoders read sensibly, the laptop handshake fires only when stable, the
      refill is refused after a burst until review/X, and LT clearing works. Then a manual-review run
      at one spot before trying `--reviewer openai/anthropic`. Promote validated values by hand (`export`).
- [x] **Intake bar positions.** Retuned 2026-11-16 (`LEFT/RIGHT_RAISED/LOWERED`); CLAUDE.md updated 2026-12-10.
- [x] **Intake bar naming (2026-11-16).** Fixed: formula `RAISED + f * (LOWERED - RAISED)`;
      0.120 / 0.840 is DOWN (seen on the robot), so `LEFT/RIGHT_RAISED = 0.640 / 0.320`.
- [x] Jam detector removed 2026-12-06 (off since 2026-11-20; it relied on the old top laser).
