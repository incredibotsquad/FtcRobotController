# TODO

Open work items. Check items off (or delete them) when done; add the date when you add one.

## POLLEN-only transfer (rebuilt 2026-12)

Entry beam break (`intakeBeamBreak`) + 4 analog slot sensors (`ballSensor1`-`4`, bottom to top); the
count is read off the sensors (+ the gap ball), fills use the BEAM_CLEAR rule in `SmartIntakeCommand`.
Bench tool: `PollenTransferTest` (its own `pollen_transfer_test` config).
- [ ] **Robot configuration (2026-12-06).** Device names the code needs: `intakeBeamBreak` (digital),
      `ballSensor1`-`ballSensor4` (analog), `transferMotor` with its encoder cable, `intakeMotor`.
- [ ] **Slot sensor baselines.** `IntakeSubsystem.BALL_SENSOR_BASELINE_MM` = {99, 98, 113, 94} from the
      bench; re-measure on the assembled robot (PollenTransferTest INIT, transfer empty) if anything moved.
- [ ] **First ball not gripped (2026-12-02 bench).** With hand feeding, the first ball often sat in the
      beam without touching the transfer ("ball not gripped, NOT counted"). Check that the intake roller
      pushes it in on the robot; if not, move the beam break to where the transfer grips the ball.
- [ ] **Grouped balls (2026-12-06).** Touching balls go through the entry beam as one; the pair-time and
      all-4-sensors rules fix most undercounts, but 3 fast-fed balls can read 4 (accepted: overcount is the
      safe side). Real fixes if it costs balls in matches: entry beam off the ball's centre line, or faster
      entry runs so balls separate.
- [ ] **Check the gap flag.** After each intake the newest ball waits in the gap (no sensor) and is
      counted by `IntakeSubsystem`; check the count against reality after 1/2/3 balls, after a launch,
      and after operator BACK (reverse), log tag `IntakeCount`.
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

## Shooting on the move (added 2026-12-06, ideas from Stealth Robotics' ShotCalculator)

Code ready 2026-12-07 (`LaunchReadinessCommand`, operator X toggles `ENABLE_MOVING_SHOT_COMPENSATION`):
turret-axis velocity incl. rotation, flight-time table, iterated lead, pose predicted
`MOVING_LATENCY_S` ahead, smoothed velocity / turn rate, speed / turn limits.
- [x] **Measure flight times** per row (video, 2026-12-09): `FLIGHT_TIME_S` = 0.32 / 0.43 / 0.73 / 0.82 s
      (medians of balls that went in, from (60, 8) / (41.875, 8) / (12, 12) / (132, 12)).
- [ ] **Re-check the 67 / 86 in flight times** (0.73 / 0.82 s): ~1.7x what the near-equal exit speed
      predicts; re-film (12, 12) and (132, 12) in real-time video (no slow motion) and compare.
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
- [ ] **Set the spacing with transfer power** (`SmartIntakeCommand.LAUNCH_TRANSFER_POWER`): spacing
      >= 2-3x recovery, without the last ball stalling in the dead zone.
- [ ] **Pre-ball boost:** full power timed from sensor 4 + the measured delay, for about the recovery time.
- [ ] **Ball-1 offset** if shot 1 still hits low (rollers at rest, starts from rest at the gate).
- [ ] **Dead zone:** look at a driven roller/flap so the last/lone ball arrives at transfer speed.
- [ ] **Hood rollers:** light and free-spinning (spin by hand, coast evenly).
- [ ] **Caliper 10-20 POLLEN**; check the 30A tread each event; buy spare 30A wheels.
- [ ] **Repeat at 12.0 / 12.8 / 13.5 V**, then rebuild `SHOT_DISTANCES_IN`/`SHOT_RPMS` from burst means.
- [ ] Optional: A/B test 70A Rhino (3601) wheels (both wheels, compression re-set).

## Shot table tuning (added 2026-11-18, reworked 2026-11-19)

After the 2026-12 rebuild the robot is 12.25 in wide (was 13): the 52 in tuning spot is now
(41.875, 8) (48 - 6.125), the same place as `Poses.RED_START_AUDIENCE_WALL`.

The shot and gain tables now have four tuning points, 47 / 52 / 66 / 84 in. RPM is interpolated
between points and **extrapolated** outside them (`EXTRAPOLATE_SHOT_RPM`, limited to
`MIN/MAX_SHOT_RPM`); gains hold the nearest end row. Add a row (same index in `SHOT_DISTANCES_IN`,
`SHOT_RPMS` and every `GAIN_TABLE_*` array) when a spot needs its own tuning: FlywheelTuner only edits
rows within 3 in of the robot. Press gamepad 1 Y at the end and copy the logged rows into code.

- [x] **47 in** row: 2607 RPM, P 0.0015, kV 0.0003156 (tested at 60, 8 = 47.5 in: 2614 RPM, 2026-11-18).
- [x] **52 in** row: 2698 RPM, P 0.001, kV 0.0003102 (retuned at 41.5, 8 = 51.0 in: 2679 RPM, 2026-11-19).
- [x] **66 in** row: 2928 RPM, P 0.0005, kV 0.00031 (tested at 12, 12 = 64.8 in: 2905 RPM, 2026-11-19).
- [x] **88 in** row: 3220 RPM, P 0.001, kV 0.0003144 (retuned with kV from the (132, 12) area: 3197 RPM there, 2026-11-19).
- [ ] Check the extrapolated close shots: auto spots at ~43.5 in (RIGHT/LEFT_SPOT_2). Add a row there if
      they miss. (The ~32 in LEFT spot 3 at the rear-wall FLOWER was removed on 2026-11-20.)
- [ ] kS is 0.16 in every row; only re-fit with steady-state data at two speeds.

## Before competition

- [ ] **After the 2026-12 tuning days:** `@Disabled` again on `FlywheelTuner`, `FlywheelBenchTuner`,
      `ServoPositionTuner` and `PollenTransferTest`; `PowerMonitorSubsystem.ENABLED` back to false
      (loop time; on since 2026-12-06 for the per-subsystem PowerLog / PowerSummary).
      Also `LaunchBallsCommand.LOG_RPM_TRACE` back to false (on for the flywheel tests).

- [x] **Re-add `@Disabled`** to every test / tuning OpMode (2026-11-21: `FlywheelTuner`, `FlywheelBenchTuner`,
      `LaserIntakeTuner`, `CameraLaunchTuner`, `IntakeTransferRattleTest`, `TurretVisionTuner`, `OdometryDriftTest`,
      `HoldPoseCurrentTest`; the rest already were). Only DynamicAuto, LeftWallAuto, LeftWallAutoNoFlower and
      IncredibotsMecanumDrive show on the DS. Panels is illegal in matches (R704).
- [ ] **Continue camera tuning at `rightstart` (2026-11-18).** Resume run `20261118-001849-rightstart`
      (validation streak 1/3, starting settings s-06f97d39e66a, 2 calibration examples saved). Watch for
      a late 4th ball coming in under: if it keeps happening, fix the dead zone (or try the last-ball
      kick) before tuning RPM further.
- [x] **CameraLaunchTuner** removed 2026-12-06 (abandoned for manual FlywheelTuner tuning). Old item:
      **CameraLaunchTuner first run (2026-11-17).** On the robot: check INIT shows sensors with nothing
      moving, both flywheel encoders read sensibly, the laptop handshake fires only when stable, the
      refill is refused after a burst until review/X, and LT clearing works. Then a manual-review run
      at one spot before trying `--reviewer openai/anthropic`. Promote validated values by hand (`export`).
- [ ] **Intake bar positions.** Retuned 2026-11-16 (`LEFT/RIGHT_RAISED/LOWERED`); CLAUDE.md still
      calls them placeholders. Confirm and update.
- [x] **Intake bar naming (2026-11-16).** Fixed: formula `RAISED + f * (LOWERED - RAISED)`;
      0.120 / 0.840 is DOWN (seen on the robot), so `LEFT/RIGHT_RAISED = 0.640 / 0.320`.
- [x] Jam detector removed 2026-12-06 (off since 2026-11-20; it relied on the old top laser).
