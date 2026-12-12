# DynamicAuto changes: shorter waits, LEFT spots 3 and 4, final launch

> **Update 2026-11-20:** the LEFT spot 3 described below (at the rear-wall FLOWER's approach) was
> unused and has been removed. The final-launch spot described as LEFT spot 4 is now **LEFT spot 3**
> (`LaunchPoint.LEFT_SPOT_3`, `Poses.RED_LAUNCH_FAR_CELL_3`, `DynamicAuto.FINAL_LAUNCH_AT_LEFT_SPOT_3`).
> The rest of this page is the original change note and keeps the old names.

> **Current state (checked against the code 2026-12-10).** Values in the change note below that have moved since:
>
> | Setting | In the note | Now |
> |---|---|---|
> | `INTAKE_TIMEOUT_MS` (GARDEN wait) | 1200 | gone: `GARDEN_WAIT_MS` **1000**, holding at the intake pose |
> | `FLOWER_WAIT_MS` | 1200 | **2000** |
> | `ROCK_COUNT` | 1, back to 2 | **0** (no rocking) |
> | `MAX_FIRE_MS` | 1500 | **3000** (launch ends once every slot sensor and the entry beam are clear `CLEAR_MS` 500) |
> | `RED_GARDEN_INTAKE` | y 7 | **(6.5, 6.125, 180)**, along the audience wall facing the alliance wall |
> | AROUND control point | `_AUDIENCE` / `_FAR` {17, 50} / {17, 98} | single `RED_CONTROL_AROUND_HIVE` {24, 72} from 2026-11-07 (clipped the HIVE corner), then since 2026-12-11 two points again: `_AUDIENCE` / `_FAR` **{23, 22} / {23, 122}** (see section 6) |
> | THROUGH | waypoints | since 2026-12-11 **one path** of straight lines via the HIVE lane waypoints `Poses.RED_THROUGH_HIVE_WAYPOINT_AUDIENCE` / `_FAR` **(60, 32) / (60, 112)**, no stop at them (2026-12-10 to 12-11: separate paths via RIGHT spot 1 and LEFT spot 1); used for every side-changing move (the final LEFT spot 3 trip from the RIGHT side too, until that trip became LEFT-side only, see below); park window `PARK_WINDOW_THROUGH_S` **5 s** from the RIGHT side (see section 6a) |
> | THROUGH heading, auto accel / decel | lane heading 90/270 nearest the start heading, turned by the first waypoint; the rest of the turn (up to 180 deg) after the second waypoint; Foresight at full power then a hard brake at every path end | since 2026-12-11 (a tip: RIGHT spot 2 -> LEFT spot 2 held 90 up the lane, then spun 180 deg over the last ~25 in while braking at full speed) the lane heading is the one **nearest the target heading** (0/180 target: nearest the start heading), the big turn is done on the **first segment** (`THROUGH_ENTRY_TURN_FRACTION` 0.9 of the way to the first waypoint), only the small rest (at most 90 deg) after the second; a robot starting in the lane past the first waypoint keeps the old rule. Paper clearance unchanged (HIVE frame min 3.5 in, alliance-wall FLOWER moves 4.0-4.9 in, no AROUND-space intrusion). Every auto also sets `DriveSubsystem.AUTO_MAX_DECEL_IN_PER_S2` **60** (Foresight `maxDecelerationConstraint`: coast to each segment end instead of full power then brake), `AUTO_MAX_ACCEL_IN_PER_S2` **0 = off** (Pedro's cap would keep the robot from speeding up), `AUTO_BRAKE_AGGRESSION` 1.0 at START, reset at the start and end of every auto; logged in the START line |
> | Auto decel limit | `AUTO_MAX_DECEL_IN_PER_S2` 60 on every path | since 2026-12-12 **off for every path** (`AUTO_MAX_DECEL_IN_PER_S2` 0: with 60 everything got much slower, start -> GARDEN approach 38 in 1.10 s -> 2.08 s, THROUGH 143 in 5.9 s) and **only long forward paths** get `DriveSubsystem.AUTO_LONG_PATH_DECEL_IN_PER_S2` **60**: total length >= `AUTO_LONG_PATH_MIN_IN` **60** in (every same-side move is under 61 in, every crossing 67 in or more) and, at the end of the last segment, heading within `AUTO_LONG_PATH_FORWARD_TOLERANCE_DEG` **45** of the travel direction (`AUTO_LONG_PATH_FORWARD_ONLY` true; a forward THROUGH LEFT -> alliance-wall FLOWER lifted the back wheels when braking, backward RIGHT -> LEFT was fine); never on speed-capped drive-ins. Applied as a Pedro modifier on the last segments covering `AUTO_LONG_PATH_DECEL_SPAN_IN` **100** in (Foresight caps by the current segment's remaining length: on THROUGH's 39 in last segment alone the robot enters at ~80 in/s and still brakes hard from ~75), so THROUGH LEFT -> GARDEN / alliance-wall FLOWER approach gets it on the lane + last segment, first segment fast. Pedro's PathTracker applies it when the segment starts and restores the previous value at the path end / next path / hold. Each path's log line ends with "long-path decel: ..." (applied or why not). With today's poses nothing in Right3Tip or LeftWallAuto qualifies |
> | Final launch after the last intake | always LEFT spot 4 (now spot 3) | since 2026-12-11 **LEFT spot 3 only from the LEFT side** (robot on the LEFT half when the last intake point and its delay are done, e.g. the rear-wall FLOWER; no HiveState check first, the usual first-visit check there). From the RIGHT side (GARDEN, alliance-wall FLOWER) never: back to the plan's current launch point, normal TIP check (a partner may be parked in the LOADING ZONE). Logged as `final launch at LEFT spot 3 (on the LEFT side)` / `last intake on the RIGHT side: back to ..., no LEFT spot 3`. The THROUGH and frame-route branches of that trip (RIGHT side only) are gone |
> | Park window | parks only if it can't launch soon; otherwise launching won (cut intakes short to go launch) | since 2026-12-11 **parking trumps launching**: in `PARK_WINDOW_S` / `PARK_WINDOW_THROUGH_S` no new launch and no drive to a launch point. A launch already running finishes, then it parks; an intake in progress stops (backs out first with the bar down); waits at a launch point (CELL, launcher, settle, TIP check) and plan delays end there |
> | Turret lock | on by default | **off** by default; `initAuto()` clears it |
> | Turret wait before a launch | (none in `LaunchBallsCommand`) | since 2026-12-10 `LaunchBallsCommand` waits for the turret (`WAIT_FOR_TURRET_SETTLED`, up to `MAX_TURRET_WAIT_MS` 1000) after the auto had already waited for `isReadyToLaunch()` (same turret estimate, up to `READY_TIMEOUT_MS` 1500), so up to ~2.5 s; since 2026-12-11 the autos (`DynamicAuto`, `LeftWallAuto`/`NoFlower`, `Right3Tip`) build it with `.skipTurretWait()`: only the auto's own wait, then the steady-flywheel wait / pre-stack as before (gate-open log: "turret wait skipped (auto already waited)"). TeleOp RB and FlywheelTuner keep the turret wait |
| HIVE tip-up settle (left wall autos) | `LeftWallAuto` / `NoFlower` launched as soon as HiveState said the LEFT CELL was up, often while the HIVE was still tipping up | since 2026-12-12 no launch until `LeftWallAuto.HIVE_UP_SETTLE_MS` **1500** (0 = off) after HiveState saw the CELL change down -> up (`HiveState.getUpCellChangedAtMs`: timed from the TIP, not the arrival; restarts if the CELL drops meanwhile; no wait if no change was seen). The launcher / settle / vision-correction checks run during it; `READY_TIMEOUT_MS` counts from its end, so it can't cut the settle short. In the park window a settling CELL counts as can't launch (park). Logs `HIVE settle START / CANCELLED / done`, DS status "CELL came up N ms ago, letting the HIVE settle". `DynamicAuto` and `Right3Tip` unchanged |
| Vision correction at the launch | applied as far as it had converged when the gate opened (SMOOTHING 0.1, only after TURRET_STILL_MS 400 still: ~1/3 on the RIGHT side, none on the LEFT, 2026-12-11 logs) | since 2026-12-11 every auto launch (`DynamicAuto`, `LeftWallAuto`/`NoFlower`, `Right3Tip`) also waits for `TurretVisionCorrection.isCorrectionReady()` after the CELL is up, the launcher ready and the robot settled (`WAIT_FOR_CORRECTION_IN_AUTO`, up to `CORRECTION_WAIT_TIMEOUT_MS` 600; skipped when off / `ENABLED_IN_AUTO` false / no Limelight, or after `CORRECTION_WAIT_BLIND_MS` 200 with our HIVE not in view; `READY_TIMEOUT_MS` 1500 still fires anyway; the park window still wins). Standing still, the correction snaps to the mean of 5 agreeing clean frames (`SNAP_WHEN_STILL_IN_AUTO`) and is held while the turret re-aims. `ENABLED_IN_AUTO` false = odometry-only auto shots. Logs: `vision correction wait: ready after N ms / TIMEOUT / skipped (...)`, and the applied correction / frames / converged in the `LaunchShot` "shot latched" line |
| FLOWER push-in (all FLOWER autos) | after the bar-down back-out at a FLOWER the bar went straight up; one ball often sat between the robot and the bar and was left behind | since 2026-12-12 `DynamicAuto` (both FLOWERS), `LeftWallAuto` and `Right3Tip` first drive `DynamicAuto.FLOWER_PUSH_IN_IN` **2.5** in (0 = off) back toward the FLOWER (along approach -> intake, from where the back-out ended) at `FLOWER_PUSH_IN_SPEED_FRACTION` **0.3**, bar down, intake running; it ends at the path end (`ROCK_END_TOLERANCE_IN`), on a stall (`STALL_*`), on full, or after `FLOWER_PUSH_IN_TIMEOUT_MS` **1500**; then `FLOWER_PUSH_IN_HOLD_MS` **200** (skipped on full), then the bar goes up as before. Skipped when the count reads 4 (the intake motor is stopped and a 5th at the beam gets the FULL eject: no pushing against it) and in the park window. Park window during it: DynamicAuto parks (bar up), LeftWallAuto / Right3Tip park or, if they can launch, raise the bar and go launch. Adds ~0.5-1 s per FLOWER. Logs `FLOWER push-in start / skipped / end` (how, count before -> after, ms); DS `Last FLOWER push-in`. GARDEN unchanged |
| Launch like TeleOp (all autos) | once the CELL was up (TIP check passed etc.) the auto waited for `isReadyToLaunch()` (up to `READY_TIMEOUT_MS` 1500), the settle check (`SETTLE_TIMEOUT_MS` 1000) and the vision correction (`WAIT_FOR_CORRECTION_IN_AUTO`, snap when still), then launched with `.skipTurretWait()`; no `LaunchRelocalizeCommand` | since 2026-12-12 (`DynamicAuto`, `LeftWallAuto`/`NoFlower`, `Right3Tip`) **`LaunchBallsCommand` is scheduled at once** when the strategy says launch (CELL up / TIP check / `HIVE_UP_SETTLE_MS` / park window unchanged), as TeleOp's RB, with its own steady-flywheel and turret waits (`DynamicAuto.WAIT_BEFORE_LAUNCH` false; true = the old wait and `skipTurretWait()`). `TurretVisionCorrection.SNAP_WHEN_STILL_IN_AUTO` / `WAIT_FOR_CORRECTION_IN_AUTO` false (plain smoothing, as TeleOp; `ENABLED_IN_AUTO` still true). `LaunchRelocalizeCommand.ENABLED_IN_AUTO` true: X/Y reset to the Limelight after each standstill launch, applied when the launch ends before the next path is built (`Incredibot.applyLaunchRelocalizeNow()`; dropped, never applied, if a path is already running). Log: `launching at once (as TeleOp RB ...)`. The two rows above (turret wait, vision correction) describe the old behavior |
| Hold at path ends (all autos) | Pedro held the pose at every path end and while launching: `beginMatch()` set `follower.holdEnd` back to true, so `DynamicAuto.HOLD_POSITION` false was ignored (Right3Tip copied it; LeftWallAuto always held) | since 2026-12-12 **no hold**: `HOLD_POSITION` **false**, applied in `DynamicAuto`, `LeftWallAuto`/`NoFlower` and `Right3Tip` (`holdEnd` = `HOLD_POSITION` at START). Path ends stop with the motors braked; every "hold here" (start launch, plan delays, FLOWER push-in end, LEFT spot 3 park, ...) is a stop + brake; launches happen braked, as TeleOp (`LAUNCH_HOLD_ENABLED` off). Only the turn in place at an intake approach still holds, until the heading is reached. `RELEASE_HOLD_AFTER_PARK` still ends an unfinished park path after `PARK_RELEASE_MS`. `HOLD_POSITION` true = the old hold |
>
> Also new since the note: `LAUNCH_FROM_START` (launch the preloads from the start pose), `GARDEN_DRIVE_IN_SPEED_FRACTION`,
> `REFILL_BEFORE_LAUNCH`,
> `AUTO_DRIVE_SPEED_SCALE`; see CLAUDE.md for the full DynamicAuto behavior.
>
> Known issues below: 1 and 2 were at the old LEFT spot 3, which no longer exists. 3 (HIVE out of view at RIGHT
> spot 2) should be gone now that the Limelight is on the turret (2026-12), not re-checked. 4 no longer applies:
> `EMPTY_CONFIRM_MS` is gone (POLLEN-only transfer, 2026-12-06). 5 was reverted on 2026-11-18.

This update makes `DynamicAuto` spend less time standing still. It also adds two new launch spots on
the LEFT side, with a final launch that runs automatically after the last intake.

All pose values are red-frame `{x, y, headingDeg}` and are rotated 180° for blue, as before.

## What changed

### 1. Shorter waits (timing values)

| Setting | File | Before | Now | What it controls |
|---|---|---|---|---|
| `INTAKE_TIMEOUT_MS` | `DynamicAuto` | 2500 | **1200** | How long the robot waits at the GARDEN for more balls |
| `FLOWER_WAIT_MS` | `DynamicAuto` | 2000 | **1200** | How long the robot waits at a FLOWER |
| `ROCK_COUNT` | `DynamicAuto` | 2 | **1**, back to **2** | Rocks back and forward at the GARDEN |
| `MAX_FIRE_MS` | `LaunchBallsCommand` | 3000 | **1500** | Longest a launch can take when the count misses a ball leaving |

Why these mattered:

- **GARDEN:** the 4th ball usually can't be reached from the intake pose, so the robot always
  waited the whole timeout. The rocking afterwards picks the 4th ball up anyway.
  (Since 2026-11-17 the GARDEN uses no bar, `GARDEN_NEEDS_BAR = false`: the intake pose moved
  closer to the wall (y 15 -> 11 -> 9) and the robot rocks from the intake pose, `ROCK_COUNT` 2,
  stopping as soon as the count reads 4.)
- **FLOWERs:** the robot rarely gets to 4 balls there, so it always waited the whole time.
- **Launch:** the top beam break sometimes misses a ball leaving, so the count sticks above 0.
  The launch then lasted the full backstop time after the robot was already empty.

### 2. Fix: auto randomly driving slowly

The 40% speed limit used for the slow intake drive-in and the rocking is written into Pedro's shared
`Constants.foresightConfig`. Pedro only resets it when the next path starts. If a run was stopped
during one of those slow paths, the 40% limit stuck for every later run until the app restarted.

`DynamicAuto.runOpMode()` now resets `maxPathSpeed` to "no limit" at the start of every run.

### 3. New launch spots: LEFT spot 3 and LEFT spot 4

`LaunchPoint` now has `LEFT_SPOT_1`, `LEFT_SPOT_2`, `LEFT_SPOT_3`, `LEFT_SPOT_4`, `RIGHT_SPOT_1` and
`RIGHT_SPOT_2`. Spots 3 and 4 both launch into the LEFT CELL.

| Spot | Red pose | Distance to the CELL | Notes |
|---|---|---|---|
| **LEFT spot 3** | (48, 120, 270°) | ~32 in | The rear-wall FLOWER's approach position (`RED_LEFT_FLOWER_APPROACH` x, y), with LEFT spot 2's heading (`RED_LAUNCH_FAR_CELL_2`), so it faces the HIVE. It has no array of its own: tuning either of those moves it. Pick it in INIT like any other spot. |
| **LEFT spot 4** | (16, 116, 315°) `RED_LAUNCH_FAR_CELL_4` | ~51 in | The final launch spot (see 4). |

Spot 3 is closer than the shot table starts (42 in), so the launcher uses the table's nearest RPM there.

### 4. Final launch at LEFT spot 4 after the last intake

New setting: `DynamicAuto.FINAL_LAUNCH_AT_LEFT_SPOT_4` (default `true`).

- After the **last** intake point in the plan, the robot drives a straight line, with linear heading,
  to LEFT spot 4 instead of back to the plan's launch point.
- It launches there if the LEFT CELL is up, then parks.
- **Don't** also add LEFT spot 4 to the launch sequence in INIT. If you do, the robot can go there twice.
- Set the flag to `false` in Panels to get the old behavior.

### 5. Turn before lowering the bar at an intake

New setting: `DynamicAuto.INTAKE_APPROACH_HEADING_TOLERANCE_DEG` (default 10°).

At an intake point's approach pose, the robot now turns in place until it faces the approach heading
before it lowers the bar and drives in. It gives up and goes on after `PATH_TIMEOUT_MS`.

This matters for LEFT spot 3 → rear-wall FLOWER. Both use the same position but face opposite ways,
so before this change the robot would have driven into the FLOWER mid-turn with the bar down.

### 6. Control points moved away from the HIVE

The HIVE spans roughly x 47-97, y 52-92. Clearances below assume an 18 in square robot.

| Control point | Before | Now | Why |
|---|---|---|---|
| `RED_CONTROL_AROUND_HIVE` | {24, 72} | **{-5, 88}** | The AROUND path (e.g. RIGHT spot 2 → LEFT spot 3) came within about 1.6 in of the HIVE's far corner. {16, 88} gave about 4 in of clearance; on 2026-11-20 RIGHT spot 2 → LEFT spot 2 still hit the HIVE at {11, 88}, so x went to the alliance wall and then 5 in past it, to -5 (a spline never reaches its control point, so the path stays on the field). Used for every launch-to-launch move around the HIVE. |
| `RED_CONTROL_AROUND_HIVE_AUDIENCE` / `_FAR` (replace `RED_CONTROL_AROUND_HIVE`) | {-7, 88} (one point) | **{12, 50} and {12, 98}** | RIGHT spot 2 → LEFT spot 2 still hit the HIVE. Two control points (nearer-to-start first) keep the path at x ~17-22 the whole way alongside the HIVE, instead of bowing toward the wall. Robot center stays 21-28 in from the HIVE legs (x ~47, y ~52-92) for every RIGHT ↔ LEFT pair, and x ≥ 14 from the wall. The one-point path was ~28 in on paper too, so if it still hits, check odometry drift or how the robot swings during the 180° turn. |
| `RED_CONTROL_AROUND_HIVE_AUDIENCE` / `_FAR` | {12, 50} and {12, 98} | **{17, 50} and {17, 98}** | 2026-11-20: both control points moved 5 in away from the alliance wall (x +5), which shifts the RIGHT spot 2 ↔ LEFT spot 2 path about the same amount toward the HIVE. Check HIVE clearance on the field. |
| `RED_CONTROL_AROUND_HIVE_AUDIENCE` / `_FAR` (replace the single `RED_CONTROL_AROUND_HIVE` {24, 72}, used again from 2026-11-07, commented out now) | {17, 50} and {17, 98} (last two-point values); {24, 72} (one point) | **{23, 22} and {23, 122}** | 2026-12-11. Checked on paper by sampling the Bezier (start, controls nearer-to-start first, target) with linear heading and the 16 x 12.25 in robot outline, for every move that uses AROUND (launch ↔ launch, start / intake ↔ launch or intake on the other side, parking from the RIGHT side). Obstacles: HIVE frame base x 47.3-96.7, y 52.5-91.5; alliance wall x 0 (counted only at y 30-114, away from the path ends); alliance-wall FLOWER assumed x 0-5, y 44.5-51.5. {24, 72} overlapped the HIVE frame on every move from RIGHT spot 1, the RIGHT start or toward LEFT spot 1 (and came within 0.5-2 in from the FLOWERs). {17, ...} kept 5+ in from the HIVE but drove over the FLOWER on every move from the GARDEN intake pose, and RIGHT spot 2 ↔ LEFT spot 2 passed within 1 in of the LOADING ZONE (a parked partner) with 6.7 in from the wall. The corridor between the wall and the HIVE is 47 in wide and the robot is up to ~20 in across while it turns 180°, so x 23 centers it; y moved out to 22 / 122 (symmetric about 72) so the path reaches x ~23 soon after each end, before the HIVE corners. Result, worst over all moves: 2.7 in from the HIVE (RIGHT start → LEFT spot 1) and 2.7 in from the wall / FLOWER (GARDEN intake pose → park, the robot starts against the wall); RIGHT spot 2 ↔ LEFT spot 2: HIVE 12.1 / wall 10.3 / LOADING ZONE 4.5 in (was 15.2 / 6.7 / 0.9); RIGHT spot 1 ↔ LEFT spot 1: 3.2 / 18.9 (spot-1 moves sit under the HIVE at x 60: THROUGH suits them better). Clearance table below; check on the field (TODO). |
| `RED_CONTROL_WALL_FLOWER` | {32.58, 51.36} | **{2.58, 51.36}** | Splining from LEFT spot 3 to the alliance-wall FLOWER cut about 8 in into the HIVE. Now about 2 in of clearance. A spline never reaches its control point, so the robot stays about 4-5 in off the wall. |

AROUND clearance on paper (2026-12-11), inches from the robot outline (16 x 12.25 in, linear heading) to the HIVE frame base and to the alliance wall / wall FLOWER, red frame (blue is the same by rotation). "hits" = overlap. Assumptions: frame x 47.3-96.7, y 52.5-91.5 ([DERIVED], +/-1-2 in); FLOWER x 0-5, y 44.5-51.5; wall counted only at y 30-114 and more than 12 in from either end of the path; the path followed exactly (no tracking error or odometry drift).

| Move (both directions for launch ↔ launch) | {17,50}/{17,98} HIVE / wall-FLOWER | {24,72} HIVE / wall-FLOWER | **{23,22}/{23,122}** HIVE / wall-FLOWER |
|---|---|---|---|
| RIGHT spot 1 → LEFT spot 1 | 5.3 / 15.5 | hits / 28.5 | 3.2 / 18.9 |
| RIGHT spot 1 → LEFT spot 2 | 6.3 / 12.6 | hits / 19.9 | 4.6 / 16.5 |
| RIGHT spot 1 → LEFT spot 3 | 6.2 / 7.0 | hits / 8.8 | 5.7 / 11.3 |
| RIGHT spot 2 → LEFT spot 1 | 7.3 / 7.6 | hits / 14.6 | 4.7 / 11.3 |
| RIGHT spot 2 → LEFT spot 2 | 15.2 / 6.7 | 9.6 / 12.5 | 12.1 / 10.3 |
| RIGHT spot 2 → LEFT spot 3 | 15.5 / 6.2 | 11.0 / 8.2 | 12.7 / 9.4 |
| RIGHT start → LEFT spot 1 | 5.5 / 16.6 | hits / 29.8 | 2.7 / 19.4 |
| RIGHT start → rear FLOWER approach | 5.1 / 15.5 | hits / 27.5 | 3.3 / 18.4 |
| LEFT start → RIGHT spot 2 | 15.1 / 6.8 | 9.6 / 12.6 | 12.1 / 10.3 |
| LEFT start → GARDEN approach | 17.0 / 5.3 | 10.9 / 10.6 | 12.8 / 9.1 |
| RIGHT spot 2 → rear FLOWER approach | 9.4 / 10.7 | 1.9 / 17.7 | 9.1 / 14.9 |
| wall FLOWER approach → rear FLOWER approach | 8.9 / 6.1 | 1.4 / 10.3 | 7.6 / 9.1 |
| GARDEN intake → rear FLOWER approach | 8.8 / hits | 1.4 / 3.2 | 7.8 / 4.4 |
| GARDEN intake → LEFT spot 1 | 9.6 / hits | 1.3 / 2.7 | 7.3 / 4.3 |
| GARDEN intake → LEFT spot 2 | 17.8 / hits | 13.0 / 0.7 | 13.9 / 3.3 |
| LEFT spot 1 → GARDEN approach | 9.4 / 6.3 | hits / 12.8 | 6.2 / 10.2 |
| LEFT spot 2 → wall FLOWER approach | 15.3 / 7.7 | 11.3 / 10.9 | 13.0 / 8.8 |
| RIGHT spot 1 → park RIGHT | 7.2 / 5.9 | 0.5 / 6.6 | 5.9 / 10.1 |
| RIGHT spot 2 → park RIGHT | 15.6 / 5.2 | 11.6 / 5.7 | 13.1 / 9.2 |
| GARDEN intake → park RIGHT | 22.5 / hits | 21.2 / hits | 18.0 / 2.7 |
| RIGHT start → park LEFT | 6.3 / 8.1 | hits / 9.5 | 4.8 / 12.8 |

### 6a. THROUGH the HIVE lane (2026-12-11)

With THROUGH chosen in INIT, every side-changing move used to be up to three separate paths (to this
side's spot 1, to the other spot 1, to the target), each ending in a stop and hold: 120-235 in per move.
Now (`DynamicAuto.driveThroughLane`):

- **Lane waypoints** `Poses.RED_THROUGH_HIVE_WAYPOINT_AUDIENCE` / `_FAR` = **(60, 32) / (60, 112)**
  (`@Configurable`, red frame, rotated for blue), just outside the HIVE frame at each end of the lane
  under it (x 60, between the frame triangles at x 47.3 / 96.7, y 52.5-91.5). The suggested (60, 40) /
  (60, 104) failed on paper: moves to and from the wall FLOWER approach (24, 48) clipped the frame corner
  at (47.3, 52.5) while turning, and RIGHT spot 1 / 2 → park RIGHT came within 1.5-2.8 in of the far corner
  and dipped into the AROUND space.
- **One path**: a Pedro compound path of straight lines (start → waypoint(s) → target). Foresight's
  `pathSkip` moves on to the next segment instead of braking at a waypoint, so the robot only slows and
  holds at the target. `pathDone()` counts "within `PATH_END_TOLERANCE_IN`" only on the last segment
  (`remainingDistance()` is per segment), and the timeout is `PATH_TIMEOUT_MS` per segment (the same
  total as before). The turn-in-place timeout at an intake approach now starts when the path ends.
- **Skipped waypoints**: a waypoint is dropped when the robot (first one) or the target (second one) is
  already in the lane, within `THROUGH_LANE_TOLERANCE_IN` (6 in) of the line through both waypoints, so
  it would be in line or behind: from RIGHT spot 1 or the RIGHT start (x 64), to LEFT spot 1, and the
  reverse. RIGHT spot 1 ↔ LEFT spot 1 is one straight line.
- **Heading**: turn to a lane heading (90 or 270, the one nearer the start heading; from a 0 / 180 start
  heading, the one nearer the target heading) by the first waypoint, keep it under the HIVE (6.6 in from
  the frame on each side; turned 45° it would be 2.7 in), then turn to the target heading over
  `THROUGH_EXIT_TURN_FRACTION` (0.75) of the last segment.
- **No AROUND-space shortcuts with THROUGH**: the final LEFT spot 3 trip (`driveToFinalLaunchPoint`:
  straight line, or the frame route from the wall FLOWER) crosses by the lane when the robot is on the
  RIGHT side; with AROUND it is unchanged. The other special routes (frame route in
  `driveToLaunchPoint` / `driveToIntakePoint`, `SIDE_FLOWER_SPLINE_FROM_AUDIENCE`) are all cross-side,
  so `driveAcrossHive` already takes them over for both choices (they are effectively unused). Intake
  drive-ins, back-outs, rocks and same-side parks stay on one side. (Later on 2026-12-11 the final LEFT
  spot 3 trip became LEFT-side only, so it is always a same-side straight line; that THROUGH branch and
  its frame route are gone. The remaining frame routes and `SIDE_FLOWER_SPLINE_FROM_AUDIENCE` were removed
  the same day: AROUND / THROUGH drive those moves.)
- **Park window**: `PARK_WINDOW_THROUGH_S` (5 s) instead of `PARK_WINDOW_S` (3 s) when THROUGH is chosen
  and the robot is on the RIGHT side (both park poses are on the LEFT half). THROUGH parks from the RIGHT
  side are 144-192 in vs 69-125 in AROUND; at ~45 in/s average the longest takes ~4.3 s. Shown in INIT,
  in the run telemetry and in the log.

Path lengths on paper, red frame, inches: old THROUGH (separate paths via both spot 1s) → **new**, with
the closest the robot outline (16 x 12.25 in, heading profile included) gets to the HIVE frame triangle
at x 47.3, y 52.5-91.5 in brackets. The old final LEFT spot 3 trip did not use THROUGH: straight line 93
(RIGHT spot 2) / 113 (RIGHT spot 1) / 110 (GARDEN intake) in, frame route 98 in from the wall FLOWER,
all through the AROUND space.

| From \ to | LEFT spot 1 | LEFT spot 2 | LEFT spot 3 | rear FLOWER approach | park LEFT | park RIGHT |
|---|---|---|---|---|---|---|
| RIGHT spot 1 | 120 → **120** (6.6) | 150 → **132** (6.6) | 167 → **144** (6.6) | 137 → **114** (6.6) | 167 → **144** (6.6) | 182 → **152** (6.6) |
| RIGHT spot 2 | 152 → **131** (6.6) | 183 → **143** (6.6) | 199 → **155** (6.6) | 169 → **125** (6.6) | 199 → **155** (6.6) | 214 → **164** (6.6) |
| RIGHT start | 127 → **126** (7.6) | 157 → **138** (7.0) | 174 → **150** (7.0) | 144 → **120** (7.0) | 174 → **150** (7.0) | 188 → **158** (6.2) |
| GARDEN intake pose | 174 → **159** (6.6) | 204 → **172** (6.6) | 221 → **184** (6.6) | 191 → **154** (6.6) | 221 → **184** (6.6) | 235 → **192** (6.2) |
| wall FLOWER approach | 171 → **139** (4.4) | 201 → **152** (4.4) | 218 → **164** (4.4) | 188 → **134** (4.3) | 218 → **164** (4.4) | 233 → **172** (4.4) |

| From \ to | RIGHT spot 1 | RIGHT spot 2 | GARDEN approach | wall FLOWER approach |
|---|---|---|---|---|
| LEFT spot 1 | 120 → **120** (6.6) | 152 → **131** (6.6) | 154 → **142** (6.6) | 171 → **139** (3.5) |
| LEFT spot 2 | 150 → **132** (6.6) | 183 → **143** (6.6) | 185 → **154** (6.6) | 201 → **152** (3.5) |
| LEFT spot 3 | 167 → **144** (6.6) | 199 → **155** (6.6) | 201 → **166** (6.6) | 218 → **164** (3.5) |
| LEFT start | 150 → **138** (6.6) | 182 → **149** (6.6) | 184 → **160** (6.6) | 201 → **157** (3.5) |
| rear FLOWER approach | 137 → **114** (6.6) | 169 → **125** (6.6) | 171 → **136** (6.6) | 188 → **134** (4.9) |

AROUND space (alliance wall to x 45, y 52.5-91.5, where our partner may drive AROUND): no part of any
route above enters it except where the start or end pose itself does: the wall FLOWER approach (24, 48,
180) reaches 1.6 in into it, park RIGHT (10, 96, 270; {16, 96, 0} since 2026-12-11) 3.5 in (only within ~11 in of those poses, never
deeper than the pose itself). Not modelled: Foresight cutting the corners at the waypoints (the corners are at
y 32 / 112, 20 in outside the frame), tracking error, odometry drift, the frame tube thickness. Check on
the field (TODO).

### 7. No more pushing at a FLOWER or the GARDEN wall

All three autos (`DynamicAuto`, `LeftWallAuto`, `RightWallLGLFP`; RightWallLGLFP was removed on 2026-11-20):

- **FLOWER:** if the count reaches 4 while the robot is still driving in, it leaves right away.
  Before, it kept pushing toward the intake pose until the path ended, which looked like a wait.
- **Stall = arrived:** the drive-in and each rocking leg also end once the robot has moved slower
  than `STALL_SPEED_IN_PER_SEC` (2 in/s) for `STALL_MS` (300 ms). The GARDEN intake pose
  (`RED_GARDEN_INTAKE`, y 7) is past where the robot can reach. Before, the drive-in pushed against
  the wall for the whole `PATH_TIMEOUT_MS` (5 s) before intaking and rocking.
- **Back-out no longer stops:** backing out of a FLOWER with the bar down now ends
  `BACK_OUT_END_TOLERANCE_IN` (6 in) before the approach pose, so the next path starts while the
  robot is still moving. Before, it slowed to a stop at the approach pose first, which looked like a
  wait after getting 4.
- At the GARDEN the log now says why it didn't rock (`no rocking: full / ROCK_COUNT is 0 / park window`).

## How the auto improved

Time saved per step, from the settings above and the match logs:

| Step | Before | Now | Saved |
|---|---|---|---|
| GARDEN wait for the 4th ball | 2.5 s | 1.2 s | ~1.3 s |
| GARDEN rocking (each rock ≈ 1.2 s in the logs) | 2 rocks | 1 rock | ~1.2 s |
| FLOWER wait | 2.0 s | 1.2 s | ~0.8 s per FLOWER |
| Launch that hits the backstop | 3.0 s | 1.5 s | ~1.5 s per launch |
| Random slow driving after a stopped run | possible | fixed | whole paths at 40% speed |

With a plan like RIGHT spot 2 → GARDEN → LEFT spot 3 → rear-wall FLOWER → alliance-wall FLOWER →
LEFT spot 4, that adds up to roughly **5-7 s** less standing still per auto. That's an estimate from
the settings, not a side-by-side timing of old and new code.

In the logged test runs (RED, start RIGHT, plan: RIGHT spot 2, LEFT spot 3; GARDEN, rear-wall FLOWER,
alliance-wall FLOWER), the robot:

- launched at RIGHT spot 2 and intaked at the GARDEN;
- crossed AROUND the HIVE to LEFT spot 3 and launched;
- turned in place and intaked at the rear-wall FLOWER;
- was parked by about 21 s.

The last step is the first known issue below.

## Known issues (not fixed in this PR)

1. **TIP check fails at LEFT spot 3.** On the second visit, the Limelight sees the LEFT CELL's
   tags (32 and 33) from about 36-38 in away. They read about 44-46 in high, about 5 in lower than
   the expected 49.9 in, which puts them inside the "ambiguous" band (42.8 ± 3 in,
   `LimelightSubsystem.UP_DOWN_MARGIN_IN`).

   Every reading is thrown out, so the check is unconfirmed and the robot assumes the HIVE tipped.
   With no launch point left, it parks and skips the alliance-wall FLOWER.

   Next step: check the tag heights at spot 3 with `HiveDriveTest`, then fix the Limelight's camera
   height and tilt, or set `HiveTags.UP_TAG_Z_IN` / `DOWN_TAG_Z_IN` to the measured values.

2. **The robot can count as arrived before it has turned.** When a launch spot shares a position
   with the pose the robot is already at (LEFT spot 3 after the rear-wall FLOWER), the path is only
   about 2 in long. It "finishes" before the robot turns, so the TIP check starts while it still
   faces the wall. Waiting for the launch heading before the TIP check would fix this.

3. **The HIVE is out of view at RIGHT spot 2.** Facing 90°, the HIVE is about 35-45° to the side
   and the Limelight never sees it there. The TIP check at RIGHT spot 2 always ends unconfirmed, so
   the robot always crosses to the left side after the first intake, whether the HIVE tipped or not.

4. **`MAX_FIRE_MS` 1500 vs `EMPTY_CONFIRM_MS` 1000.** With the shorter backstop, the
   "sensors clear → count is 0" reset sometimes doesn't have time to happen. One log shows
   `kept 2 after launch: sensors clear ... only 950 ms`. The robot then believes it still holds 2
   balls. Consider `EMPTY_CONFIRM_MS` ≈ 800.

5. **Turret lock is on by default.** (Fixed: unlocked by default again since 2026-11-18, and
   `Incredibot.initAuto()` always clears it, so autos auto-aim.) `LaunchSubsystem.isLaunchReadinessLocked`
   was `true`, so the turret stayed pointing straight ahead (TURRET_MID) and didn't track the CELL,
   including in auto. At LEFT spot 3 the CELL is about 22° off straight ahead.

## Testing

- `./gradlew :TeamCode:compileDebugJavaWithJavac` passes.
- Ran on the robot as DynamicAuto (RED); results are in "How the auto improved" and "Known issues" above.
- Not tested as BLUE.

## Right3Tip: coordinated 3-TIP auto (2026-12-11)

`Right3Tip` is a fixed auto (like `LeftWallAuto`, no plan editing) for when we stay on the driver's RIGHT
side and the alliance partner works the LEFT side. Red-frame values, rotated for blue:

1. Launch the preloads from the RIGHT start (`RED_START_AUDIENCE_WALL`) without moving, into the RIGHT CELL,
   once HiveState says it is up (it is at the match start).
2. GARDEN intake (same approach / turn / drive-in / `GARDEN_WAIT_MS` / leave-when-full as DynamicAuto, no rocking).
3. To the chosen launch spot (RIGHT spot 1 or 2, default 2) and launch. It needs a fresh Limelight reading
   (taken after arriving, or up to `TIP_READING_MAX_AGE_MS` before) that says the RIGHT CELL is up. If the
   CELL is down (the HIVE tipped), it waits there until the CELL is seen up again, after the partner tips it
   back. If there is no reading within `TIP_CHECK_TIMEOUT_MS`, it launches when `LAUNCH_IF_TIP_UNCONFIRMED`
   is on and HiveState says up; otherwise it keeps waiting for a reading.
4. Alliance-wall FLOWER (bar down, `FLOWER_WAIT_MS` or 4, back out, bar up).
5. Back to the same spot, with the same check, wait and launch as step 3.
6. Park at `RED_PARK_RIGHT`. That pose is on the LEFT half, so the park crosses the HIVE AROUND or THROUGH
   (the INIT choice), with the matching park window, `PARK_WINDOW_S` or `PARK_WINDOW_THROUGH_S`.

If it gets back from an intake with 0 artifacts, it skips that launch. In the park window it parks rather
than wait at a CELL that is down or unconfirmed. A launch in progress finishes first, and an intake is cut
short when there are artifacts to launch.

INIT, on either gamepad: B / X picks red / blue, dpad up / down picks spot 1 / 2, the L / R trigger picks
AROUND / THROUGH, and the left stick sets the start delay in 0.5 s steps. The choices stay set until the
app restarts. All timing settings are `DynamicAuto`'s. The THROUGH path builder moved from
`DynamicAuto.driveThroughLane` into `HiveCrossing.through`, which both autos use, and its behavior is
unchanged. Log tag: `Right3Tip`. Every state change is logged, as is the `CELL check` line at each launch
spot and the reason for each wait.

Rough timing on paper, spot 2, no waiting for the partner:

| Step | Time |
|---|---|
| Launch | ~3 s, plus spin-up |
| To the GARDEN | 38 in plus 19 in slow |
| GARDEN wait | 1 s |
| To the spot | 30 in |
| Each spot launch | ~3 s |
| FLOWER round trip | 25 in out, 27 in back, ~3.5 s at the FLOWER |
| Park, AROUND | ~85 in |
| Park, THROUGH | 164 in |

That comes to about **21 s with AROUND** and **23 s with THROUGH**. Spot 1 adds about 2 s, since it is
~25 in farther each way. That leaves only 7-9 s of total waiting for the partner's TIPs. This still needs
testing on the field (TODO).
