# Ballistic shot model

`shot_model.py` replaces guess-and-check tuning of `LaunchReadinessCommand.SHOT_RPMS` with a physics model of
the shot (gravity, air drag, lift from spin) and fits the two numbers we can't measure with a ruler:

- **efficiency**: ball exit speed / flywheel surface speed (the top roller drives the ball forward, so ~1.0)
- **lift**: how much spin lift the ball gets

Everything else is measured geometry, set in `GEOMETRY` at the top of the script (2026-12-10: wheel axle 13 in
high, 72 mm wheel, 2 mm hood compression, hood exit 28.9 deg from vertical, wheel 80 mm ahead of the turret
axis). Change it there if the launcher is rebuilt.

## Run it

```
pip install numpy scipy            # once (add --break-system-packages on Linux if pip refuses)
python3 shot_model.py shots_2026-12-08.csv
```

It prints the fitted numbers, how well each recorded shot matches, and a table: the middle RPM, the
**scoring window** (lowest and highest RPM that still go in), the flight time, and how many inches the ball
moves per 10 RPM. The last part is Java arrays to paste into `LaunchReadinessCommand`.

Options: `--cd 0.7` (another drag coefficient: compare, the answer shouldn't change much), `--fit-angle` (also fit
the launch angle; only with plenty of shots from several distances), `--distances 45 50 60 ...`.

## Recording shots

One row per shot, in a CSV with these columns (leave a cell empty when unknown):

| column | what |
|---|---|
| `distance_in` | turret-axis distance (Driver Station "Launch: Distance", or the `LaunchShot` log) |
| `rpm` | flywheel RPM the ball left at (`LaunchShot` log, RPM at each exit) |
| `result` | `hit`, `high` (over / off the top) or `low` (short / under the bottom) |
| `impact_in` | height of the ball's centre relative to the opening's centre, + above. Best data |
| `flight_s` | hood exit to the opening, seconds, real-time video |
| `note` | anything |

**Impact heights beat hit/miss.** Put a board marked in inches behind a mock CELL at the opening's height and film
it: "3 in high" tells the fit far more than "hit". Shoot a few RPMs on purpose (the table value, +-40, +-80) at 2-3
distances; every shot from every distance goes into one fit.

**Refit when the launcher changes** (new wheels, compression, a roller): usually only the efficiency moves, so one
round of shots at one distance is enough.

`shots_2026-12-08.csv` holds the 2026-12-08 tuned rows (treated as centre hits) and the 2026-12-09 flight times.
