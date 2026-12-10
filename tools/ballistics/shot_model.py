#!/usr/bin/env python3
"""
Ballistic shot model for the launcher (BIOBUZZ, POLLEN into the up CELL).

Instead of hand-tuning each row of LaunchReadinessCommand.SHOT_RPMS, this models the shot with
physics (gravity, air drag, lift from spin) and fits the two numbers we can't measure directly:

  EFFICIENCY  ball exit speed / flywheel surface speed. With the forward-driving top roller
              (1 in sushi roller, 3x flywheel RPM, surface ~1.06x the wheel's) ideal rolling
              predicts about (1 + 1.06) / 2 = 1.03; slip makes it lower.
  LIFT        lift coefficient from spin (positive = backspin, ball carries higher).

Everything else is measured geometry (GEOMETRY below). The fit uses every shot in a CSV, from
any distance, so each shot improves the whole table instead of one row.

Usage:
  python3 shot_model.py shots.csv                 fit, then print the table and Java arrays
  python3 shot_model.py shots.csv --cd 0.7        try another drag coefficient
  python3 shot_model.py shots.csv --fit-angle     also fit the launch angle (needs varied data)
  python3 shot_model.py shots.csv --distances 45 50 55 60 70 80 90

CSV columns (header required; leave a cell empty when unknown):
  distance_in  turret-axis distance to the CELL target, as LaunchReadinessCommand computes it
               (the "Launch: Distance" telemetry line or the LaunchShot log)
  rpm          flywheel RPM the ball was launched at (the LaunchShot log's RPM at the exit is best)
  result       hit | high | low   (high = over / off the top, low = short / under the bottom)
  impact_in    measured height of the ball centre relative to the opening's centre, inches,
               + above (from a marked board behind a mock CELL). Much more useful than result.
  flight_s     flight time, hood exit to the CELL opening, seconds (real-time video, frame count)
  note         free text, ignored

Needs numpy and scipy (pip install numpy scipy --break-system-packages on Linux).
"""

import argparse
import csv
import math
import sys

import numpy as np
from scipy.optimize import brentq, least_squares

# ------------------------------------------------------------------ geometry (measured 2026-12-10)
GEOMETRY = dict(
    wheel_center_height_in=13.0,   # floor to the flywheel's axle
    wheel_diameter_mm=72.0,        # main flywheel (Rhino 30A)
    hood_compression_mm=2.0,       # ball squeeze between wheel and hood
    hood_angle_from_vertical_deg=28.9,  # exit direction; 61.1 deg above horizontal
    wheel_ahead_of_turret_axis_mm=80.0,  # flywheel axle in front of the turret axis
    ball_diameter_in=2.8,          # POLLEN (manual)
    ball_mass_kg=0.0249,           # POLLEN 24.9 g (manual)
    target_height_in=58.3,         # up-CELL opening centroid (BIOBUZZ_Manual_notes.md)
    opening_bottom_in=53.5,        # up-CELL opening bottom edge (manual)
    opening_clear_top_in=63.4,     # where the opening's peak gets too narrow for a ball (approx.)
)
AIR_DENSITY = 1.2          # kg/m^3
G = 386.09                 # in/s^2
FLIGHT_WEIGHT_IN_PER_S = 20.0  # 0.05 s of flight-time error counts like 1 in of height error
DT = 0.0005                # s, integration step


def launch_point(geo, angle_rad):
    """Ball centre at the hood exit: (forward of the turret axis, height), inches.

    The ball rides over the wheel; where its velocity points at angle_rad, its centre sits on the
    wheel's radius at angle_rad + 90 deg (upper back of the wheel)."""
    r = (geo["wheel_diameter_mm"] / 2 + geo["ball_diameter_in"] * 25.4 / 2 - geo["hood_compression_mm"]) / 25.4
    a = angle_rad + math.pi / 2
    x = geo["wheel_ahead_of_turret_axis_mm"] / 25.4 + r * math.cos(a)
    z = geo["wheel_center_height_in"] + r * math.sin(a)
    return x, z


def wheel_surface_in_per_s(geo, rpm):
    return math.pi * geo["wheel_diameter_mm"] / 25.4 * rpm / 60.0


class Model:
    def __init__(self, geo, efficiency, lift, cd, angle_rad):
        self.geo, self.efficiency, self.lift, self.cd, self.angle = geo, efficiency, lift, cd, angle_rad
        area = math.pi * (geo["ball_diameter_in"] * 0.0254 / 2) ** 2
        per_m = 0.5 * AIR_DENSITY * area / geo["ball_mass_kg"]  # 1/m
        self.kd = per_m * cd * 0.0254   # 1/in
        self.kl = per_m * lift * 0.0254
        self.x0, self.z0 = launch_point(geo, angle_rad)

    def fly(self, rpm, distance_in):
        """(height at the target distance [in], flight time [s], vertical speed there [in/s])."""
        v = self.efficiency * wheel_surface_in_per_s(self.geo, rpm)
        x, z = self.x0, self.z0
        vx, vz = v * math.cos(self.angle), v * math.sin(self.angle)
        t = 0.0
        kd, kl = self.kd, self.kl
        while x < distance_in and t < 3.0:
            sp = math.hypot(vx, vz)
            ax = -kd * sp * vx - kl * sp * vz   # lift is perpendicular to the velocity
            az = -G - kd * sp * vz + kl * sp * vx
            vx += ax * DT
            vz += az * DT
            x += vx * DT
            z += vz * DT
            t += DT
            if vx <= 0:
                break
        return z, t, vz

    def rpm_for_height(self, distance_in, height_in):
        f = lambda r: self.fly(r, distance_in)[0] - height_in
        return brentq(f, 300, 8000)

    def row(self, distance_in):
        geo = self.geo
        lo = self.rpm_for_height(distance_in, geo["opening_bottom_in"] + geo["ball_diameter_in"] / 2)
        mid = self.rpm_for_height(distance_in, geo["target_height_in"])
        hi = self.rpm_for_height(distance_in, geo["opening_clear_top_in"] - geo["ball_diameter_in"] / 2)
        t = self.fly(mid, distance_in)[1]
        per10 = self.fly(mid + 10, distance_in)[0] - self.fly(mid, distance_in)[0]
        return dict(distance=distance_in, lo=lo, mid=mid, hi=hi, flight=t, in_per_10rpm=per10)


def read_shots(path):
    shots = []
    with open(path, newline="") as f:
        for i, row in enumerate(csv.DictReader(f), start=2):
            try:
                d = float(row["distance_in"])
                r = float(row["rpm"])
            except (KeyError, ValueError):
                print(f"line {i}: needs distance_in and rpm, skipped", file=sys.stderr)
                continue
            num = lambda k: float(row[k]) if row.get(k, "").strip() else None
            shots.append(dict(d=d, rpm=r, result=(row.get("result") or "").strip().lower(),
                              impact=num("impact_in"), flight=num("flight_s"), line=i))
    return shots


def residuals(model, shots):
    geo = model.geo
    lo = geo["opening_bottom_in"] + geo["ball_diameter_in"] / 2
    hi = geo["opening_clear_top_in"] - geo["ball_diameter_in"] / 2
    out = []
    for s in shots:
        z, t, _ = model.fly(s["rpm"], s["d"])
        if s["impact"] is not None:
            out.append((z - geo["target_height_in"]) - s["impact"])
        elif s["result"] == "hit":
            out.append(0.5 * (lo - z if z < lo else z - hi if z > hi else 0.0))
        elif s["result"] == "high":
            out.append(max(0.0, hi - z))
        elif s["result"] == "low":
            out.append(max(0.0, z - lo))
        if s["flight"] is not None:
            out.append((t - s["flight"]) * FLIGHT_WEIGHT_IN_PER_S)
    return np.array(out) if out else np.zeros(1)


def fit(shots, geo, cd, fit_angle):
    base_angle = math.radians(90 - geo["hood_angle_from_vertical_deg"])
    def make(p):
        return Model(geo, p[0], p[1], cd, p[2] if fit_angle else base_angle)
    p0 = [0.95, 0.1] + ([base_angle] if fit_angle else [])
    lb = [0.3, -0.5] + ([base_angle - math.radians(8)] if fit_angle else [])
    ub = [1.3, 1.0] + ([base_angle + math.radians(8)] if fit_angle else [])
    sol = least_squares(lambda p: residuals(make(p), shots), p0, bounds=(lb, ub))
    return make(sol.x)


def java_array(name, values, fmt):
    return f"public static double[] {name} = {{" + ", ".join(fmt.format(v) for v in values) + "};"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--cd", type=float, default=0.5, help="drag coefficient (default 0.5)")
    ap.add_argument("--fit-angle", action="store_true", help="also fit the launch angle (+-8 deg)")
    ap.add_argument("--distances", type=float, nargs="*",
                    default=[40, 45, 51.1, 54.2, 60, 67.3, 75, 86, 95, 105],
                    help="table distances (turret axis to CELL, in)")
    args = ap.parse_args()

    shots = read_shots(args.csv)
    if not shots:
        sys.exit("no usable shots in the CSV")
    m = fit(shots, GEOMETRY, args.cd, args.fit_angle)

    print(f"Fitted from {len(shots)} shot(s), drag coefficient {args.cd}:")
    print(f"  efficiency {m.efficiency:.3f} (exit {m.efficiency * wheel_surface_in_per_s(GEOMETRY, 1500):.0f} in/s at 1500 RPM)")
    print(f"  lift coefficient {m.lift:.2f}   launch angle {math.degrees(m.angle):.1f} deg")
    print(f"  launch point: {m.x0:.2f} in ahead of the turret axis, {m.z0:.2f} in high")

    print("\nPer shot (height error = model minus what was recorded):")
    for s in shots:
        z, t, _ = m.fly(s["rpm"], s["d"])
        rel = z - GEOMETRY["target_height_in"]
        rec = (f"impact {s['impact']:+.1f}" if s["impact"] is not None else s["result"] or "-")
        fl = f"  flight model {t:.2f} s vs {s['flight']:.2f} s" if s["flight"] is not None else ""
        print(f"  line {s['line']:3d}: {s['d']:5.1f} in @ {s['rpm']:.0f} RPM -> model {rel:+.1f} in (recorded {rec}){fl}")

    rows = [m.row(d) for d in args.distances]
    print("\n dist in |  RPM mid | window lo-hi (width) | flight s | in per +10 RPM")
    for r in rows:
        print(f"  {r['distance']:6.1f} | {r['mid']:8.0f} | {r['lo']:5.0f}-{r['hi']:<5.0f} ({r['hi'] - r['lo']:3.0f})   | {r['flight']:8.2f} | {r['in_per_10rpm']:.2f}")

    print("\nJava (LaunchReadinessCommand):")
    print(java_array("SHOT_DISTANCES_IN", [r["distance"] for r in rows], "{:.1f}"))
    print(java_array("SHOT_RPMS", [round(r["mid"]) for r in rows], "{:.0f}"))
    print(java_array("FLIGHT_TIME_DISTANCES_IN", [r["distance"] for r in rows], "{:.1f}"))
    print(java_array("FLIGHT_TIME_S", [r["flight"] for r in rows], "{:.2f}"))
    print("(SHOT_TRANSFER_POWERS must have one value per SHOT_DISTANCES_IN row.)")


if __name__ == "__main__":
    main()
