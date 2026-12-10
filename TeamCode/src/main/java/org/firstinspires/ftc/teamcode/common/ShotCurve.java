package org.firstinspires.ftc.teamcode.common;

/**
 * Smooth curve through a table of points (2026-12-10), used for the shot table (distance -> RPM) and the
 * flight-time table instead of straight lines between rows.
 *
 * It is a monotone cubic (PCHIP, Fritsch-Carlson): the curve passes exactly through every row, has no
 * corners at the rows, and never overshoots between two rows (if the rows go up, the curve goes up; a flat
 * stretch stays flat). So a row tuned on the robot still gives exactly its tuned value at its distance, and
 * FlywheelTuner's per-row edits work as before.
 *
 * Outside the table, {@link #value} continues along the curve's slope at the end row (extrapolate = true) or
 * holds the end row's value (extrapolate = false).
 *
 * Pure Java (no SDK classes), so it can be checked on a laptop with javac.
 */
public final class ShotCurve {

    private ShotCurve() {}

    /**
     * Curve value at {@code x} through the first {@code n} points of xs / ys (xs sorted ascending, no
     * duplicates). n = 1: that value. n = 2: the straight line.
     */
    public static double value(double[] xs, double[] ys, int n, double x, boolean extrapolate) {
        if (n <= 0) return Double.NaN;
        if (n == 1) return ys[0];
        if (x <= xs[0]) {
            return extrapolate ? ys[0] + slopeAt(xs, ys, n, 0) * (x - xs[0]) : ys[0];
        }
        if (x >= xs[n - 1]) {
            return extrapolate ? ys[n - 1] + slopeAt(xs, ys, n, n - 1) * (x - xs[n - 1]) : ys[n - 1];
        }
        int i = 0;
        while (i < n - 2 && x > xs[i + 1]) i++;
        double h = xs[i + 1] - xs[i];
        if (h <= 0) return ys[i + 1];
        double t = (x - xs[i]) / h;
        double t2 = t * t, t3 = t2 * t;
        double h00 = 2 * t3 - 3 * t2 + 1;
        double h10 = t3 - 2 * t2 + t;
        double h01 = -2 * t3 + 3 * t2;
        double h11 = t3 - t2;
        return h00 * ys[i] + h10 * h * slopeAt(xs, ys, n, i)
                + h01 * ys[i + 1] + h11 * h * slopeAt(xs, ys, n, i + 1);
    }

    /** The curve's slope at row k (Fritsch-Carlson, with the shape-preserving end formula). */
    static double slopeAt(double[] xs, double[] ys, int n, int k) {
        if (n == 2) return secant(xs, ys, 0);
        if (k == 0) return endSlope(xs[1] - xs[0], xs[2] - xs[1], secant(xs, ys, 0), secant(xs, ys, 1));
        if (k == n - 1) {
            return endSlope(xs[n - 1] - xs[n - 2], xs[n - 2] - xs[n - 3], secant(xs, ys, n - 2), secant(xs, ys, n - 3));
        }
        double d0 = secant(xs, ys, k - 1), d1 = secant(xs, ys, k);
        if (d0 * d1 <= 0) return 0; // a peak, a dip or a flat stretch: flat here, so no overshoot
        double h0 = xs[k] - xs[k - 1], h1 = xs[k + 1] - xs[k];
        double w1 = 2 * h1 + h0, w2 = h1 + 2 * h0;
        return (w1 + w2) / (w1 / d0 + w2 / d1);
    }

    /** Three-point end slope, limited so the end segment doesn't overshoot. h0 / d0: the end segment. */
    private static double endSlope(double h0, double h1, double d0, double d1) {
        double s = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (Math.signum(s) != Math.signum(d0)) return 0;
        if (Math.signum(d0) != Math.signum(d1) && Math.abs(s) > Math.abs(3 * d0)) return 3 * d0;
        return s;
    }

    private static double secant(double[] xs, double[] ys, int i) {
        double h = xs[i + 1] - xs[i];
        return h > 0 ? (ys[i + 1] - ys[i]) / h : 0;
    }
}
