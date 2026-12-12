package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

import java.util.ArrayList;
import java.util.List;

/**
 * The THROUGH crossing (one Pedro path of straight lines via the HIVE lane), shared by DynamicAuto
 * and Right3Tip. Moved out of DynamicAuto.driveThroughLane on 2026-12-11; the settings stay
 * DynamicAuto's static fields (THROUGH_LANE_TOLERANCE_IN, THROUGH_ENTRY_TURN_FRACTION,
 * THROUGH_EXIT_TURN_FRACTION, MIN_PATH_LENGTH_IN). The caller follows the path (PATH_TIMEOUT_MS per segment) and logs.
 *
 * One Pedro path (a compound path of straight lines, so the robot doesn't stop or slow down for a hold
 * at the waypoints) from {@code start} via the two HIVE lane waypoints (Poses.hiveThroughWaypoints:
 * Poses.RED_THROUGH_HIVE_WAYPOINT_AUDIENCE / _FAR, the start side's first) to {@code target}. A waypoint
 * is skipped when the robot (first one) or the target (second one) is already in the lane (within
 * THROUGH_LANE_TOLERANCE_IN of the line through both): it would be in line, or behind.
 *
 * Heading (since 2026-12-11, after a tip): the lane heading is 90 or 270 deg (the only headings that fit
 * under the HIVE), whichever is nearer the TARGET heading (a 0 / 180 target: the one nearer the start
 * heading). The big turn is done on the first segment, while the robot is still slow: from the start
 * heading to the lane heading over THROUGH_ENTRY_TURN_FRACTION of the way to the first waypoint (or of
 * the way to where the robot passes it, if it is skipped because the robot starts in the lane). The lane
 * is driven straight at the lane heading, and after the second waypoint only the small remaining turn
 * (at most 90 deg) is done, over THROUGH_EXIT_TURN_FRACTION of the rest. Before, the lane heading was the
 * one nearer the start heading, so e.g. RIGHT spot 2 (90) -> LEFT spot 2 (270) held 90 up the lane and
 * spun 180 deg over the last ~25 in while braking at full speed: the robot tipped.
 * Exception: a robot that starts in the lane already past the first waypoint (near or under the HIVE)
 * has no room to turn before the HIVE, so it keeps the old rule (lane heading nearest the start heading,
 * a turn of at most 90 deg there; the rest after the second waypoint).
 */
final class HiveCrossing {

    /** A built THROUGH crossing. {@code path} is null when the target is within MIN_PATH_LENGTH_IN (hold it instead). */
    static final class Through {
        final Path path;
        final int segments;
        /** Detail line for the log (starts with two spaces, like the autos' path lines). */
        final String logLine;
        /** Short label for the state-change line. */
        final String label;

        Through(Path path, int segments, String logLine, String label) {
            this.path = path;
            this.segments = segments;
            this.logLine = logLine;
            this.label = label;
        }
    }

    private HiveCrossing() {}

    /** The driver's side a pose is on, by field half (RIGHT = Poses.onAudienceHalf: red y < 72, blue y > 72). */
    static Side sideOf(Poses poses, Pose p) {
        return poses.onAudienceHalf(p) ? Side.RIGHT : Side.LEFT;
    }

    static Through through(Poses poses, Pose start, Pose target) {
        Side from = sideOf(poses, start);
        Pose[] wp = poses.hiveThroughWaypoints(from);
        Pose entry = wp[0], exit = wp[1];
        double laneLen = Math.max(1e-6, entry.distance(exit));
        double ux = (exit.x() - entry.x()) / laneLen, uy = (exit.y() - entry.y()) / laneLen;
        double startAlong = (start.x() - entry.x()) * ux + (start.y() - entry.y()) * uy;
        double targetAlong = (target.x() - entry.x()) * ux + (target.y() - entry.y()) * uy;
        boolean startInLane = Math.abs((start.x() - entry.x()) * uy - (start.y() - entry.y()) * ux) <= DynamicAuto.THROUGH_LANE_TOLERANCE_IN;
        boolean targetInLane = Math.abs((target.x() - entry.x()) * uy - (target.y() - entry.y()) * ux) <= DynamicAuto.THROUGH_LANE_TOLERANCE_IN;
        boolean skipEntry = startInLane;
        boolean skipExit = targetInLane || (startInLane && startAlong >= laneLen);

        List<Pose> pts = new ArrayList<>();
        pts.add(start);
        if (!skipEntry) pts.add(entry);
        if (!skipExit) pts.add(exit);
        pts.add(target);
        for (int i = pts.size() - 2; i >= 1; i--) { // no zero-length segments (a waypoint on the start or target)
            if (pts.get(i).distance(pts.get(i + 1)) < DynamicAuto.MIN_PATH_LENGTH_IN
                    || pts.get(i).distance(pts.get(i - 1)) < DynamicAuto.MIN_PATH_LENGTH_IN) {
                pts.remove(i);
            }
        }
        int n = pts.size() - 1;
        double[] len = new double[n];
        double total = 0;
        for (int i = 0; i < n; i++) {
            len[i] = pts.get(i).distance(pts.get(i + 1));
            total += len[i];
        }
        if (total < DynamicAuto.MIN_PATH_LENGTH_IN) {
            return new Through(null, 0, "  already within " + DynamicAuto.MIN_PATH_LENGTH_IN + " in of " + fmt(target)
                    + ": holding, no path", "THROUGH the HIVE (already there)");
        }
        boolean entryKept = false, exitKept = false;
        for (Pose p : pts) { // same objects, not equal values
            if (p == entry) entryKept = true;
            if (p == exit) exitKept = true;
        }

        // Heading breakpoints as fractions of the path length: lane heading reached on the way to the first
        // waypoint (or to where the robot passes it in the lane), target heading from the second waypoint on.
        double room = entryKept ? len[0] : Math.max(0, -startAlong); // path length before the lane
        boolean pastEntry = !entryKept && startAlong > 0; // in the lane, past the first waypoint: no room to turn
        double entryFrac = Math.max(0.05, Math.min(1.0, DynamicAuto.THROUGH_ENTRY_TURN_FRACTION));
        double atExit = exitKept ? total - len[n - 1] : total - Math.max(0, targetAlong - laneLen);
        final double c1 = Math.min(1.0, Math.max(0.05, (pastEntry ? room : room * entryFrac) / total)); // never a snap turn at the start
        final double c2 = Math.min(1.0, Math.max(c1, atExit / total));
        final double c3 = c2 + Math.max(0.0, Math.min(1.0, DynamicAuto.THROUGH_EXIT_TURN_FRACTION)) * (1 - c2);
        final double h0 = start.heading();
        double forward = Math.atan2(uy, ux);
        double backward = forward + Math.PI;
        // Lane heading nearest the target heading (ties, i.e. a 0 / 180 target: nearest the start heading);
        // past the first waypoint: nearest the start heading (ties: nearest the target heading).
        double first = pastEntry ? h0 : target.heading();
        double second = pastEntry ? target.heading() : h0;
        double eF = Math.abs(angleDiff(forward, first)), eB = Math.abs(angleDiff(backward, first));
        if (Math.abs(eF - eB) < Math.toRadians(1)) {
            eF = Math.abs(angleDiff(forward, second));
            eB = Math.abs(angleDiff(backward, second));
        }
        final double lane = eF <= eB ? forward : backward;
        final double d1 = angleDiff(lane, h0);
        final double d3 = angleDiff(target.heading(), lane);
        Interpolator heading = (curve, c) -> {
            double h;
            if (c <= c1) h = h0 + d1 * (c / c1);
            else if (c <= c2) h = lane;
            else if (c >= c3 || c3 <= c2) h = lane + d3;
            else h = lane + d3 * (c - c2) / (c3 - c2);
            return Math.atan2(Math.sin(h), Math.cos(h));
        };
        Path[] lines = new Path[n];
        for (int i = 0; i < n; i++) lines[i] = Paths.line(pts.get(i), pts.get(i + 1));
        Path path = Paths.path(lines).heading(heading);
        // Long forward crossing (DriveSubsystem.AUTO_LONG_PATH_*, 2026-12-12): the decel limit on the last
        // segments only (one Pedro modifier per piece; one piece = one segment), so the first segment stays fast.
        DriveSubsystem.LongPathDecel decel = DriveSubsystem.longPathDecel(path, false);
        if (decel.applied()) {
            for (int i = 0; i < n; i++) lines[i] = decel.applyToPiece(lines[i], i);
            path = Paths.path(lines).heading(heading);
        }

        StringBuilder via = new StringBuilder();
        for (int i = 1; i < n; i++) via.append(i > 1 ? ", " : "").append(fmt(pts.get(i)));
        String skipped = (entryKept ? "" : " (skipped " + from + " waypoint " + fmt(entry) + ": robot in the lane)")
                + (exitKept ? "" : " (skipped " + (from == Side.RIGHT ? Side.LEFT : Side.RIGHT) + " waypoint " + fmt(exit) + ": target in the lane)");
        String logLine = String.format("  THROUGH the HIVE: one path, %d segment%s, %.1f in, via %s%s, lane heading %.0f deg (turned by %.0f%%, target heading from %.0f%% to %.0f%%)",
                n, n == 1 ? "" : "s", total, via.length() == 0 ? "the lane directly" : via.toString(), skipped,
                Math.toDegrees(Math.atan2(Math.sin(lane), Math.cos(lane))), c1 * 100, c2 * 100, c3 * 100)
                + String.format(", turns %+.0f / %+.0f deg%s", Math.toDegrees(d1), Math.toDegrees(d3),
                        pastEntry ? ", started past the lane waypoint: lane heading nearest the start heading" : "")
                + ", " + decel.label;
        return new Through(path, n, logLine, String.format("THROUGH the HIVE (one path, %.0f in)", total));
    }

    /** a - b wrapped to (-pi, pi]. */
    static double angleDiff(double a, double b) {
        return Math.atan2(Math.sin(a - b), Math.cos(a - b));
    }

    private static String fmt(Pose p) {
        return String.format("(%.1f, %.1f, %.0f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
