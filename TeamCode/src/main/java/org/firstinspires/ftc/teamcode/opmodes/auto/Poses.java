package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;


/**
 * Field poses for autonomous, in Pedro coordinates (inches, 144 x 144, origin at the red/audience
 * corner, +X toward blue, +Y away from the audience).
 *
 * Every value is written once for the RED alliance as {x, y, headingDeg}. The BIOBUZZ field has
 * 180 deg ROTATIONAL symmetry about the field center (not mirror symmetry), so blue poses are
 *     x -> 144 - x,   y -> 144 - y,   heading -> heading + 180.
 * The lookups below take the driver's LEFT / RIGHT ({@link Side}): the same side is the same place
 * relative to your alliance, so one plan works for both. RIGHT = the red values named AUDIENCE
 * (red's audience-wall side), LEFT = the ones named FAR. (Physically, blue's RIGHT is at the far
 * wall: the rotation moves things to the opposite wall.)
 *
 * The red values are public static arrays so they can be tuned live in Panels (pit only, R704);
 * a new Poses object picks up the edits. Copy tuned values back into the code.
 *
 * Every value below is a PLACEHOLDER: drive the robot to each spot and read the pose off the
 * odometry telemetry.
 */
@Configurable
public class Poses {

    private static final double FIELD_SIZE = 144;

    // ================================================================ red-frame values {x, y, headingDeg}

    /**
     * Robot in the red/audience (GARDEN) corner, against both walls, facing the red alliance wall
     * (length along the GARDEN tape). RelocalizeCommand's ALLIANCE_STANCE mode (operator left stick
     * button) resets to this, rotated for blue; keep it equal to RelocalizeCommand.CORNER_*_OFFSET_IN.
     */
    public static double[] RED_RELOCALIZE_STANCE = {8, 6.125, 180}; // y = half the width: 12.25 in after the 2026-12 rebuild (was 6.5)

    // ---- start: touching the audience wall, or the wall opposite it
    // Since 2026-12-09: side against the audience wall, facing the alliance wall (the GARDEN), back on the
    // seam where the third tile ends (x 72; was the second, x 48, until 2026-12-09). Robot 16 x 12.25 in: center x 72 - 8 = 64, y 6.5
    // (half the width 6.125 + 0.375: a protruding shaft touches the wall, so the frame cannot sit flush; 2026-12-09).
    // Was {41.875, 8, 90} (back on the audience wall, facing away from it).
    public static double[] RED_START_AUDIENCE_WALL = {64, 6.5, 180};
    public static double[] RED_START_FAR_WALL = {30.5, 136, 270};

    // ---- launch spots, 2 per CELL. Each must be 37-90 in from its CELL (the
    // LaunchReadinessCommand.SHOT_DISTANCES_IN range, 32 in being too close for the hood) and on the CELL's outer side (an up CELL's
    // opening faces away from y = 72). The turret aims, so the heading only has to suit the drive.
    // Red AUDIENCE CELL is at (60, 55.5), red FAR CELL at (60, 88.5) (LaunchTargets, CELL_Y_OFFSET 16.5).
    // Distances below are from the turret axis (3.62 in behind the center), like SHOT_DISTANCES_IN.
    public static double[] RED_LAUNCH_AUDIENCE_CELL_1 = {60, 12, 90};   // facing the CELL, ~47.1 in from the turret axis (2026-12-09) (was {42.5, 10, 90})
    public static double[] RED_LAUNCH_AUDIENCE_CELL_2 = {30, 24, 90};   // ~46.2 in
    public static double[] RED_LAUNCH_FAR_CELL_1 = {60, 132, 270};       // RIGHT spot 1 mirrored across y 72, facing the CELL, ~47.1 in (2026-12-09) (was {40, 134, 270})
    public static double[] RED_LAUNCH_FAR_CELL_2 = {30.5, 125, 270};       // ~49.8 in; was y 120
    /**
     * LEFT spot 3: DynamicAuto's final launch, after the last intake point (straight line, linear
     * heading). Partly in the LOADING ZONE, so it doubles as the park spot. Was LEFT spot 4 /
     * RED_LAUNCH_FAR_CELL_4 until 2026-11-20 (the old spot 3 was removed).
     */
    public static double[] RED_LAUNCH_FAR_CELL_3 = {16, 116, 315};       // ~55.4 in

    // ---- intake points: drive to the approach pose, then straight in to the intake pose
    /** GARDEN (red: tape along the audience wall, x 0-23, 4 POLLEN from the corner). */

    // GARDEN (manual 9.x / 10.3.1): red tape along the audience wall, x 0-23, y 0-2; its 4 POLLEN
    // (2.8 in) sit in a line from the alliance-wall corner, touching the audience wall: centers about
    // x 1.4 / 4.2 / 7.0 / 9.8, y 1.4.
    // Since 2026-12-09 (rebuild): drive ALONG the audience wall, facing the alliance wall (heading
    // 180), side against the wall (12.25 in wide: center y 6.125), and sweep all 4 in sequence.
    // Approach: front edge (8 in half-length) ~6 in past the last ball (x 26 -> front at 18), 1.4 in
    // off the wall so the turn into heading 180 can't scrape it. Intake: front ~0.5 in off the
    // alliance wall (x 8.5 until 2026-12-10, now 6.5: see below), side on the wall (y 6.125). Was {8, 24, 270} -> {8, 9, 270}, facing the
    // audience wall (reached only the ball in front of the robot). Measure on the field.
    public static double[] RED_GARDEN_APPROACH = {26, 7.5, 180};
    // 2026-12-10: x 8.5 -> 6.5, 1.5 in PAST the alliance wall (16 in long: front edge at x -1.5), so the
    // robot pushes against the wall and picks up the 4th POLLEN in the corner (it missed it at 8.5). The
    // drive-in ends on the stall check (STALL_SPEED_IN_PER_SEC / STALL_MS) or the 2 in end tolerance;
    // the hold then keeps it pressed against the wall during GARDEN_WAIT_MS.
    public static double[] RED_GARDEN_INTAKE = {6.5, 6.125, 180};

    /** FLOWER on the alliance wall (red: (0, 48)). */
    public static double[] RED_RIGHT_FLOWER_APPROACH = {24, 48, 180};
    public static double[] RED_RIGHT_FLOWER_INTAKE = {12, 48, 180}; // was {14, 48}

    /** FLOWER on the side wall (red: rear wall, (48, 144)). */
    public static double[] RED_LEFT_FLOWER_APPROACH = {48, 120, 90};
    public static double[] RED_LEFT_FLOWER_INTAKE = {48, 130, 90};

    /** Whether each intake point lowers the intake bar (and backs out to the approach pose before raising it). */
    public static boolean GARDEN_NEEDS_BAR = false; // no bar at the GARDEN: no back-out; the autos rock from the intake pose instead
    public static boolean WALL_FLOWER_NEEDS_BAR = true;
    public static boolean SIDE_FLOWER_NEEDS_BAR = true;

    // ---- park (red LOADING ZONE: x 0-11, y 96.5-119.5; partly inside is enough, don't touch the
    // wall or LEAVE may not count). Two spots, named by the wall they're toward:
    /** LEFT: the end of the zone toward the wall opposite the audience (red: high y). */
    // Same values as LEFT spot 3 (RED_LAUNCH_FAR_CELL_3, the final-launch spot): the robot's edge reaches
    // about x 6, so it is partly in the zone without touching the wall (2026-11-21). Was {10, 114, 90},
    // then {30.5, 120, 270}, then {30.5, 125, 270} = LEFT spot 2, which is NOT in the zone (x 24-37).
    public static double[] RED_PARK_LEFT = {16, 116, 315};
    /** RIGHT: the end of the zone toward the audience wall (red: low y). */
    public static double[] RED_PARK_RIGHT = {16, 96, 0}; // was {10, 96, 270}: x 16 and heading 0 (2026-12-11) keep the back (half-length 8) at x ~8, off the alliance wall and ~3 in into the zone (x 0-11)

    // ---- spline control points, one per destination (heading unused). A spline to a point bends
    // through its control point; the path starts wherever the robot is, so check each on the field.
    public static double[] RED_CONTROL_LAUNCH_AUDIENCE_CELL_1 = {48, 30, 0};
    public static double[] RED_CONTROL_LAUNCH_AUDIENCE_CELL_2 = {30, 36, 0};
    public static double[] RED_CONTROL_LAUNCH_FAR_CELL_1 = {48, 114, 0};
    public static double[] RED_CONTROL_LAUNCH_FAR_CELL_2 = {30, 108, 0};
    /** Only used if LEFT spot 3 is added to a plan as a spline; the automatic final launch drives a straight line. */
    public static double[] RED_CONTROL_LAUNCH_FAR_CELL_3 = {24, 108, 0};
    public static double[] RED_CONTROL_GARDEN = {38, 16, 0}; // was {40, 24}: leads into the along-the-wall approach (2026-12-09)
    public static double[] RED_CONTROL_WALL_FLOWER = {2.58, 51.36, 0}; // was {32.58, 51.36}: x -30, the path from the old LEFT spot 3 (removed 2026-11-20) hit the HIVE
    public static double[] RED_CONTROL_SIDE_FLOWER = {54.85, 109.79, 0};
    /**
     * To the rear-wall (side) FLOWER from the audience half (red y < 72, e.g. RIGHT spot 2): a
     * straight line or the RED_CONTROL_SIDE_FLOWER spline clips the HIVE frame (x >= 47.3,
     * y 52.5-91.5), so DynamicAuto always splines through this point, toward the LOADING ZONE.
     * Checked on paper from RIGHT spot 2, RIGHT spot 1, the alliance-wall FLOWER and the GARDEN:
     * the robot stays 6+ in clear of the frame.
     */
    public static double[] RED_CONTROL_SIDE_FLOWER_FROM_AUDIENCE = {12, 110, 0};
    /**
     * LEFT spot 2 <-> alliance-wall FLOWER (2026-11-21): a spline that runs parallel to the HIVE frame
     * (x ~33-37), so it stays clear of a robot parked in the LOADING ZONE (our left edge at x 26+ there)
     * and of the frame (4.6 in). Two control points, far (high y) one first for the trip to the FLOWER;
     * DynamicAuto uses them reversed for the trip back. Checked on paper for both directions.
     */
    public static double[] RED_CONTROL_FRAME_ROUTE_FAR = {39, 108, 0};
    public static double[] RED_CONTROL_FRAME_ROUTE_AUDIENCE = {39, 60, 0};
    /**
     * Moving between launch points on opposite sides of the HIVE (audience-side CELL <-> far-side
     * CELL), from any spot to any spot, picked in INIT. AROUND: a spline with these two control
     * points, past the HIVE on the alliance-wall side. Used in travel order (the one nearer the start
     * first), so it works in both directions.
     * 2026-12-11: {23, 22} / {23, 122} (was {17, 50} / {17, 98}). The corridor between the alliance
     * wall and the HIVE frame (legs at x 47.3, y 52.5-91.5) is 47 in wide, so x 23 keeps the robot
     * (16 x 12.25 in, up to ~20 in across while it turns 180 deg) about centered in it. At x 17 a move
     * from the GARDEN intake pose drove over the alliance-wall FLOWER (0, 48) and RIGHT spot 2 <-> LEFT
     * spot 2 passed ~1 in from the LOADING ZONE. y moved out to 22 / 122 (symmetric about 72) so the
     * path reaches x ~23 sooner after leaving each end, before it passes the HIVE corners. On paper
     * (Bezier sampled, robot outline, every side-changing move): >= 2.7 in from the HIVE frame and
     * from the wall / FLOWER on every move, 12 in from the HIVE / 10 in from the wall for RIGHT spot 2
     * <-> LEFT spot 2. Tightest: spot 1 / start (x 60-64, under the HIVE) to LEFT spot 1 (HIVE ~3 in;
     * THROUGH suits those better) and leaving the GARDEN intake pose (wall ~3 in). Check on the field.
     * Earlier: {12, 50} / {12, 98}; one control point {24, 72} (clipped the HIVE corner on most moves
     * from spot 1 or the start), {16, 88}, {11, 88}, {0, 88}, {-5, 88}, {-10, 88}, {-7, 88}.
     */
    public static double[] RED_CONTROL_AROUND_HIVE_AUDIENCE = {23, 22, 0};
    public static double[] RED_CONTROL_AROUND_HIVE_FAR = {23, 122, 0};
    // Single-point AROUND spline, used 2026-11-07 (commit 0520b1b) to 2026-12-11; kept for reference
    // (not used; on paper the robot overlapped the HIVE corner on moves from RIGHT spot 1 / the RIGHT start):
    // public static double[] RED_CONTROL_AROUND_HIVE = {24, 72, 0};
    /**
     * THROUGH (since 2026-12-11): one Pedro path of straight lines from the robot through these two lane
     * waypoints, just outside the HIVE frame at each end of the lane under it (x 60, between the frame
     * triangles at x 47.3 / 96.7, which span y 52.5-91.5), to the target; the start side's waypoint
     * first. DynamicAuto skips a waypoint when the robot (or the target) is already in the lane
     * (THROUGH_LANE_TOLERANCE_IN), e.g. from RIGHT spot 1 / the RIGHT start, or to LEFT spot 1. The route
     * stays out of the AROUND space (alliance wall to x ~45 alongside the HIVE, y 52.5-91.5), which our
     * partner may be using: on paper (robot outline 16 x 12.25 in, heading profile included, every
     * cross-side move) only the wall FLOWER approach and RIGHT park poses themselves reach into it.
     * HIVE frame clearance: 6.6 in in the lane (heading 90 / 270), >= 6.2 in on every move except to /
     * from the wall FLOWER (3.5 in arriving, 4.4 leaving; at y 40 / 104 those clipped the frame corner
     * at (47.3, 52.5) and RIGHT park came within 1.5 in). Until 2026-12-11: separate paths, each ending
     * in a stop, via RIGHT spot 1 (60, 12) and LEFT spot 1 (60, 132); before 2026-12-10 two waypoints
     * (60, 30) / (60, 120).
     */
    public static double[] RED_THROUGH_HIVE_WAYPOINT_AUDIENCE = {60, 32, 0};
    public static double[] RED_THROUGH_HIVE_WAYPOINT_FAR = {60, 112, 0};
    public static double[] RED_CONTROL_PARK_LEFT = {24, 114, 0};
    public static double[] RED_CONTROL_PARK_RIGHT = {24, 102, 0};

    // ================================================================ lookups for one alliance

    private final boolean isRed;

    public Poses(boolean isRed) {
        this.isRed = isRed;
    }

    public Pose relocalizeStance() {
        return of(RED_RELOCALIZE_STANCE);
    }

    /** Start on the driver's RIGHT (red: RED_START_AUDIENCE_WALL) or LEFT (RED_START_FAR_WALL). */
    public Pose start(Side side) {
        return of(side == Side.RIGHT ? RED_START_AUDIENCE_WALL : RED_START_FAR_WALL);
    }

    /** RIGHT spots are the RED_LAUNCH_AUDIENCE_CELL_* values, LEFT spots RED_LAUNCH_FAR_CELL_*. */
    public Pose launch(LaunchPoint p) {
        if (p.side == Side.RIGHT) {
            return of(p.spot == 1 ? RED_LAUNCH_AUDIENCE_CELL_1 : RED_LAUNCH_AUDIENCE_CELL_2);
        }
        switch (p.spot) {
            case 1: return of(RED_LAUNCH_FAR_CELL_1);
            case 2: return of(RED_LAUNCH_FAR_CELL_2);
            default: return of(RED_LAUNCH_FAR_CELL_3);
        }
    }

    public Pose launchControl(LaunchPoint p) {
        if (p.side == Side.RIGHT) {
            return of(p.spot == 1 ? RED_CONTROL_LAUNCH_AUDIENCE_CELL_1 : RED_CONTROL_LAUNCH_AUDIENCE_CELL_2);
        }
        switch (p.spot) {
            case 1: return of(RED_CONTROL_LAUNCH_FAR_CELL_1);
            case 2: return of(RED_CONTROL_LAUNCH_FAR_CELL_2);
            default: return of(RED_CONTROL_LAUNCH_FAR_CELL_3);
        }
    }

    /**
     * AROUND control points (RED_CONTROL_AROUND_HIVE_AUDIENCE / _FAR) for a move from {@code start},
     * nearer-to-start first, so the same pair works in both directions.
     */
    public Pose[] hiveAroundControls(Pose start) {
        Pose a = of(RED_CONTROL_AROUND_HIVE_AUDIENCE);
        Pose b = of(RED_CONTROL_AROUND_HIVE_FAR);
        return start.distance(a) <= start.distance(b) ? new Pose[] {a, b} : new Pose[] {b, a};
        // Single-point version (2026-11-07 to 2026-12-11), kept for reference:
        // return new Pose[] {of(RED_CONTROL_AROUND_HIVE)};
    }

    /**
     * Lane waypoints for a move THROUGH the HIVE from the {@code from} side to the other: the {@code from}
     * side's waypoint first (RED_THROUGH_HIVE_WAYPOINT_AUDIENCE for RIGHT, _FAR for LEFT). Heading unused.
     */
    public Pose[] hiveThroughWaypoints(Side from) {
        Pose right = of(RED_THROUGH_HIVE_WAYPOINT_AUDIENCE);
        Pose left = of(RED_THROUGH_HIVE_WAYPOINT_FAR);
        return from == Side.RIGHT ? new Pose[] {right, left} : new Pose[] {left, right};
    }

    public Pose intakeApproach(IntakePoint p) {
        switch (p) {
            case GARDEN: return of(RED_GARDEN_APPROACH);
            case RIGHT_FLOWER: return of(RED_RIGHT_FLOWER_APPROACH);
            default: return of(RED_LEFT_FLOWER_APPROACH);
        }
    }

    public Pose intake(IntakePoint p) {
        switch (p) {
            case GARDEN: return of(RED_GARDEN_INTAKE);
            case RIGHT_FLOWER: return of(RED_RIGHT_FLOWER_INTAKE);
            default: return of(RED_LEFT_FLOWER_INTAKE);
        }
    }

    public Pose intakeControl(IntakePoint p) {
        switch (p) {
            case GARDEN: return of(RED_CONTROL_GARDEN);
            case RIGHT_FLOWER: return of(RED_CONTROL_WALL_FLOWER);
            default: return of(RED_CONTROL_SIDE_FLOWER);
        }
    }

    /** LEFT spot 2 -> alliance-wall FLOWER controls (far one first); reverse them for the trip back. */
    public Pose[] frameRouteControls() {
        return new Pose[] {of(RED_CONTROL_FRAME_ROUTE_FAR), of(RED_CONTROL_FRAME_ROUTE_AUDIENCE)};
    }

    /** Spline control for the rear-wall FLOWER from the audience half (see RED_CONTROL_SIDE_FLOWER_FROM_AUDIENCE). */
    public Pose sideFlowerFromAudienceControl() {
        return of(RED_CONTROL_SIDE_FLOWER_FROM_AUDIENCE);
    }

    /** True if {@code p} is on the audience half of the field in the red frame (red y < 72; blue y > 72). */
    public boolean onAudienceHalf(Pose p) {
        return isRed ? p.y() < FIELD_SIZE / 2 : p.y() > FIELD_SIZE / 2;
    }

    /** Park at the driver's RIGHT end of the LOADING ZONE (RED_PARK_RIGHT) or LEFT end (RED_PARK_LEFT). */
    public Pose park(Side side) {
        return of(side == Side.RIGHT ? RED_PARK_RIGHT : RED_PARK_LEFT);
    }

    public Pose parkControl(Side side) {
        return of(side == Side.RIGHT ? RED_CONTROL_PARK_RIGHT : RED_CONTROL_PARK_LEFT);
    }

    // ================================================================ helpers

    /** Red-alliance {x, y, headingDeg}; rotated 180 deg about the field center for blue. */
    private Pose of(double[] p) {
        double x = p[0], y = p[1], headingDeg = p[2];
        if (!isRed) {
            x = FIELD_SIZE - x;
            y = FIELD_SIZE - y;
            headingDeg += 180;
        }
        return new Pose(x, y, Math.toRadians(normalizeDeg(headingDeg)));
    }

    /** Wraps to (-180, 180]. */
    private static double normalizeDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
