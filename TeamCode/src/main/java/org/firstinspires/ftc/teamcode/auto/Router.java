package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * Plans a travel path between any two spots on our half of the field (RED-side coordinates), the way the generated
 * legs in {@link Leg} were made: one smooth Bezier curve that leaves {@code from} in the direction the robot is
 * already going (backing out of a pickup, say), arrives at {@code to} already driving the way the next pickup
 * goes, keeps the robot clear of the walls and of our side of the HIVE frame, and is as quick as possible to drive.
 *
 * Auto uses it when the robot isn't where a leg starts (bumped, a camera grab, a pickup cut short): it drives from
 * where it actually is instead of first trying to get back onto the drawn path ({@link AutoPaths#travel}).
 */
public final class Router {
    private Router() {}

    /** Our side of the HIVE frame (the visualizer's red HIVE rectangle). */
    public static double HIVE_X0 = 46, HIVE_X1 = 48.6, HIVE_Y0 = 50, HIVE_Y1 = 91.4;
    /** Robot center to the HIVE frame: half the robot's diagonal (16 in. square) plus a little. */
    public static double HIVE_CLEAR = 11.8;
    /** Stay on our half of the field. */
    public static double MAX_X = 68;
    /**
     * Keep out of the lane under our HIVE, between our side of its frame and the middle line (2026-12-16: the robot
     * went "through the middle when it wasn't supposed to"): a path may pass our side of the HIVE only on the wall
     * side, unless it starts or ends in that lane (the middle sweep's legs, or a robot already there). The only
     * generated leg that used it was the far FLOWER to the tuned spot; a re-plan on the robot could pick it too.
     */
    public static boolean KEEP_OUT_OF_MIDDLE = true;
    /** Robot center to a wall, except near the ends (pickups are against walls). */
    public static double WALL_CLEAR = 9;
    /** How far from each end the wall rule is relaxed (in. along the path). */
    public static double END_ZONE_IN = 10;
    /**
     * Robot center to a FLOWER's footprint (RobotShape), for legs that pass one: outside the heading hold
     * (RobotShape.flowerHold, which keeps a robot square to the FLOWER so its corners and dropdown don't sweep into
     * it), plus 2.5 in. for the robot cutting inside a curve at speed. Not checked near an end that is at that
     * FLOWER (backing out of it, or lining up for it).
     */
    public static double FLOWER_CLEAR = RobotShape.FLOWER_HOLD_IN + RobotShape.FLOWER_BLEND_IN + 2.5;
    /** Robot center this close to a wall: it may only be heading into the wall this fast (in/s). */
    public static double WALL_APPROACH_IN = 14, WALL_APPROACH_SPEED = 25;

    // Rough drive model for comparing shapes (Pedro's real speeds decide the actual time).
    public static double VMAX = 60, ACCEL = 90, LATERAL = 110;

    private static final int N = 48;

    /**
     * Control points (start, controls..., end) of the quickest clear curve, or a straight line if nothing clear was
     * found. {@code departDeg} / {@code approachDeg}: direction of travel at the start / end, RED-side degrees; NaN
     * means any. {@code startSpeed}: in/s the robot is already going at the start (it arrives at {@code to} stopped).
     * {@code fine} = search more shapes (offline); otherwise quick enough for one loop on the robot.
     */
    public static Pose[] route(Pose from, double departDeg, Pose to, double approachDeg, double startSpeed, boolean fine) {
        boolean freeA = Double.isNaN(departDeg), freeB = Double.isNaN(approachDeg);
        double dax = freeA ? 0 : Math.cos(Math.toRadians(departDeg)), day = freeA ? 0 : Math.sin(Math.toRadians(departDeg));
        double dbx = freeB ? 0 : Math.cos(Math.toRadians(approachDeg)), dby = freeB ? 0 : Math.sin(Math.toRadians(approachDeg));
        // At least MIN_STRAIGHT_IN straight out of / into a pickup: backing out of a FLOWER sideways would hit it.
        double[] reach = fine ? new double[] {8, 12, 16, 20, 26, 32, 40, 48} : new double[] {10, 20, 32};
        double step = fine ? 3 : 8;
        double[][] best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        for (double a : freeA ? new double[] {0} : reach) {
            for (double b : freeB ? new double[] {0} : reach) {
                double[] p0 = {from.x(), from.y()}, p1 = {from.x() + a * dax, from.y() + a * day};
                double[] p3 = {to.x() - b * dbx, to.y() - b * dby}, p4 = {to.x(), to.y()};
                // middle control point: halfway between the two tangent points, then a grid
                for (int i = -1; ; i++) {
                    double[] m;
                    if (i < 0) m = new double[] {(p1[0] + p3[0]) / 2, (p1[1] + p3[1]) / 2};
                    else {
                        int cols = (int) (MAX_X / step) + 1;
                        double mx = (i % cols) * step, my = (i / cols) * step;
                        if (my > 144) break;
                        m = new double[] {mx, my};
                    }
                    // A free end gets its tangent point FREE_END_IN toward the middle point: the curve then isn't
                    // stretched at that end (Pedro ends a path a fixed share of the curve early, which is inches if
                    // the last control point is far away, and the robot would still be at speed there).
                    java.util.List<double[]> l = new java.util.ArrayList<>();
                    l.add(p0);
                    l.add(freeA ? toward(p0, m) : p1);
                    l.add(m);
                    l.add(freeB ? toward(p4, m) : p3);
                    l.add(p4);
                    double[][] pts = l.toArray(new double[0][]);
                    double c = cost(pts, startSpeed);
                    if (c < bestCost) {
                        bestCost = c;
                        best = pts;
                    }
                }
            }
        }
        // Offline only (LegGen): nothing clear with one middle point (round the alliance FLOWER and into the GARDEN
        // beside the red wall, say): try two, on a coarser grid. Too slow for the robot's re-plans.
        if (best == null && fine) best = twoMiddles(from, to, freeA, freeB, dax, day, dbx, dby, startSpeed);
        if (best == null) return new Pose[] {from, to};
        Pose[] out = new Pose[best.length];
        out[0] = from;
        for (int i = 1; i < best.length - 1; i++) out[i] = p(best[i]);
        out[best.length - 1] = to;
        return out;
    }

    /** {@link #twoMiddles}: grid step for the two middle points (in.). */
    public static double TWO_MIDDLE_STEP = 6;

    /** The quickest clear curve with two middle control points (a 6-point Bezier), or null. */
    private static double[][] twoMiddles(Pose from, Pose to, boolean freeA, boolean freeB, double dax, double day,
                                         double dbx, double dby, double startSpeed) {
        double[] reach = {8, 14, 20, 28, 40};
        int cols = (int) (MAX_X / TWO_MIDDLE_STEP) + 1, rows = (int) (144 / TWO_MIDDLE_STEP) + 1;
        double[][] best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        for (double a : freeA ? new double[] {0} : reach)
            for (double b : freeB ? new double[] {0} : reach)
                for (int i = 0; i < cols * rows; i++)
                    for (int j = 0; j < cols * rows; j++) {
                        double[] m1 = {(i % cols) * TWO_MIDDLE_STEP, (i / cols) * TWO_MIDDLE_STEP};
                        double[] m2 = {(j % cols) * TWO_MIDDLE_STEP, (j / cols) * TWO_MIDDLE_STEP};
                        if (hiveGap(m1[0], m1[1]) < 1 || hiveGap(m2[0], m2[1]) < 1) continue;
                        double[] p0 = {from.x(), from.y()}, p5 = {to.x(), to.y()};
                        double[] p1 = freeA ? toward(p0, m1) : new double[] {from.x() + a * dax, from.y() + a * day};
                        double[] p4 = freeB ? toward(p5, m2) : new double[] {to.x() - b * dbx, to.y() - b * dby};
                        double[][] pts = {p0, p1, m1, m2, p4, p5};
                        double c = cost(pts, startSpeed);
                        if (c < bestCost) {
                            bestCost = c;
                            best = pts;
                        }
                    }
        return best;
    }

    /** Estimated seconds to drive the curve through these control points (red side), infinity if not clear. */
    public static double seconds(Pose[] pts, double startSpeed) {
        double[][] q = new double[pts.length][];
        for (int i = 0; i < pts.length; i++) q[i] = new double[] {pts[i].x(), pts[i].y()};
        return cost(q, startSpeed);
    }

    /** Free ends: tangent point this far from the end, toward the middle control point. */
    public static double FREE_END_IN = 8;

    private static double[] toward(double[] end, double[] m) {
        double dx = m[0] - end[0], dy = m[1] - end[1], d = Math.hypot(dx, dy);
        double k = Math.min(FREE_END_IN, d / 2) / Math.max(d, 1e-6);
        return new double[] {end[0] + dx * k, end[1] + dy * k};
    }

    private static Pose p(double[] q) {
        return new Pose(Math.round(q[0] * 1000) / 1000.0, Math.round(q[1] * 1000) / 1000.0, 0);
    }

    /** Estimated seconds to drive the curve, or infinity if it isn't clear. */
    static double cost(double[][] pts, double startSpeed) {
        double[][] s = new double[N + 1][];
        for (int i = 0; i <= N; i++) s[i] = bez(pts, (double) i / N);
        double[] ds = new double[N + 1];
        double total = 0;
        for (int i = 1; i <= N; i++) {
            ds[i] = Math.hypot(s[i][0] - s[i - 1][0], s[i][1] - s[i - 1][1]);
            total += ds[i];
        }
        if (total < 1e-6) return Double.POSITIVE_INFINITY;
        double along = 0;
        double startGap = wallGap(s[0][0], s[0][1]), endGap = wallGap(s[N][0], s[N][1]);
        boolean lane = !KEEP_OUT_OF_MIDDLE || inLane(s[0][0], s[0][1]) || inLane(s[N][0], s[N][1]);
        boolean startAtFlower = RobotShape.flowerGap(s[0][0], s[0][1]) < FLOWER_CLEAR + 12;
        boolean endAtFlower = RobotShape.flowerGap(s[N][0], s[N][1]) < FLOWER_CLEAR + 12;
        for (int i = 0; i <= N; i++) {
            along += ds[i];
            double x = s[i][0], y = s[i][1];
            if (x > MAX_X || hiveGap(x, y) < HIVE_CLEAR) return Double.POSITIVE_INFINITY;
            if (!lane && laneGap(x, y) < HIVE_CLEAR) return Double.POSITIVE_INFINITY;
            if (RobotShape.flowerGap(x, y) < FLOWER_CLEAR && !(startAtFlower && along < END_ZONE_IN)
                    && !(endAtFlower && total - along < END_ZONE_IN)) return Double.POSITIVE_INFINITY;
            double gap = wallGap(x, y);
            double need = WALL_CLEAR;
            if (along < END_ZONE_IN) need = Math.min(need, startGap - 0.5);
            if (total - along < END_ZONE_IN) need = Math.min(need, endGap - 0.5);
            if (gap < need) return Double.POSITIVE_INFINITY;
        }
        // speed limit from curvature, then accelerate / brake passes
        double[] v = new double[N + 1];
        for (int i = 0; i <= N; i++) {
            double k = 0;
            if (i > 0 && i < N) {
                double h1 = Math.atan2(s[i][1] - s[i - 1][1], s[i][0] - s[i - 1][0]);
                double h2 = Math.atan2(s[i + 1][1] - s[i][1], s[i + 1][0] - s[i][0]);
                double dh = Math.abs(Math.atan2(Math.sin(h2 - h1), Math.cos(h2 - h1)));
                k = dh / Math.max(1e-6, (ds[i] + ds[i + 1]) / 2);
            }
            v[i] = k < 1e-6 ? VMAX : Math.min(VMAX, Math.sqrt(LATERAL / k));
        }
        v[0] = Math.min(v[0], startSpeed);
        v[N] = 0;
        for (int i = 1; i <= N; i++) v[i] = Math.min(v[i], Math.sqrt(v[i - 1] * v[i - 1] + 2 * ACCEL * ds[i]));
        for (int i = N - 1; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] * v[i + 1] + 2 * ACCEL * ds[i + 1]));
        // ending (or starting) next to a wall: the last (first) stretch must not point into it
        if (endGap < WALL_APPROACH_IN && into(s[N - 1], s[N], s[N]) > END_INTO_WALL) return Double.POSITIVE_INFINITY;
        if (startGap < WALL_APPROACH_IN && into(s[0], s[1], s[0]) > END_INTO_WALL) return Double.POSITIVE_INFINITY;
        // near a wall, don't drive into it fast: a robot that comes in steeply overshoots into the wall
        double fromEnd = 0;
        for (int i = N - 1; i >= 1; i--) {
            fromEnd += ds[i + 1];
            if (fromEnd < 8) continue; // the last few inches: it is braking to a stop there anyway
            double x = s[i][0], y = s[i][1], gap = wallGap(x, y);
            if (gap >= WALL_APPROACH_IN) continue;
            double tx = s[i + 1][0] - s[i - 1][0], ty = s[i + 1][1] - s[i - 1][1], tl = Math.hypot(tx, ty);
            if (tl < 1e-6) continue;
            double toward = (x == gap ? -tx : 144 - x == gap ? tx : y == gap ? -ty : ty) / tl;
            if (toward * v[i] > WALL_APPROACH_SPEED) return Double.POSITIVE_INFINITY;
        }
        double t = 0;
        for (int i = 1; i <= N; i++) t += ds[i] / Math.max(2, (v[i] + v[i - 1]) / 2);
        return t;
    }

    /** How directly (sine of the angle; negative = away) going from a to b heads into the wall nearest p. */
    static double into(double[] a, double[] b, double[] p) {
        double tx = b[0] - a[0], ty = b[1] - a[1], tl = Math.hypot(tx, ty), x = p[0], y = p[1], gap = wallGap(x, y);
        if (tl < 1e-6) return 0;
        return (x == gap ? -tx : 144 - x == gap ? tx : y == gap ? -ty : ty) / tl;
    }

    /** At an end next to a wall, the path may head into that wall at most this much (sine of the angle). */
    public static double END_INTO_WALL = 0.5;

    static double wallGap(double x, double y) {
        return Math.min(Math.min(x, 144 - x), Math.min(y, 144 - y));
    }

    /** Distance (in.) from the lane under our HIVE: our side of its frame to the middle line, its whole length. */
    static double laneGap(double x, double y) {
        return Math.hypot(Math.max(HIVE_X0 - x, 0), Math.max(Math.max(HIVE_Y0 - y, 0), y - HIVE_Y1));
    }

    /** A path's end in the lane: at the middle sweep (its x), or a robot inside the lane's keep-out already. */
    static boolean inLane(double x, double y) {
        return x >= FieldPoses.MIDDLE_TOP.x() - 1 || laneGap(x, y) < HIVE_CLEAR;
    }

    static double hiveGap(double x, double y) {
        return Math.hypot(Math.max(Math.max(HIVE_X0 - x, 0), x - HIVE_X1), Math.max(Math.max(HIVE_Y0 - y, 0), y - HIVE_Y1));
    }

    static double[] bez(double[][] p, double t) {
        int n = p.length;
        double[][] q = new double[n][];
        for (int i = 0; i < n; i++) q[i] = p[i].clone();
        for (int k = n - 1; k > 0; k--)
            for (int i = 0; i < k; i++) {
                q[i][0] = q[i][0] * (1 - t) + q[i + 1][0] * t;
                q[i][1] = q[i][1] * (1 - t) + q[i + 1][1] * t;
            }
        return q[0];
    }
}
