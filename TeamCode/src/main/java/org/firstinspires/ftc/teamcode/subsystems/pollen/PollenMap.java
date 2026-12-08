package org.firstinspires.ftc.teamcode.subsystems.pollen;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/**
 * Field memory of floor POLLEN, and a count of what went into the intake, from the front PollenCam alone.
 *
 * PollenTracker reports balls only while they're in view and forgets one 0.3 s after it leaves. This remembers
 * every ball it has seen, and works out what happened to one it stops seeing:
 * <ul>
 *   <li>still in the camera's clear view but not seen for GONE_AFTER_SEC: it's gone (knocked away, taken);</li>
 *   <li>out of view, and the robot has driven up to where it was (its remembered spot is now at the rollers),
 *       while the intake runs: it went in, so {@link #collected()} goes up by one. The last 12.6 in. in front of
 *       the robot is blind, so this is how the camera "sees" a ball go in;</li>
 *   <li>out of view anywhere else for FORGET_AFTER_SEC: forgotten.</li>
 * </ul>
 * Auto uses the count since the last volley as "POLLEN on board" (a volley empties the robot), so no extra sensor
 * is needed. It can miss: a ball that was never confirmed (fast, at a wall) isn't counted, and a ball the bumper
 * pushes away just in front of the intake is counted. Auto combines it with what each pickup should give
 * (see AutoBlocks). Call {@link #update} once per loop, after {@code PollenTracker.update}.
 */
public class PollenMap {
    /** Sightings closer than this to a remembered ball are the same ball. */
    public static double MERGE_IN = 3.0;
    /** In clear view this long without a sighting = gone. */
    public static double GONE_AFTER_SEC = 0.4;
    /** Out of view this long = forget it (another robot may have moved it). */
    public static double FORGET_AFTER_SEC = 12.0;

    // Where the PollenCam reliably sees a floor ball, robot frame (PollenConstants: 60.7 deg wide, nearest ball
    // 12.6 in. ahead of the robot center, MAX_RANGE 72 in.), kept a little inside those limits.
    public static double VIEW_HALF_ANGLE_DEG = 27;
    public static double VIEW_MIN_IN = 15;
    public static double VIEW_MAX_IN = 60;

    /**
     * The intake mouth, robot frame: a remembered ball that comes within INTAKE_MOUTH_IN ahead of the robot center
     * (about the front bumper plus the rollers' reach; PICKUP_BALL_FORWARD is 6) while the intake runs counts as
     * collected right then, so the count keeps up even at full speed. Measure on the robot.
     */
    public static double INTAKE_MOUTH_IN = 10;
    public static double INTAKE_ZONE_BEHIND_IN = 6;
    public static double INTAKE_ZONE_HALF_WIDTH_IN = 7;

    public static final class Ball {
        public final int id;
        public double x, y;
        long lastSeenNanos;
        long inViewSinceNanos = 0;

        Ball(int id, double x, double y, long now) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.lastSeenNanos = now;
        }
    }

    private final List<Ball> balls = new ArrayList<>();
    private int nextId = 1;
    private int collected = 0;

    public void update(Pose pose, List<PollenTracker.Sighting> seen, boolean intaking) {
        long now = System.nanoTime();
        List<Ball> matched = new ArrayList<>();
        for (PollenTracker.Sighting s : seen) {
            Ball best = null;
            double bestD = MERGE_IN;
            for (Ball b : balls) {
                if (matched.contains(b)) continue;
                double d = Math.hypot(b.x - s.fieldX, b.y - s.fieldY);
                if (d <= bestD) {
                    best = b;
                    bestD = d;
                }
            }
            if (best == null) {
                best = new Ball(nextId++, s.fieldX, s.fieldY, now);
                balls.add(best);
            }
            best.x = s.fieldX;
            best.y = s.fieldY;
            best.lastSeenNanos = now;
            best.inViewSinceNanos = 0;
            matched.add(best);
        }

        for (Iterator<Ball> it = balls.iterator(); it.hasNext(); ) {
            Ball b = it.next();
            if (matched.contains(b)) continue;
            double[] rel = relative(pose, b.x, b.y);
            if (inView(rel)) {
                if (b.inViewSinceNanos == 0) b.inViewSinceNanos = now;
                if ((now - b.inViewSinceNanos) / 1e9 >= GONE_AFTER_SEC) it.remove();
                continue;
            }
            b.inViewSinceNanos = 0;
            double unseen = (now - b.lastSeenNanos) / 1e9;
            if (intaking && inIntakeZone(rel)) {
                collected++;
                it.remove();
            } else if (unseen >= FORGET_AFTER_SEC) {
                it.remove();
            }
        }
    }

    /** Balls that went into the intake since the robot started (take differences, e.g. since the last volley). */
    public int collected() {
        return collected;
    }

    /** Ids of the remembered balls inside a field rectangle {x0, y0, x1, y1}. */
    public Set<Integer> idsIn(double[] rect) {
        Set<Integer> out = new TreeSet<>();
        for (Ball b : balls) if (inside(rect, b.x, b.y)) out.add(b.id);
        return out;
    }

    public List<Ball> balls() {
        return balls;
    }

    public static boolean inside(double[] rect, double x, double y) {
        return x >= rect[0] && x <= rect[2] && y >= rect[1] && y <= rect[3];
    }

    /** {forward, left} of a field point from the robot center. */
    static double[] relative(Pose pose, double x, double y) {
        double dx = x - pose.x(), dy = y - pose.y();
        double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
        return new double[] {dx * c + dy * s, -dx * s + dy * c};
    }

    static boolean inView(double[] rel) {
        double range = Math.hypot(rel[0], rel[1]);
        return rel[0] > 0 && range >= VIEW_MIN_IN && range <= VIEW_MAX_IN
                && Math.abs(Math.toDegrees(Math.atan2(rel[1], rel[0]))) <= VIEW_HALF_ANGLE_DEG;
    }

    static boolean inIntakeZone(double[] rel) {
        return rel[0] <= INTAKE_MOUTH_IN && rel[0] >= -INTAKE_ZONE_BEHIND_IN
                && Math.abs(rel[1]) <= INTAKE_ZONE_HALF_WIDTH_IN;
    }
}
