package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Alliance;

import java.util.EnumMap;

/** Builds every {@link Leg} as a Pedro path for one alliance, once, during init. */
public class AutoPaths {
    public final Alliance alliance;
    private final Follower follower;
    private final EnumMap<Leg, Path> built = new EnumMap<>(Leg.class);

    public AutoPaths(Alliance alliance, Follower follower) {
        this.alliance = alliance;
        this.follower = follower;
        for (Leg leg : Leg.values()) built.put(leg, build(leg));
    }

    /** One leg, or several joined into one path the robot drives without stopping in between. */
    public Path get(Leg... legs) {
        if (legs.length == 1) return built.get(legs[0]);
        Path[] parts = new Path[legs.length];
        for (int i = 0; i < legs.length; i++) parts[i] = built.get(legs[i]);
        return path(parts);
    }

    /**
     * Same, capped at {@code maxSpeed} in/s while this path runs (0 = no cap), e.g. to creep into POLLEN.
     * Uses Foresight's velocity constraint; other algorithms ignore the cap.
     */
    public Path get(double maxSpeed, Leg... legs) {
        Path p = get(legs);
        if (maxSpeed <= 0 || !(follower.algorithm() instanceof Foresight)) return p;
        return p.with(((Foresight) follower.algorithm()).config.maxVelocityConstraint.at(maxSpeed));
    }

    /**
     * The robot is more than this far (in.) from the leg it's about to drive (bumped, a camera grab, a pickup cut
     * short): plan a new path from where it is instead ({@link Router}), rather than first driving back to the leg.
     */
    public static double REROUTE_IN = 6;
    /** How many times a leg was re-planned this run (telemetry). */
    public int reroutes = 0;

    /**
     * The path for a travel leg, decided when the leg starts: the planned one if the robot is on it (within
     * REROUTE_IN of any point of it), otherwise a new one from here to the same end, arriving the same way, with the
     * same heading rule. The robot doesn't have to be at the start: Pedro picks up the leg from its closest point.
     */
    /** A re-planned leg doesn't keep going the robot's way if it would then end up this close to a wall (in.). */
    public static double BRAKE_WALL_MARGIN_IN = 3;

    /**
     * Legs that come into their end sideways next to a wall: their last SIDE_END_IN in. run at up to SIDE_END_SPEED in/s.
     * MIDDLE_TO_GARDEN (only the tip check's refill drives it) strafes west into the GARDEN line-up and ran on past it
     * into the red wall at 22 in/s in the sim.
     */
    public static final java.util.EnumSet<Leg> SIDE_ARRIVAL = java.util.EnumSet.of(Leg.MIDDLE_TO_GARDEN);
    public static double SIDE_END_IN = 16;
    public static double SIDE_END_SPEED = 12;

    public Path travel(Leg leg) {
        Path p = travelPath(leg);
        return SIDE_ARRIVAL.contains(leg) ? slowEnd(p, 1000, SIDE_END_IN, SIDE_END_SPEED, leg.heading) : p;
    }

    private Path travelPath(Leg leg) {
        Path planned = built.get(leg);
        Pose now = follower.pose();
        double t = closestT(planned, now.toVector2D());
        double off = planned.curve.get(t).distance(now.toVector2D());
        if (off <= REROUTE_IN) {
            if (t > 0.01) return planned; // on the leg, somewhere along it
            // at (or just short of / past) the start: start the same curve exactly where the robot is, so Pedro
            // never begins behind the path (its closest-point search can then jump to the end and stop at once)
            Pose[] red = leg.points();
            Pose[] pts = new Pose[red.length];
            for (int i = 0; i < red.length; i++) pts[i] = alliance.fromRed(red[i]);
            pts[0] = now;
            return leg.heading.applyTo(pts.length == 2 ? line(pts[0], pts[1]) : curve(pts), alliance);
        }
        reroutes++;
        Pose red = alliance.fromRed(now); // the 180 deg alliance turn is its own inverse
        com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
        if (alliance != Alliance.RED) v = v.times(-1); // red-side direction
        double speed = v.magnitude();
        double depart = speed > 10 ? Math.toDegrees(v.theta()) : Double.NaN;
        // Don't carry on toward a wall the robot can't stop short of (a camera grab next to one hands over at
        // 35-45 in/s): leave the start direction free, so the path turns away and Pedro brakes at once.
        if (!Double.isNaN(depart)) {
            double stop = speed * speed / (2 * Router.ACCEL);
            double gapNow = Router.wallGap(red.x(), red.y());
            double gapThen = Router.wallGap(red.x() + stop * Math.cos(v.theta()), red.y() + stop * Math.sin(v.theta()));
            if (gapThen < gapNow - 1 && gapThen < Router.WALL_CLEAR + BRAKE_WALL_MARGIN_IN) depart = Double.NaN;
        }
        Pose[] r = Router.route(red, depart, leg.end(), leg.approachDeg(), Math.min(speed, 40), false);
        Pose[] pts = new Pose[r.length];
        for (int i = 0; i < r.length; i++) pts[i] = alliance.fromRed(r[i]);
        return leg.heading.applyTo(pts.length == 2 ? line(pts[0], pts[1]) : curve(pts), alliance);
    }

    /**
     * Curve parameter (0-1) of the point of {@code path} closest to {@code p}. Samples the whole curve first, so it
     * can't be fooled by a point behind the start (Pedro's own search starts from a guess and can jump).
     */
    public static double closestT(Path path, com.pedropathing.math.Vector2D p) {
        double best = 0, bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= 100; i++) {
            double d = path.curve.get(i / 100.0).distanceSquared(p);
            if (d < bestD) { bestD = d; best = i / 100.0; }
        }
        for (double step = 0.005; step > 1e-4; step /= 2) { // refine around it
            for (double t : new double[] {best - step, best + step}) {
                if (t < 0 || t > 1) continue;
                double d = path.curve.get(t).distanceSquared(p);
                if (d < bestD) { bestD = d; best = t; }
            }
        }
        return best;
    }

    /** Share of the robot's natural braking a slow end uses to get down to its end speed. */
    public static double SLOW_END_BRAKING = 0.9;

    /**
     * {@code path} at up to {@code cap} in/s, then its last {@code lastIn} in. at up to {@code endCap}: arrives slowly
     * and stops on its end point instead of rolling past it (into a FLOWER or a wall).
     */
    public Path slowEnd(Path path, double cap, double lastIn, double endCap, Heading heading) {
        if (!(follower.algorithm() instanceof Foresight)) return path;
        double length = path.curve.length();
        if (length <= lastIn + 0.5) return path.with(((Foresight) follower.algorithm()).config.maxVelocityConstraint.at(endCap));
        Path split = capUntil(path, 1 - lastIn / length, cap, heading); // first part at cap, the rest uncapped
        if (split == path) return path.with(((Foresight) follower.algorithm()).config.maxVelocityConstraint.at(cap));
        try {
            java.util.List<com.pedropathing.math.Vector2D> pts = controlPoints(path);
            int n = pts.size();
            com.pedropathing.math.Vector2D[] q = pts.toArray(new com.pedropathing.math.Vector2D[0]);
            com.pedropathing.math.Vector2D[] left = new com.pedropathing.math.Vector2D[n], right = new com.pedropathing.math.Vector2D[n];
            double tSplit = 1 - lastIn / length;
            for (int k = 0; k < n; k++) {
                left[k] = q[0];
                right[n - 1 - k] = q[n - 1 - k];
                for (int i = 0; i < n - 1 - k; i++) q[i] = q[i].times(1 - tSplit).plus(q[i + 1].times(tSplit));
            }
            Foresight fs = (Foresight) follower.algorithm();
            // Pedro applies a part's speed cap only once the robot is on that part, so the first part itself slows
            // to endCap by its end (braking at SLOW_END_BRAKING of the robot's natural rate), rather than arriving at cap.
            Path first = (n == 2 ? line(left[0], left[1]) : curve(left)).with(fs.config.maxVelocityConstraint.at(cap),
                    fs.config.maxDecelerationScale.at(SLOW_END_BRAKING), fs.config.coastDownToVelocity.at(endCap));
            Path last = (n == 2 ? line(right[0], right[1]) : curve(right)).with(fs.config.maxVelocityConstraint.at(endCap));
            return heading.applyTo(path(first, last), alliance);
        } catch (RuntimeException e) {
            return path.with(((Foresight) follower.algorithm()).config.maxVelocityConstraint.at(cap));
        }
    }

    /**
     * The same path, but no faster than {@code cap} in/s up to curve parameter {@code tSplit}, then at full speed:
     * one path the robot drives without stopping (Pedro moves on to the second part on its own). Used to finish a
     * volley before the robot crosses to the other half of the field. {@code heading} = the leg's heading rule.
     */
    public Path capUntil(Path path, double tSplit, double cap, Heading heading) {
        return capUntil(path, 0, tSplit, cap, heading);
    }

    /**
     * Same, starting at curve parameter {@code tStart} (where the robot is): the part behind it is left out. Otherwise
     * Pedro starts the capped path from its first point. A robot that had backed out of a FLOWER, 8 in. along its next
     * leg, drove back toward the FLOWER turned 30 deg off square (sim, a volley into the near CELL after a TIP that
     * didn't happen).
     */
    public Path capUntil(Path path, double tStart, double tSplit, double cap, Heading heading) {
        if (!(follower.algorithm() instanceof Foresight) || tSplit <= 0.01 || tSplit >= 0.99) return path;
        try {
            java.util.List<com.pedropathing.math.Vector2D> pts = controlPoints(path);
            if (pts == null || pts.size() < 2) return path;
            int n = pts.size();
            com.pedropathing.math.Vector2D[] q = pts.toArray(new com.pedropathing.math.Vector2D[0]);
            if (tStart > 0.01 && tStart < tSplit - 0.01) { // keep the part from tStart on (de Casteljau, right half)
                com.pedropathing.math.Vector2D[] r = new com.pedropathing.math.Vector2D[n];
                for (int k = 0; k < n; k++) {
                    r[n - 1 - k] = q[n - 1 - k];
                    for (int i = 0; i < n - 1 - k; i++) q[i] = q[i].times(1 - tStart).plus(q[i + 1].times(tStart));
                }
                q = r;
                tSplit = (tSplit - tStart) / (1 - tStart); // the right half's parameter runs linearly over [tStart, 1]
            }
            com.pedropathing.math.Vector2D[] left = new com.pedropathing.math.Vector2D[n], right = new com.pedropathing.math.Vector2D[n];
            for (int k = 0; k < n; k++) { // de Casteljau: split the Bezier at tSplit
                left[k] = q[0];
                right[n - 1 - k] = q[n - 1 - k];
                for (int i = 0; i < n - 1 - k; i++) q[i] = q[i].times(1 - tSplit).plus(q[i + 1].times(tSplit));
            }
            // A straight leg (a re-plan Router couldn't curve) has 2 points: Pedro's curve() needs 3, so use lines.
            // This threw "Too few control points" before, which ends the OpMode: the rest of auto was lost.
            Path slow = (n == 2 ? line(left[0], left[1]) : curve(left))
                    .with(((Foresight) follower.algorithm()).config.maxVelocityConstraint.at(cap));
            Path fast = n == 2 ? line(right[0], right[1]) : curve(right);
            return heading.applyTo(path(slow, fast), alliance);
        } catch (RuntimeException e) {
            return path; // never stop auto over a speed cap: drive the leg uncapped (the volley logic still waits)
        }
    }

    private static java.util.List<com.pedropathing.math.Vector2D> controlPoints(Path path) {
        if (path.curve instanceof com.pedropathing.paths.curves.bezier.BezierCurve)
            return ((com.pedropathing.paths.curves.bezier.BezierCurve) path.curve).getControlPoints();
        java.util.List<com.pedropathing.math.Vector2D> two = new java.util.ArrayList<>();
        two.add(path.curve.get(0));
        two.add(path.curve.get(1));
        return two;
    }

    /** Straight line from where the robot is now to a red-side target. Null if already within an inch. */
    public Path fromHere(Pose redTarget, Heading heading) {
        Pose now = follower.pose();
        Pose target = alliance.fromRed(redTarget);
        if (now.distance(target) < 1.0) return null;
        return heading.applyTo(line(now, target), alliance);
    }

    /**
     * {@code leg} (as drawn) from its start to curve parameter {@code t}, where the robot stops: the same curve, cut
     * short (de Casteljau). For the volley after a FLOWER (AutoBlocks.exitShot); the rest of the leg follows after it.
     */
    public Path legUntil(Leg leg, double t, Heading heading) {
        return cut(get(leg), t, heading);
    }

    /** {@code path} (field, a single curve) from its start to curve parameter {@code t}: the same curve, cut short. */
    public Path cut(Path path, double t, Heading heading) {
        java.util.List<com.pedropathing.math.Vector2D> pts = controlPoints(path);
        int n = pts.size();
        com.pedropathing.math.Vector2D[] q = pts.toArray(new com.pedropathing.math.Vector2D[0]);
        com.pedropathing.math.Vector2D[] left = new com.pedropathing.math.Vector2D[n];
        for (int k = 0; k < n; k++) {
            left[k] = q[0];
            for (int i = 0; i < n - 1 - k; i++) q[i] = q[i].times(1 - t).plus(q[i + 1].times(t));
        }
        return heading.applyTo(n == 2 ? line(left[0], left[1]) : curve(left), alliance);
    }

    public Pose pose(Pose red) {
        return alliance.fromRed(red);
    }

    private Path build(Leg leg) {
        Pose[] red = leg.points();
        Pose[] pts = new Pose[red.length];
        for (int i = 0; i < red.length; i++) pts[i] = alliance.fromRed(red[i]);
        Path p = pts.length == 2 ? line(pts[0], pts[1]) : curve(pts);
        return leg.heading.applyTo(p, alliance);
    }
}
