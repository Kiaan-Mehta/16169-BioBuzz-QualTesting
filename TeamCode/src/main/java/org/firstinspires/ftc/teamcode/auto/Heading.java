package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

/** What the robot's heading does along a leg. Angles are RED-side degrees. */
public final class Heading {
    public enum Type { CONSTANT, LINEAR, TANGENT, REVERSE_TANGENT, FACING, FACE_HIVE, SQUARE_THEN, AIM }

    public final Type type;
    private final double startRad, endRad;
    private final Pose target;
    /** FACE_HIVE: path completion (0-1) until which the front points at the HIVE. */
    private final double until;

    private Heading(Type type, double startRad, double endRad, Pose target) {
        this(type, startRad, endRad, target, 1);
    }

    private Heading(Type type, double startRad, double endRad, Pose target, double until) {
        this.type = type;
        this.startRad = startRad;
        this.endRad = endRad;
        this.target = target;
        this.until = until;
    }

    public static Heading constant(double deg) {
        return new Heading(Type.CONSTANT, Math.toRadians(deg), Math.toRadians(deg), null);
    }

    /** Turns from start to end the short way round. */
    public static Heading linear(double startDeg, double endDeg) {
        return new Heading(Type.LINEAR, Math.toRadians(startDeg), Math.toRadians(endDeg), null);
    }

    /** Front of the robot points where it's going. */
    public static Heading tangent() {
        return new Heading(Type.TANGENT, 0, 0, null);
    }

    /** Back of the robot points where it's going. */
    public static Heading reverseTangent() {
        return new Heading(Type.REVERSE_TANGENT, 0, 0, null);
    }

    /** Front stays pointed at a spot while driving. Red-side pose. */
    public static Heading facing(Pose redTarget) {
        return new Heading(Type.FACING, 0, 0, redTarget);
    }

    /**
     * For legs that carry a volley: the front (and so the middle of the turret's MIN/MAX_ANGLE_DEG travel) points at our HIVE
     * until {@code until} of the leg is driven, then turns smoothly to {@code endDeg}, the heading the next pickup
     * starts with. {@code until} = 1 faces the HIVE all the way.
     */
    public static Heading faceHive(double endDeg, double until) {
        return new Heading(Type.FACE_HIVE, 0, Math.toRadians(endDeg), FieldPoses.HIVE_AIM, until);
    }

    /**
     * Like {@link #faceHive(double, double)}, but holds a square heading ({@code squareDeg}, a multiple of 90 picked
     * so the turret still reaches the HIVE) instead of pointing straight at it, which keeps the robot's corners off a
     * nearby wall; then turns to {@code endDeg} after {@code until} of the leg.
     */
    public static Heading squareThen(double squareDeg, double endDeg, double until) {
        return new Heading(Type.SQUARE_THEN, Math.toRadians(squareDeg), Math.toRadians(endDeg), null, until);
    }

    /**
     * For travel legs (what top teams do): while a volley is still to come, the heading closest to {@code endDeg}
     * that keeps the up CELL inside the turret's reach; once it's fired, turn to {@code endDeg}, the heading the next
     * pickup starts with, so the robot arrives lined up. Near a wall the heading stays close to square, so the
     * robot's corners don't hit it. {@link Aim} says which phase the leg is in.
     */
    public static Heading aim(double endDeg) {
        return new Heading(Type.AIM, 0, Math.toRadians(endDeg), null);
    }

    /** Faces the HIVE for the whole leg (e.g. driving to PARK while shooting). */
    public static Heading faceHive() {
        return new Heading(Type.FACE_HIVE, 0, 0, FieldPoses.HIVE_AIM, 1);
    }

    /** Applies this heading to a Pedro path, converted for the alliance. */
    public Path applyTo(Path path, Alliance alliance) {
        switch (type) {
            case CONSTANT:        return path.constant(rotate(alliance, startRad));
            case LINEAR:          return path.linear(rotate(alliance, startRad), rotate(alliance, endRad));
            case REVERSE_TANGENT: return path.reverseTangent();
            case FACING:          return path.facingPoint(alliance.fromRed(target));
            case FACE_HIVE:       return path.heading(faceHive(alliance.fromRed(target).toVector2D(),
                                          rotate(alliance, endRad), until));
            case SQUARE_THEN:     return path.heading(holdThen(rotate(alliance, startRad), rotate(alliance, endRad), until));
            case AIM:             return path.heading(aimInterpolator(rotate(alliance, endRad)));
            case TANGENT:
            default:              return path.tangent();
        }
    }

    /** Pedro 3.0.2 geometric interpolator: face {@code hive}, then blend toward {@code end} after {@code until}. */
    private static Interpolator faceHive(Vector2D hive, double end, double until) {
        return Interpolator.geometric((curve, t) -> {
            Vector2D at = curve.get(t);
            double face = hive.minus(at).theta();
            double done = curve.pathCompletion(t);
            if (until >= 1 || done <= until) return flowerSafe(at, face);
            double s = (done - until) / (1 - until);
            return flowerSafe(at, face + Angle.normalizeSigned(end - face) * s);
        });
    }

    /** See {@link #aim(double)}. {@code end} is a field heading. */
    private static Interpolator aimInterpolator(double end) {
        return Interpolator.geometric((curve, t) -> {
            Vector2D at = curve.get(t);
            double h;
            if (Aim.aiming) {
                // As near the end heading as the turret allows, keeping the corners off any wall close by; if the wall
                // rule would take the CELL out of reach, face the CELL as squarely as the wall allows instead.
                double cell = Math.atan2(Aim.cellY - at.y(), Aim.cellX - at.x());
                double reach = Math.toRadians(Aim.reachDeg());
                double d = Angle.normalizeSigned(end - cell);
                h = wallSafe(at.x(), at.y(), cell + Math.max(-reach, Math.min(reach, d)));
                if (Math.abs(Angle.normalizeSigned(cell - h)) > Math.toRadians(Math.min(TurretConstants.MAX_ANGLE_DEG,
                        -TurretConstants.MIN_ANGLE_DEG) - HiveSide.TURRET_MARGIN_DEG - 10))
                    h = wallSafe(at.x(), at.y(), cell);
                return flowerSafe(at, h);
            } else {
                double from = Double.isNaN(Aim.releasedHeading) ? end : Aim.releasedHeading;
                double left = Math.max(1e-6, (1 - Aim.releasedAt) * Aim.ALIGN_BY);
                double s = Math.max(0, Math.min(1, (curve.pathCompletion(t) - Aim.releasedAt) / left));
                s = s * s * (3 - 2 * s); // ease in and out
                // arriving to shoot standing: end facing the up CELL, not the pickup (Aim.startLegFacingCell)
                // (one fixed heading: aiming at the CELL from each point swings the robot round when it passes close)
                double to = Aim.faceCellAtEnd && !Double.isNaN(Aim.endHeading) ? Aim.endHeading : end;
                // dropdown still coming up after a FLOWER: no turn yet (Aim.waitDropdown)
                h = Aim.waitDropdown ? from : from + Angle.normalizeSigned(to - from) * s;
            }
            return flowerSafe(at, wallSafe(at.x(), at.y(), h));
        });
    }

    /**
     * Near a FLOWER the robot keeps square to its wall (RobotShape.flowerHold): a corner, or the dropdown, swung round
     * there would hit the FLOWER. Out of a FLOWER the robot backs straight away and only then turns to {@code h}.
     */
    static double flowerSafe(Vector2D at, double h) {
        h = middleSafe(at, h);
        double[] hold = RobotShape.flowerHold(at.x(), at.y());
        if (hold == null) return Angle.normalize(h);
        return Angle.normalize(h + Angle.normalizeSigned(hold[1] - h) * hold[0]);
    }

    /** The middle of the field (x 72 in.): our side is the half the robot is on. */
    public static final double MIDDLE_X = 72;
    /** Room (in.) kept between the robot and the middle, for the robot running wide of its path. */
    public static double MIDDLE_MARGIN_IN = 5;
    /** The same for a robot turning where it stands (it may still be rolling, and a turn shifts it a little). */
    public static double MIDDLE_TURN_MARGIN_IN = 3;

    /**
     * G402: in AUTO the other side belongs to the other alliance (contact with their robot or POLLEN there is a MAJOR
     * FOUL). Near the middle, turn {@code h} as little as needed for no part of the robot (RobotShape) to come within
     * MIDDLE_MARGIN_IN of it.
     */
    static double middleSafe(Vector2D at, double h) {
        h = middleSafeOnPath(at, h);
        // ...and from where the robot really is: it can run wide of the path by more than MIDDLE_MARGIN_IN (sim: off
        // the end of the middle lane at full speed it was 4.8 in. east of the path point, and the turn to the near
        // CELL put a corner 0.4 in. over). Off the path the robot turns as if in place (MIDDLE_TURN_MARGIN_IN). Only
        // when some heading fits there: nearer than that, the nearest-fit fallback could swing it right round.
        if (!Double.isNaN(robotX) && (robotX < MIDDLE_X) == (at.x() < MIDDLE_X)
                && Math.abs(MIDDLE_X - robotX) < Math.abs(MIDDLE_X - at.x())) {
            double toward = robotX < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - robotX) - MIDDLE_TURN_MARGIN_IN;
            double fit = fitMiddle(robotX, h, MIDDLE_TURN_MARGIN_IN);
            if (RobotShape.reachAlongX(fit, toward) <= room) h = fit;
        }
        return h;
    }

    private static double middleSafeOnPath(Vector2D at, double h) {
        double toward = at.x() < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - at.x()) - MIDDLE_MARGIN_IN;
        if (room >= RobotShape.CORNER_RADIUS) return h;
        if (!Double.isNaN(legStartHeading)) { // a big turn: the way round that keeps the front off the middle
            double d = Angle.normalizeSigned(h - legStartHeading);
            if (Math.abs(d) > Math.PI / 2) {
                double longWay = d > 0 ? d - 2 * Math.PI : d + 2 * Math.PI;
                double quarter = legStartHeading + Math.signum(longWay) * Math.PI / 2; // first a quarter turn that way
                // ...unless the robot has done the turn already (it faces h, within TURNED_DEG) and that quarter turn
                // would now swing it more than SWING_BACK_DEG back round: a leg that started far from its end heading
                // (after a standing volley, say) was sent back round at its end, over the middle (sim, AF > MID after
                // a TIP that didn't happen: 1.0 in. over).
                boolean turned = !Double.isNaN(robotHeading)
                        && Math.abs(Angle.normalizeSigned(h - robotHeading)) <= Math.toRadians(TURNED_DEG)
                        && Math.abs(Angle.normalizeSigned(quarter - robotHeading)) > Math.toRadians(SWING_BACK_DEG);
                if (!turned && routeReach(legStartHeading, longWay, toward) < routeReach(legStartHeading, d, toward))
                    h = quarter;
            }
        }
        return fitMiddle(at.x(), h, MIDDLE_MARGIN_IN);
    }

    /** {@code h} turned as little as needed for no part of a robot at {@code x} to come within {@code margin} of the middle. */
    public static double fitMiddle(double x, double h, double margin) {
        double toward = x < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - x) - margin;
        if (room >= RobotShape.CORNER_RADIUS || RobotShape.reachAlongX(h, toward) <= room) return h;
        double best = h, bestReach = Double.POSITIVE_INFINITY;
        for (int d = 1; d <= 180; d++)
            for (int sign = -1; sign <= 1; sign += 2) {
                double a = h + sign * Math.toRadians(d), r = RobotShape.reachAlongX(a, toward);
                if (r <= room) return Angle.normalize(a);
                if (r < bestReach) { bestReach = r; best = a; }
            }
        return Angle.normalize(best);
    }

    /**
     * Turning in place at {@code x} from {@code from} to {@code to}: a heading to turn to first, so the turn goes the
     * long way round when the short way would swing the robot over the middle; NaN if the short way is fine.
     */
    public static double middleTurnVia(double x, double from, double to) {
        double toward = x < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - x) - MIDDLE_TURN_MARGIN_IN;
        if (room >= RobotShape.CORNER_RADIUS) return Double.NaN;
        double d = Angle.normalizeSigned(to - from), longWay = d > 0 ? d - 2 * Math.PI : d + 2 * Math.PI;
        double shortReach = routeReach(from, d, toward);
        if (shortReach <= room || routeReach(from, longWay, toward) >= shortReach) return Double.NaN;
        return Angle.normalize(from + longWay / 2);
    }

    /** True if turning in place at {@code x} from {@code from} to {@code to}, one way round or the other, keeps {@code margin} off the middle. */
    public static boolean anyTurnClear(double x, double from, double to, double margin) {
        double toward = x < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - x) - margin;
        if (room >= RobotShape.CORNER_RADIUS) return true;
        double d = Angle.normalizeSigned(to - from), longWay = d > 0 ? d - 2 * Math.PI : d + 2 * Math.PI;
        return Math.min(routeReach(from, d, toward), routeReach(from, longWay, toward)) <= room;
    }

    /**
     * True if turning in place at {@code x} from {@code from} to {@code to}, the short way, keeps every part of the
     * robot at least {@code margin} (in.) off the middle.
     */
    public static boolean turnClearOfMiddle(double x, double from, double to, double margin) {
        double toward = x < MIDDLE_X ? 1 : -1, room = Math.abs(MIDDLE_X - x) - margin;
        return room >= RobotShape.CORNER_RADIUS || routeReach(from, Angle.normalizeSigned(to - from), toward) <= room;
    }

    /** The robot's heading when its current leg started (AutoCommands sets it): which way a big turn goes round. */
    public static double legStartHeading = Double.NaN;
    /** The robot's heading now (AutoBlocks.update sets it every loop); NaN = unknown. */
    public static double robotHeading = Double.NaN;
    /** The robot's x now (AutoBlocks.update sets it every loop), for middleSafe; NaN = unknown. */
    public static double robotX = Double.NaN;
    /**
     * middleSafe: within TURNED_DEG of the heading a leg wants near the middle the robot has done its turn, and isn't
     * sent round again by more than SWING_BACK_DEG. (A quarter turn back, 90 deg, still happens at the end of the legs
     * into the middle: the routines and their checks were made with it.)
     */
    public static double TURNED_DEG = 30, SWING_BACK_DEG = 135;

    /** The most the robot reaches along x ({@code toward}) turning from {@code from} by {@code turn} (rad). */
    private static double routeReach(double from, double turn, double toward) {
        double most = Double.NEGATIVE_INFINITY;
        for (int i = 0; i <= 12; i++) most = Math.max(most, RobotShape.reachAlongX(from + turn * i / 12, toward));
        return most;
    }

    /** Half the side of a square with the robot's corner reach (RobotShape.CORNER_RADIUS), for {@link #wallSafe}. */
    private static final double HALF = RobotShape.CORNER_RADIUS / Math.sqrt(2);

    /**
     * Within a robot's reach of a wall, turn {@code h} toward the nearest square heading as far as needed to keep
     * the corners off the wall: a square robot at angle a sticks out HALF * (|cos a| + |sin a|) from its center.
     */
    static double wallSafe(double x, double y, double h) {
        double gap = Math.min(Math.min(x, 144 - x), Math.min(y, 144 - y)) + 0.5;
        double k = gap / HALF;
        if (k >= Math.sqrt(2)) return h;
        double maxTilt = k <= 1 ? 0 : Math.asin(k / Math.sqrt(2)) - Math.PI / 4;
        double square = Math.round(h / (Math.PI / 2)) * (Math.PI / 2);
        double dev = Angle.normalizeSigned(h - square);
        return square + Math.max(-maxTilt, Math.min(maxTilt, dev));
    }

    /** Hold {@code hold} until {@code until} of the leg, then turn smoothly to {@code end}. */
    private static Interpolator holdThen(double hold, double end, double until) {
        return Interpolator.geometric((curve, t) -> {
            Vector2D at = curve.get(t);
            double done = curve.pathCompletion(t);
            if (until >= 1 || done <= until) return flowerSafe(at, hold);
            double s = (done - until) / (1 - until);
            return flowerSafe(at, hold + Angle.normalizeSigned(end - hold) * s);
        });
    }

    private static double rotate(Alliance alliance, double redHeading) {
        return alliance.fromRed(new Pose(0, 0, redHeading)).heading();
    }
}
