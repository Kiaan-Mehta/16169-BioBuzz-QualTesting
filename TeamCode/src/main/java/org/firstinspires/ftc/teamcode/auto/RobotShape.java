package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * The robot's size and the dropdown's reach, measured from the CAD (Biobuzz_Qual_Bot_1.step, 2026-12-08). All in
 * inches from the center of the four wheels, which is the point Pedro's pose is for. The CAD isn't exactly the
 * real robot: tape-measure FRONT, BACK, LEFT and the dropdown's reach once and correct them here.
 *
 * The dropdown is two L-shaped bars on Axon Minis (pivot 7.06 in. ahead of center, 5.81 in. up) joined by a
 * 9.3 in. wide wedge. Down, the wedge lies 0.43-0.79 in. above the TILES (just over a FLOWER's 0.4 in. lower ring)
 * from 10.24 to 12.23 in. ahead. Going up or down it turns 144 deg (0.405 of the servo's 355 deg) over the top, and
 * on the way it swings out to 14.42 in. ahead, about 6 in. above the TILES. So it can only be lowered or raised
 * with that much room in front, which a FLOWER (or the wall it hangs on) doesn't leave when the robot is at it.
 */
public final class RobotShape {
    private RobotShape() {}

    /** Bumper-to-bumper footprint around the center (the intake's front plates, 3-4 in. up, are the FRONT). */
    public static final double FRONT = 9.48, BACK = 6.96, LEFT = 6.79, RIGHT = 6.90;
    /** The farthest any corner of the footprint is from the center: what a turn in place sweeps. */
    public static final double CORNER_RADIUS = 11.61;

    /** Dropdown bars are this far either side of the center line. */
    public static final double DROPDOWN_HALF_WIDTH = 4.93;
    /** Dropdown down: the wedge's front edge, this far ahead. */
    public static final double DROPDOWN_DOWN_REACH = 12.23;
    /** Farthest ahead the dropdown gets while it moves between down and up. */
    public static final double DROPDOWN_SWING_REACH = 14.42;

    /** How far ahead the dropdown reaches every 8 deg from down (0) to stowed (144), from the CAD. */
    private static final double[] SWING = {12.23, 12.91, 13.48, 13.92, 14.23, 14.39, 14.42, 14.30, 14.04, 13.64,
            13.12, 12.55, 12.08, 11.51, 10.86, 10.13, 9.34, 8.51, 7.75};
    public static final double DROPDOWN_TRAVEL_DEG = 144;

    /** How far ahead the dropdown reaches {@code fromDownDeg} up from down (0 = down, 144 = stowed). */
    public static double dropdownReach(double fromDownDeg) {
        double i = Math.max(0, Math.min(SWING.length - 1, fromDownDeg / 8));
        int k = (int) Math.min(SWING.length - 2, Math.floor(i));
        return SWING[k] + (SWING[k + 1] - SWING[k]) * (i - k);
    }

    /** Distance (in.) from a field point to the nearest perimeter wall. */
    public static double wallGap(double x, double y) {
        return Math.min(Math.min(x, 144 - x), Math.min(y, 144 - y));
    }

    /** How close to a wall (in.) the dropdown would come if it went up or down with the robot at {@code pose}. */
    public static double swingWallGap(Pose pose) {
        return pointsWallGap(pose, DROPDOWN_SWING_REACH, DROPDOWN_HALF_WIDTH);
    }

    /** Closest wall gap of the two points {@code ahead} in. in front of the robot, {@code half} in. either side. */
    public static double pointsWallGap(Pose pose, double ahead, double half) {
        double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
        double best = Double.POSITIVE_INFINITY;
        for (int side = -1; side <= 1; side += 2) {
            double x = pose.x() + ahead * c - side * half * s, y = pose.y() + ahead * s + side * half * c;
            best = Math.min(best, wallGap(x, y));
        }
        return best;
    }

    // ------------------------------------------------------------------ FLOWERS

    /**
     * A FLOWER's zone reaches this far (in.) out from its wall: the dropdown's swing plus 5 in. of room, 19.4 in. A
     * robot in it after a pickup backs straight out before it turns in place or starts a volley leg
     * (AutoBlocks.leaveFlower), and the dropdown only goes up or down where its swing clears the wall by 5 in.
     * (AutoBlocks.dropdownCanSwing), which is about this far out. Both FLOWER line-up points are outside it.
     */
    public static double FLOWER_ZONE_IN = DROPDOWN_SWING_REACH + 5;
    /** The zone covers this far (in.) along the wall either side of the FLOWER's center. */
    public static double FLOWER_ZONE_HALF_WIDTH = 12;

    /**
     * A FLOWER's footprint for keeping clear of it: this deep from its wall and this wide either side of its center.
     * From FIRST's field CAD (am-5855 FLOWER assembly): its rings and pipes reach 5.04 in. out from the wall face and
     * 3.34 in. either side of its center (the pipes; the rings 2.94); only the 0.35 in. lower ring and the retrieval
     * opening's back (1.43 in.) sit below 3.9 in. Half width keeps a little room over the CAD's 3.34.
     */
    public static double FLOWER_DEPTH = 5.04, FLOWER_HALF_WIDTH = 3.5;

    /** Distance (in.) from a field point to the nearest FLOWER's footprint (0 inside it). */
    public static double flowerGap(double x, double y) {
        double best = Double.POSITIVE_INFINITY;
        for (double[] f : FLOWERS) best = Math.min(best, gapTo(f, x, y));
        return best;
    }

    /** Our FLOWERS and the other alliance's, field coordinates: {x, y, heading that faces the wall (rad)}. */
    private static final double[][] FLOWERS = flowers();

    private static double[][] flowers() {
        Pose af = FieldPoses.ALLIANCE_FLOWER_GRAB, sf = FieldPoses.SCORING_FLOWER_GRAB;
        // red: alliance FLOWER on the red wall (x = 0), facing 180; far FLOWER on the far wall (y = 144), facing 90.
        // blue is the same turned 180 deg about the field center.
        return new double[][] {
                {0, af.y(), Math.PI}, {sf.x(), 144, Math.PI / 2},
                {144, 144 - af.y(), 0}, {144 - sf.x(), 0, -Math.PI / 2}};
    }

    /** How far (in.) the robot's outline reaches from its center along +x ({@code dir} 1) or -x (-1) at this heading. */
    public static double reachAlongX(double heading, double dir) {
        double c = Math.cos(heading), s = Math.sin(heading), most = Double.NEGATIVE_INFINITY;
        for (double fa : new double[] {FRONT, -BACK})
            for (double la : new double[] {LEFT, -RIGHT}) most = Math.max(most, dir * (fa * c - la * s));
        return most;
    }

    /** How far (in.) the down dropdown's outer tips are from the robot's center: what it sweeps turning. */
    public static final double DROPDOWN_DOWN_SWEEP = Math.hypot(DROPDOWN_DOWN_REACH, DROPDOWN_HALF_WIDTH);

    /**
     * With its center this close (in.) to a FLOWER's footprint the robot keeps square to the FLOWER's wall: turned,
     * a corner (11.6 in. out) or the down dropdown (13.2 in.) would sweep into it. Half an inch over the longer one.
     */
    public static double FLOWER_HOLD_IN = Math.max(CORNER_RADIUS, DROPDOWN_DOWN_SWEEP) + 0.5;
    /** Past FLOWER_HOLD_IN, a leg's heading blends from square to the wall back to its own over this far (in.). */
    public static double FLOWER_BLEND_IN = 1.5;

    /**
     * How much a leg's heading at this field point must keep square to a FLOWER's wall: 1 within FLOWER_HOLD_IN of
     * the FLOWER, easing to 0 over the next FLOWER_BLEND_IN; with the heading that faces that wall. Null if no FLOWER
     * is that close. Legs that only pass a FLOWER keep farther off than this (Router.FLOWER_CLEAR), so they turn
     * freely.
     */
    public static double[] flowerHold(double x, double y) {
        double best = Double.POSITIVE_INFINITY, facing = 0;
        for (double[] f : FLOWERS) {
            double g = gapTo(f, x, y);
            if (g < best) { best = g; facing = f[2]; }
        }
        if (best >= FLOWER_HOLD_IN + FLOWER_BLEND_IN) return null;
        return new double[] {Math.min(1, (FLOWER_HOLD_IN + FLOWER_BLEND_IN - best) / FLOWER_BLEND_IN), facing};
    }

    /** Distance (in.) from a field point to one FLOWER's footprint. */
    private static double gapTo(double[] f, double x, double y) {
        boolean onSideWall = f[0] == 0 || f[0] == 144; // red / blue wall: the FLOWER's position runs along y
        double x0 = onSideWall ? (f[0] == 0 ? 0 : 144 - FLOWER_DEPTH) : f[0] - FLOWER_HALF_WIDTH;
        double x1 = onSideWall ? (f[0] == 0 ? FLOWER_DEPTH : 144) : f[0] + FLOWER_HALF_WIDTH;
        double y0 = onSideWall ? f[1] - FLOWER_HALF_WIDTH : (f[1] == 0 ? 0 : 144 - FLOWER_DEPTH);
        double y1 = onSideWall ? f[1] + FLOWER_HALF_WIDTH : (f[1] == 0 ? FLOWER_DEPTH : 144);
        return Math.hypot(Math.max(0, Math.max(x0 - x, x - x1)), Math.max(0, Math.max(y0 - y, y - y1)));
    }

    /** True if the robot's center is in a FLOWER's zone (no turning in place, no moving the dropdown). */
    public static boolean inFlowerZone(Pose pose) {
        return outOfFlowerZone(pose) != null;
    }

    /**
     * Back out at least this far (center to the FLOWER's wall, in.) before anything turns: the dropdown's swing plus
     * 10 in. (AutoBlocks.DROPDOWN_STOW_CLEAR) plus 1, so it can come up there with room. The zone's edge (20.7 in.)
     * left it 6 in.: a hair short by odometry and it stayed down for the next turn, which snapped it (2026-12-14).
     */
    public static double LEAVE_FLOWER_IN = DROPDOWN_SWING_REACH + 11;

    /** Where to back out to, straight away from the FLOWER's wall, to leave its zone (null if not in one). */
    public static Pose outOfFlowerZone(Pose pose) {
        for (double[] f : FLOWERS) {
            boolean onSideWall = f[0] == 0 || f[0] == 144;
            double along = onSideWall ? Math.abs(pose.y() - f[1]) : Math.abs(pose.x() - f[0]);
            double out = onSideWall ? Math.abs(pose.x() - f[0]) : Math.abs(pose.y() - f[1]);
            if (along > FLOWER_ZONE_HALF_WIDTH || out >= FLOWER_ZONE_IN) continue;
            // the zone's edge, or farther if a bigger FLOWER puts that edge inside the heading hold
            double edge = Math.max(Math.max(FLOWER_ZONE_IN, FLOWER_DEPTH + FLOWER_HOLD_IN + FLOWER_BLEND_IN) + 0.5, LEAVE_FLOWER_IN);
            if (onSideWall) return new Pose(f[0] == 0 ? edge : 144 - edge, pose.y(), pose.heading());
            return new Pose(pose.x(), f[1] == 0 ? edge : 144 - edge, pose.heading());
        }
        return null;
    }
}
