package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * Every important spot for auto, RED side, Pedro coordinates (inches, 0-144, heading 0 = facing the blue wall).
 * Blue comes from {@link org.firstinspires.ftc.teamcode.Alliance#fromRed}.
 *
 * Pickup spots are from HogRiderrrrrr.pp.json (Pedro visualizer, 2026-12-07), with small changes noted beside them.
 * After moving one, rerun tools/autosim/run.sh: it re-plans every travel leg and re-times every routine.
 */
public final class FieldPoses {
    private FieldPoses() {}

    public static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** A path point whose heading doesn't matter (the leg's {@link Heading} decides). */
    public static Pose p(double x, double y) {
        return new Pose(x, y, 0);
    }

    /** Bezier control point. */
    public static Pose ctrl(double x, double y) {
        return new Pose(x, y, 0);
    }

    /**
     * The seam between TILE columns B and C, 48 in. from the red wall (TILES are 24 in. nominal, manual 9.2). Was the
     * A/B seam (24 in.) until 2026-12-12: one TILE closer to the HIVE shoots the preload from closer.
     */
    public static final double START_SEAM_X = 48;
    /**
     * Start, red: in TILE column C on the audience wall. Back bumper against the audience wall, left side on the
     * B/C TILE seam, facing the far wall. (Blue is the same turned around: column D on the far wall, left side on
     * the D/E seam, facing the audience.) Two hard references, so it's the same spot every match. The center of the
     * wheels sits RobotShape.LEFT from the seam and RobotShape.BACK from the wall: (54.79, 6.96) from the CAD (the
     * visualizer file's start, (30.684, 6.983), was one TILE over).
     */
    public static final Pose START = pose(START_SEAM_X + RobotShape.LEFT, RobotShape.BACK, 90);

    /** Where to put the robot, in words, for the init screen and the menu page. */
    public static String placement(org.firstinspires.ftc.teamcode.Alliance alliance) {
        return alliance == org.firstinspires.ftc.teamcode.Alliance.RED
                ? "TILE column C on the audience wall: back against the audience wall, left side on the B/C seam, facing the far wall"
                : "TILE column D on the far wall: back against the far wall, left side on the D/E seam, facing the audience";
    }

    // ---- red alliance FLOWER (red wall, y ~ 47): dropdown pickup, then back straight out (+x)
    public static final Pose ALLIANCE_FLOWER_LINEUP = pose(22.513, 46.830, 180);
    // 1 in. out from the drawn 13.004 (2026-12-15): it went a little too far in (the wedge ended 0.1-0.4 in. from the wall)
    public static final Pose ALLIANCE_FLOWER_GRAB = pose(14.004, 46.813, 180);
    // Where the legs out of the alliance FLOWER start: the drawn grab, so their curves stay as they were (the robot backs
    // out before any of them; the tip check's detour back to the FLOWER picks one up from where it stopped, sim-checked)
    public static final Pose ALLIANCE_FLOWER_LEAVE = pose(13.004, 46.813, 180);

    // ---- scoring-side FLOWER (far wall, x ~ 47): dropdown pickup, then back straight out (-y)
    public static final Pose SCORING_FLOWER_LINEUP = pose(46.541, 118.995, 90);
    public static final Pose SCORING_FLOWER_GRAB = pose(46.662, 127.278, 90);

    // ---- sweep down x = 58.75, under our side of the HIVE frame: floor pickup of loose POLLEN. Only where loose
    //      POLLEN can be (a tip spills it under the HIVE, y 50-91), plus 20 in. each way; the drawing went wall to
    //      wall (118.75 to 10.75). The robot leaves the bottom still moving, straight into the next leg.
    public static final Pose MIDDLE_TOP = pose(58.75, 112, -90);
    public static final Pose MIDDLE_END = pose(58.75, 32, -90);

    // ---- audience-side corner: the GARDEN's 4 POLLEN lie in a row along the audience wall from the red wall's corner
    //      (centers 1.3-10 in. from the red wall, 1.3 in. off the audience wall; FIRST's field CAD). The robot takes
    //      them head on (team's call, 2026-12-12): it comes down beside the red wall facing the audience wall, so all
    //      4 are across the front of the intake at once, then backs straight out (+y). x = 7.5 runs the robot's right
    //      side 0.6 in. off the red wall (RobotShape.RIGHT); the grab stops the front plates 0.5 in. off the audience
    //      wall. (The drawing took them from the side: along the audience wall facing the red wall, from (23.2, 7.4).)
    public static final Pose GARDEN_LINEUP = pose(11.0, 24.0, 270); // 3.5 in. off the grab line: legs arriving fast hit the red wall from x 7.5
    public static final Pose GARDEN_GRAB = pose(7.5, 10.0, 270);

    /**
     * Our LOADING ZONE, red side: PARK scores with any part of the robot in it at the end of AUTO (manual 9.3 / 10.5:
     * about 23 in. wide and 11 in. deep, against the red wall next to our ALLIANCE AREA; the y range is from the drawing).
     */
    public static final double LOADING_ZONE_DEPTH = 11, LOADING_ZONE_Y0 = 96, LOADING_ZONE_Y1 = 120;
    // ---- end of auto                                                         visualizer Path 12
    //      Only ~4 in of the robot reaches the red LOADING ZONE (y 96-120) here; the old auto parked at (12, 108).
    /**
     * The tuned shot: in front of our HIVE on the start's line (START's x), where the shot table was tuned, 6 in. off
     * the audience wall so the robot can turn there (CORNER_RADIUS 11.6 in.). Where the last volley goes from when it
     * is for the near CELL and there's time (AutoBlocks.TUNED_LAST_SHOT), instead of from the edge of the field.
     */
    public static final Pose TUNED_SHOT = pose(START.x(), START.y() + 6, 90);

    public static final Pose PARK = pose(13.5, 91.715, 113.5); // drawn x = 12.127: 1.4 in. more room from the wall

    /** Middle of our HIVE (TurretConstants: 12.75 in. toward our wall from field center). Legs that carry a volley
     *  point the robot's front here so the turret (TurretConstants.MIN/MAX_ANGLE_DEG) can reach the up CELL. */
    public static final Pose HIVE_AIM = p(59.25, 72);
}
