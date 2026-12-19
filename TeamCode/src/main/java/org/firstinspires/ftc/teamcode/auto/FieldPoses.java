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

    /**
     * PRELOAD_PARK's start (2026-12-19, the team: "we start on the side with the hive down"; the alliance partner starts
     * at START and TIPs the HIVE). RED: TILE column B on the far wall, back against the far wall, right side on the A/B
     * seam, facing the audience. START mirrored onto the far wall would be on the far FLOWER (B/C seam), so it is one
     * TILE toward the red wall from there (the team: "move each one more tile away from the flower"): 7.7 in. from the
     * FLOWER's ring. (Blue: column E on the audience wall, right side on the E/F seam, facing the far wall.) The far
     * wall is FIELD_IN from the audience wall.
     */
    public static final Pose FAR_START = pose(START_SEAM_X - 24 + RobotShape.RIGHT, FieldPoses.FIELD_IN - RobotShape.BACK, 270);

    /** {@link #placement} for {@link #FAR_START}. */
    public static String farPlacement(org.firstinspires.ftc.teamcode.Alliance alliance) {
        return alliance == org.firstinspires.ftc.teamcode.Alliance.RED
                ? "TILE column B on the far wall: back against the far wall, right side on the A/B seam, facing the audience (one TILE from the far FLOWER)"
                : "TILE column E on the audience wall: back against the audience wall, right side on the E/F seam, facing the far wall (one TILE from the FLOWER)";
    }

    // ---- red alliance FLOWER (red wall, y ~ 47): dropdown pickup, then back straight out (+x)
    public static final Pose ALLIANCE_FLOWER_LINEUP = pose(22.513, 46.830, 180);
    // 1 in. out from the drawn 13.004 (2026-12-15): it went a little too far in (the wedge ended 0.1-0.4 in. from the wall)
    public static final Pose ALLIANCE_FLOWER_GRAB = pose(14.004, 46.813, 180);
    // Where the legs out of the alliance FLOWER start: the drawn grab, so their curves stay as they were (the robot backs
    // out before any of them; the tip check's detour back to the FLOWER picks one up from where it stopped, sim-checked)
    public static final Pose ALLIANCE_FLOWER_LEAVE = pose(13.004, 46.813, 180);

    /**
     * The real field is smaller than Pedro's 144 in.: FIRST's field CAD has the TILES 141.2 in. across (manual: "about
     * 144"). The robot starts with its back against the audience wall, so its y is true from that wall and the far
     * wall is at y = FIELD_IN, not 144 (AutoBlocks.wedgeToWall uses this for the far FLOWER's stop). Blue the same,
     * turned around.
     */
    public static final double FIELD_IN = 141.2;
    /**
     * The far FLOWER is on the B/C TILE seam (FIRST's field CAD: its center 23.39 in. from the field's center line, a
     * TILE 23.53), the same seam the robot's left side starts on, so in the robot's own coordinates it is at
     * START_SEAM_X (+0.1), +0.3 more when the left side starts at the near edge of the seam's connectors. The team's
     * drawing had 46.6: the robot came in 1.7 in. to its left of the FLOWER, its right dropdown bar (4.93 in. out)
     * on the FLOWER's pipes (3.34 in. out), and missed it (2026-12-15).
     */
    public static final double SCORING_FLOWER_X = START_SEAM_X + 0.4;
    /**
     * Where the HIVE's center really is in the robot's own coordinates (they start from where it was placed): the
     * real field's center, FIELD_IN / 2 out from the start wall, and across, the real one plus how far the start's
     * seam really is from 48 (two TILEs of FIELD_IN / 6: 47.07 in.). (71.5, 70.6), not (72, 72). The tuned spot
     * (TUNED_SHOT) is measured from it. The turret aims at TurretConstants' CELL positions plus the camera's correction.
     */
    public static final double HIVE_CENTER_X = FIELD_IN / 2 + START_SEAM_X - 2 * FIELD_IN / 6, HIVE_CENTER_Y = FIELD_IN / 2;

    // ---- scoring-side FLOWER (far wall, on the B/C seam): dropdown pickup, then back straight out (-y)
    public static final Pose SCORING_FLOWER_LINEUP = pose(SCORING_FLOWER_X, 118.995, 90);
    public static final Pose SCORING_FLOWER_GRAB = pose(SCORING_FLOWER_X, 127.278, 90);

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
    // ---- end of auto (visualizer Path 12 ended at y 91.7; the old auto parked at (12, 108))
    /**
     * The tuned shot: straight ahead of the start, facing the far wall, where the turret pivot is exactly
     * TUNED_SHOT_DISTANCE_IN from the near CELL's lip (where it really is, HIVE_CENTER_X / Y), a row of the shot
     * table (FlywheelConstants.TABLE_DISTANCE_IN: 24, 36, 44, 60), so the shot is the table's own and not a blend of
     * two rows. 36 in.: (54.79, 17.5), 10.6 in. ahead of the start.
     * The preload volley goes from here (AutoBlocks.FIRST_SHOT_TUNED; from the wall, 58 in. off, it wasn't accurate,
     * 2026-12-15), and so does the last volley when it is for the near CELL and there's time (TUNED_LAST_SHOT), and a
     * missed TIP's second try. Until 2026-12-15 it was 6 in. ahead of the start (52 in., between two rows).
     */
    // 36 in. from the CELL's LIP, as the shot table is measured (the team, 2026-12-18). Until then this ran to a point
    // 9.8 in. inside the HIVE, so "36" / "40" / "42" were really 26.3 / 30.3 / 32.3 from the lip.
    public static final double TUNED_SHOT_DISTANCE_IN = 36;
    /** The near CELL's opening when it is up (TurretConstants: 12.75 in. toward our wall, RAISED_CELL_REACH toward the
     *  audience from the HIVE's center) and the turret pivot, 1.29 in. behind the wheel center (TurretConstants.TURRET_OFFSET_X). */
    private static final double NEAR_CELL_X = HIVE_CENTER_X - 12.75, NEAR_CELL_Y = HIVE_CENTER_Y
            - org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.RAISED_CELL_REACH;
    static final double PIVOT_BEHIND = 1.29;
    public static final Pose TUNED_SHOT = pose(START.x(), NEAR_CELL_Y + PIVOT_BEHIND
            - Math.sqrt(TUNED_SHOT_DISTANCE_IN * TUNED_SHOT_DISTANCE_IN - Math.pow(NEAR_CELL_X - START.x(), 2)), 90);
    /**
     * The same spot for the far CELL, on the other side of the HIVE (2026-12-17, the team: "shoot from the same position
     * you shoot the first ones from, just on the other side"): TUNED_SHOT turned over the HIVE's middle line (y =
     * HIVE_CENTER_Y), facing the audience, so the turret pivot is TUNED_SHOT_DISTANCE_IN from the far CELL's opening
     * (12.75 in. toward our wall, RAISED_CELL_REACH toward the far wall) and the shot is the same table row:
     * (54.79, 123.7). The modular autos shoot every far-CELL load from here (AutoBlocks.FAR_TUNED_SHOTS); the
     * non-modular HogRider doesn't use it. Its footprint is 8 in. short of the middle line (G402), 13 in. from the far
     * FLOWER and from the HIVE frame.
     */
    public static final Pose FAR_TUNED_SHOT = pose(TUNED_SHOT.x(), 2 * HIVE_CENTER_Y - TUNED_SHOT.y(), 270);

    /**
     * PARK: ~7 in. into the LOADING ZONE (its deepest corner, facing the HIVE as legs to PARK arrive; ~8.5 in. on
     * the real, smaller field), and 3.8 in. off the red wall. Until 2026-12-15 it was the drawing's y 91.7, where only
     * ~2 in. of a corner reached in (sim), and a robot short on time stopped a couple of centimeters out of it
     * (2026-12-15). drawn x = 12.127: 1.4 in. more room from the wall.
     */
    public static final Pose PARK = pose(13.5, 105, 113.5);

    /** Middle of our HIVE (TurretConstants: 12.75 in. toward our wall from field center). Legs that carry a volley
     *  point the robot's front here so the turret (TurretConstants.MIN/MAX_ANGLE_DEG) can reach the up CELL. */
    public static final Pose HIVE_AIM = p(59.25, 72);

    /**
     * TeleOp pose reset (driver 2, TeleOpControls.RESET_POSE): park the robot's wheel center on this spot, facing
     * this heading (red 0 = toward the blue wall, blue 180 = toward the red wall), and press: the odometry pose
     * (x, y and heading) jumps here. Odometry drift throws off the distance, and so the hood angle and flywheel
     * speed, which the turret trim can't fix. Measured on the field (2026-12-17), one per alliance: blue's is its own
     * measurement, NOT Alliance.fromRed of red's (that rotates about (72, 72) on a 144 in. field and would be ~2.5
     * in. off on the real 141.2 in. one).
     */
    public static final Pose RESET_SPOT_RED = pose(9.302061195904164, 125.64699152337714, 0);
    public static final Pose RESET_SPOT_BLUE = pose(132.38669460007728, 15.307712277820714, 180);
}
