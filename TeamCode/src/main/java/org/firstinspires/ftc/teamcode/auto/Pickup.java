package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FieldPoses.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

/**
 * The four places auto can pick up POLLEN. Each is a self-contained piece: where the robot must arrive
 * (entry), what it does there, and where it ends (exit). {@link AutoBlocks#plan} joins any order of them with the
 * travel legs in {@link Leg}, so a new auto is just a new order.
 */
public enum Pickup {
    /** Alliance FLOWER on the red wall: dropdown pickup; the next leg backs straight out. */
    AF("alliance FLOWER", ALLIANCE_FLOWER_LINEUP, 180, 180, ALLIANCE_FLOWER_LEAVE, 0, 0, HiveSide.FULL_LOAD, area(4, 30, 30, 62)) {
        @Override public Command take(AutoBlocks b) {
            return b.flowerIntake(Leg.ALLIANCE_FLOWER_INTAKE);
        }
    },
    /** Far FLOWER (scoring side) on the far wall: dropdown pickup; the next leg backs straight out. */
    SF("far FLOWER", SCORING_FLOWER_LINEUP, 90, 90, SCORING_FLOWER_GRAB, 270, 0, HiveSide.FULL_LOAD, area(30, 110, 64, 140)) {
        @Override public Command take(AutoBlocks b) {
            return b.flowerIntake(Leg.SCORING_FLOWER_INTAKE);
        }
    },
    /**
     * Drive down the middle (x = 58.75) with the intake on, grabbing any loose POLLEN in the path (a tipped HIVE
     * spills under itself), and keep going into the next leg. Planned as 0 POLLEN for the tip count, since nobody
     * knows how many it finds.
     */
    MID("middle", MIDDLE_TOP, -90, -90, MIDDLE_END, -90, AutoBlocks.FLOOR_INTAKE_SPEED, 0, null) {
        @Override public Command take(AutoBlocks b) {
            return b.looseIntake(MIDDLE_LANE, Leg.MIDDLE_DOWN);
        }
    },
    /**
     * The GARDEN in the audience-side corner: floor pickup head on, facing the audience wall, the 4 POLLEN across the
     * intake; it arrives driving down beside the red wall and the next leg backs straight out (+y).
     */
    GDN("GARDEN", GARDEN_LINEUP, 270, 270, GARDEN_GRAB, 90, 0, HiveSide.FULL_LOAD, area(4, 4, 42, 30)) {
        @Override public Command take(AutoBlocks b) {
            return b.floorIntake(Leg.GARDEN_INTAKE);
        }
    };

    public final String label;
    /** Where the robot arrives before picking up, and where it ends after. Red side. */
    public final Pose entry, exit;
    /** Heading (red-side degrees) the pickup starts with: travel legs turn the robot to it ({@link Heading#aim}). */
    public final double entryDeg;
    /**
     * Direction of travel (red-side degrees) arriving at {@code entry} (NaN = any) and leaving {@code exit} (backing
     * out of a FLOWER or the GARDEN, carrying on down the middle). Travel legs are shaped to match ({@link Router}),
     * so the robot doesn't stop to change direction.
     */
    public final double approachDeg, exitDeg;
    /** In/s the robot is still going when it leaves {@code exit} (the middle run doesn't stop). */
    public final double exitSpeed;
    /** POLLEN this pickup is planned to bring back, for the HIVE tip count ({@link HiveSide}). */
    public final int load;
    /**
     * Floor in front of this spot (red side: x0, y0, x1, y1) where the POLLEN camera may go back for a ball the
     * pickup knocked off ({@link AutoBlocks#cameraCleanup}); null = none. Keep these clear of the HIVE frame.
     */
    public final double[] cameraArea;

    /** The middle lane, under our side of the HIVE frame: what the camera checks before the middle run. */
    static final double[] MIDDLE_LANE = {50, 8, 70, 124};

    Pickup(String label, Pose entry, double entryDeg, double approachDeg, Pose exit, double exitDeg, double exitSpeed, int load,
           double[] cameraArea) {
        this.label = label;
        this.entry = entry;
        this.entryDeg = entryDeg;
        this.approachDeg = approachDeg;
        this.exit = exit;
        this.exitDeg = exitDeg;
        this.exitSpeed = exitSpeed;
        this.load = load;
        this.cameraArea = cameraArea;
    }

    private static double[] area(double x0, double y0, double x1, double y1) {
        return new double[] {x0, y0, x1, y1};
    }

    /** The pickup itself: drive in with the intake (and dropdown) going. */
    public abstract Command take(AutoBlocks b);
}
