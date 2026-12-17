package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker.Cell;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

/**
 * Keeps every auto shot going into the raised CELL of our HIVE (manual 10.5.1: launching into the upward-facing CELL
 * is the only way to TIP it, and launching at the downward-facing one can stop the TIP).
 *
 * Our HIVE is a seesaw with a CELL at each end. We start on the side whose CELL is up (the "near" CELL: AUDIENCE for
 * red, SCORING for blue), and it already holds 3 NECTAR, so the preload tips it and the far CELL comes up. A CELL can
 * only be reached from the half of the field it faces, so the next volley has to wait until the robot is across the
 * middle. Never from under the HIVE frame. And the turret only swings MIN/MAX_ANGLE_DEG (+/-132) around the robot's
 * front, so the robot has to roughly face the HIVE: legs that carry a volley use {@link Heading#faceHive}, and a
 * standing shot turns the robot first ({@link AutoBlocks#faceHive}).
 *
 * Which CELL is up comes from {@link HiveTracker}, whose camera sees tips. This class also counts what auto puts into
 * the raised CELL and tells the tracker about a tip as soon as a volley should have caused one, so the turret turns
 * to the new CELL without waiting for the camera. The camera still wins: if it sees a tip we didn't expect (our
 * partner shooting), counting restarts from the CELL it reports; if it sees that a tip we expected didn't happen
 * (misses), the old CELL is up again, one more volley should tip it, and {@link #tipFailed} tells auto to shoot that
 * CELL again ({@link AutoBlocks#plan}).
 */
public class HiveSide {
    /** POLLEN on board at the start, and in a full pickup (FLOWER or GARDEN). Manual: 4 each. */
    public static final int PRELOAD = 4, FULL_LOAD = 4;
    /**
     * POLLEN in the raised CELL that tip the HIVE: 8, counting the 3 staged NECTAR as 4 POLLEN. Measured on the team's
     * HIVE (2026-12-08): 8 POLLEN tip an empty CELL, 3 NECTAR + 4 POLLEN tip the starting one (and 3 + 3 doesn't). So
     * the preload tips it, then two full loads per tip, and a short load doesn't. If yours differs, change these and
     * rerun tools/autosim/run.sh.
     */
    public static int TIP_AT = 8;
    /** What the 3 NECTAR staged in the raised CELL at the start count for, in POLLEN (3 NECTAR + 4 POLLEN tip it). */
    public static int START_COUNT = 4;
    /** Red-side y (in.) splitting the field into the half each CELL faces: near CELL below it, far CELL above it. */
    public static double MIDLINE_Y = 72;
    /**
     * Only shoot from at least this far (in.) on the up CELL's side of MIDLINE_Y: right at the middle the POLLEN would
     * have to come back toward the robot to go in. KilowattSim's rule is 4 in.; a robot shooting from 68-72 in. there
     * missed (2026-12-08). On the real field check where a shot stops going in.
     */
    public static double SIDE_MARGIN_IN = 4;
    /**
     * Only shoot from in front of the up CELL's opening, on the side it faces: at least this far (in.) out from it
     * (TurretConstants RAISED_CELL_REACH: the opening is only 8.8 in. past the HIVE's middle, so the old 4 in. past the
     * middle had the robot between the middle and the opening, the POLLEN having to come back into it: impossible,
     * 2026-12-13), and no more than SHOOT_MAX_SIDE_DEG off to the side of straight in front, where the CELL's side
     * would be in the way. Also never closer than the shot table's shortest distance. EST: check on the field.
     */
    public static double SHOOT_MIN_FRONT_IN = 20;
    public static double SHOOT_MAX_SIDE_DEG = 55;
    /** No shooting from under the HIVE frame (49.5 x 39 in. at field center) plus about an inch. */
    public static double FRAME_HALF_X = 25.7, FRAME_HALF_Y = 20.5;
    /** Stay this far inside the turret's travel limits, so it isn't aiming at a hard stop. */
    public static double TURRET_MARGIN_DEG = 5;

    private final HiveTracker tracker;
    private final Alliance alliance;
    private Cell known;
    private int count = START_COUNT;
    private int tips = 0;
    /** Expected tips the camera saw not happen: all of them, and those this class has dealt with ({@link #sync}). */
    private int failedTips = 0, failsSeen = 0;
    /** The up CELL is one our volleys should already have tipped (the camera saw it didn't); cleared by the next TIP. */
    private boolean failed = false;

    public HiveSide(HiveTracker tracker) {
        this.tracker = tracker;
        this.alliance = tracker.alliance();
        this.known = tracker.raisedCell();
    }

    /**
     * A fixed routine (HogRiderFixed) says which CELL is up and how much is in it, instead of the volleys' count: the
     * turret aims there at once, and a change of CELL counts as a TIP. The camera has no say (cameraSetsRaised off).
     */
    void script(Cell up, int inIt) {
        if (up != known) tips++;
        tracker.setRaisedCell(up);
        known = up;
        count = inIt;
        failsSeen = tracker.failedTips();
        failed = false;
    }

    /** True if {@code balls} more POLLEN in the up CELL would tip the HIVE, by the count. */
    public boolean wouldTip(int balls) {
        sync();
        return count + balls >= TIP_AT;
    }

    /** The CELL on our starting side (up at the start). */
    public Cell nearCell() {
        return HiveTracker.startingRaisedCell(alliance);
    }

    /** True if {@code pose} (field coordinates) is on the half of the field the up CELL faces, not under the HIVE. */
    public boolean onRaisedSide(Pose pose) {
        double x = alliance == Alliance.RED ? pose.x() : 144 - pose.x();
        double y = alliance == Alliance.RED ? pose.y() : 144 - pose.y();
        if (Math.abs(x - 72) < FRAME_HALF_X && Math.abs(y - 72) < FRAME_HALF_Y) return false;
        boolean near = tracker.raisedCell() == nearCell();
        if (near ? y >= MIDLINE_Y - SIDE_MARGIN_IN : y <= MIDLINE_Y + SIDE_MARGIN_IN) return false;
        double[] a = tracker.aimPoint();
        double ax = alliance == Alliance.RED ? a[0] : 144 - a[0], ay = alliance == Alliance.RED ? a[1] : 144 - a[1];
        double out = near ? ay - y : y - ay, side = Math.abs(x - ax); // in front of the opening, and off to its side
        if (out < SHOOT_MIN_FRONT_IN || Math.toDegrees(Math.atan2(side, out)) > SHOOT_MAX_SIDE_DEG) return false;
        return Math.hypot(side, out) >= org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants.TABLE_DISTANCE_IN[0];
    }

    /** Turret angle (deg, 0 = robot front, + = left) that points at the up CELL from {@code pose}. */
    public double turretAngleFrom(Pose pose) {
        double h = pose.heading();
        double px = pose.x() + TurretConstants.TURRET_OFFSET_X * Math.cos(h) - TurretConstants.TURRET_OFFSET_Y * Math.sin(h);
        double py = pose.y() + TurretConstants.TURRET_OFFSET_X * Math.sin(h) + TurretConstants.TURRET_OFFSET_Y * Math.cos(h);
        double[] aim = tracker.aimPoint();
        double a = Math.atan2(aim[1] - py, aim[0] - px) - h;
        return Math.toDegrees(Math.atan2(Math.sin(a), Math.cos(a)));
    }

    /** True if the turret can swing to the up CELL from {@code pose}. */
    public boolean turretReaches(Pose pose) {
        double a = turretAngleFrom(pose);
        return a >= TurretConstants.MIN_ANGLE_DEG + TURRET_MARGIN_DEG && a <= TurretConstants.MAX_ANGLE_DEG - TURRET_MARGIN_DEG;
    }

    /** True if a volley from {@code pose} can go into the CELL that is up right now: right half and turret reaches. */
    public boolean canShootFrom(Pose pose) {
        return onRaisedSide(pose) && turretReaches(pose);
    }

    /** Field heading (rad) that points the robot's front at the up CELL from {@code pose}. */
    public double headingToCell(Pose pose) {
        double[] aim = tracker.aimPoint();
        return Math.atan2(aim[1] - pose.y(), aim[0] - pose.x());
    }

    /** Call as a volley starts; returns the CELL it goes into. */
    public Cell volleyStarts() {
        sync();
        return known;
    }

    /** Call after a volley into {@code target} carrying {@code balls} POLLEN (the planned count). */
    public void scored(Cell target, int balls) {
        if (tracker.raisedCell() != target) { // the camera saw it tip during the volley
            sync();
            return;
        }
        count += balls;
        if (count >= TIP_AT) {
            Cell other = target == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
            tracker.expectTip(other); // the turret turns now; the camera checks it (HiveTracker.TipCheck)
            known = other;
            count = 0;
            tips++;
            failed = false;
        }
    }

    /**
     * Catch up with the camera. A TIP we expected that it saw not happen: the old CELL is up again with fewer than
     * TIP_AT in it (some missed), so count it as one POLLEN short, and the next volley into it should tip it. Any
     * other change: the HIVE tipped without us (our partner), count the new raised CELL from empty.
     */
    private void sync() {
        int f = tracker.failedTips();
        if (f != failsSeen) {
            failsSeen = f;
            known = tracker.raisedCell();
            count = TIP_AT - 1;
            tips = Math.max(0, tips - 1);
            failedTips++;
            failed = true;
            return;
        }
        Cell now = tracker.raisedCell();
        if (now != known) {
            known = now;
            count = 0;
            tips++;
            failed = false;
        }
    }

    /** The camera's answer about the last expected TIP isn't in yet but should be soon (HiveTracker.tipAnswerDue). */
    public boolean tipAnswerDue() {
        return tracker.tipAnswerDue();
    }

    /** True if the up CELL is one our volleys should already have tipped and the camera saw that they didn't. */
    public boolean tipFailed() {
        sync();
        return failed;
    }

    /** Expected tips that didn't happen (camera). */
    public int failedTips() {
        sync();
        return failedTips;
    }

    /** The side of the field (true = our starting side) the up CELL faces. */
    public boolean upCellOnNearSide() {
        sync();
        return known == nearCell();
    }

    /** For telemetry, e.g. "far CELL (SCORING) up, 4 in it, 1 tip". */
    public String status() {
        sync();
        Cell up = known;
        String check = tracker.tipCheck() == HiveTracker.TipCheck.WAITING ? ", checking the tip" : "";
        String missed = failedTips == 0 ? "" : String.format(", %d expected tip%s didn't happen%s", failedTips,
                failedTips == 1 ? "" : "s", failed ? " (shooting it again)" : "");
        return String.format("%s CELL (%s) up, %d in it, %d tip%s%s%s",
                up == nearCell() ? "near" : "far", up, count, tips, tips == 1 ? "" : "s", missed, check);
    }
}
