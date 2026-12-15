package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

/**
 * What the robot's heading should do on the travel leg it's driving now ({@link Heading#aim}): keep the up CELL
 * inside the turret's reach while a volley is still to come, then turn to the heading the next pickup starts with,
 * so the robot arrives lined up instead of stopping to turn. {@link AutoBlocks#shootDuring} sets it for every leg.
 * One auto runs at a time, so this is static (reset when AutoBlocks is made).
 */
public final class Aim {
    private Aim() {}

    /**
     * While a volley is to come, the robot turns toward the next pickup only until the up CELL is this far inside the
     * turret's travel (deg): the chassis lags its target heading while driving, so stay well inside. The reach itself
     * is the turret's own limits (TurretConstants.MIN/MAX_ANGLE_DEG, +/-132 deg since the 2026-12-02 gear train); it
     * was a fixed 45 deg, from when the turret swung +/-90.
     */
    public static double AIM_LAG_DEG = 45;

    /** How far (deg) off the front the up CELL may be while a volley is to come ({@link #AIM_LAG_DEG}). */
    static double reachDeg() {
        double travel = Math.min(TurretConstants.MAX_ANGLE_DEG, -TurretConstants.MIN_ANGLE_DEG);
        return Math.max(0, travel - AIM_LAG_DEG);
    }
    /**
     * Once the volley is done, finish turning to the end heading by this share of the rest of the leg (the robot
     * should be lined up before it slows down at the end).
     */
    public static double ALIGN_BY = 0.7;

    static volatile boolean aiming = false;
    /** The leg ends with a standing volley: turn on the way so the robot arrives facing the up CELL (startLegFacingCell). */
    static volatile boolean faceCellAtEnd = false;
    /** Hold the heading (no turn) until AutoBlocks.update sees the dropdown up and the robot out of the FLOWER's zone. */
    static volatile boolean waitDropdown = false;
    /** With faceCellAtEnd: the heading to end at (field, rad), facing the up CELL from where the robot stops. */
    static volatile double endHeading = Double.NaN;
    /** Path completion (0-1) and robot heading (field, rad) when aiming ended; NaN heading = use the end heading. */
    static volatile double releasedAt = 0, releasedHeading = Double.NaN;
    /** The up CELL, field coordinates (AutoBlocks.update keeps it current). */
    static volatile double cellX = 59.25, cellY = 63.2;

    public static void reset() {
        aiming = false;
        faceCellAtEnd = false;
        waitDropdown = false;
        endHeading = Double.NaN;
        releasedAt = 0;
        releasedHeading = Double.NaN;
    }

    /** A leg with a volley still to come starts now. */
    static void startAiming() {
        aiming = true;
        faceCellAtEnd = false;
        waitDropdown = false;
        endHeading = Double.NaN;
        releasedAt = 0;
        releasedHeading = Double.NaN;
    }

    /** A leg with no volley on it starts now, at {@code heading}: turn smoothly to the end heading along it. */
    static void startLeg(double heading) {
        aiming = false;
        faceCellAtEnd = false;
        waitDropdown = false;
        endHeading = Double.NaN;
        releasedAt = 0;
        releasedHeading = heading;
    }

    /**
     * A leg with a standing volley at its end (a FLOWER's line-up) starts now, at {@code heading}: turn smoothly along it
     * so the robot arrives facing the up CELL and stops there to shoot, instead of arriving facing the FLOWER and
     * spinning round to shoot and back (2026-12-14: with the dropdown down that snapped it).
     */
    static void startLegFacingCell(double heading, double end) {
        startLeg(heading);
        faceCellAtEnd = true;
        endHeading = end;
    }

    /** From {@code completion} (0-1) of the leg, at {@code heading}: turn from here on (ends a waitDropdown hold). */
    static void releaseAt(double completion, double heading) {
        releasedAt = Math.max(0, Math.min(1, completion));
        releasedHeading = heading;
        waitDropdown = false;
    }

    /** The volley is done (or skipped): from here, turn to the end heading. */
    static void release(Pose robot, Path leg) {
        double c = 0;
        if (leg != null) {
            double t = AutoPaths.closestT(leg, robot.toVector2D());
            c = leg.curve.pathCompletion(t);
        }
        releasedAt = Math.max(0, Math.min(1, c));
        releasedHeading = robot.heading();
        aiming = false;
    }

    static void setCell(double[] cell) {
        cellX = cell[0];
        cellY = cell[1];
    }
}
