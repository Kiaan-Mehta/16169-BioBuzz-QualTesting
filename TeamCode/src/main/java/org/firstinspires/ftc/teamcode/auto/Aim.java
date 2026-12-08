package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * What the robot's heading should do on the travel leg it's driving now ({@link Heading#aim}): keep the up CELL
 * inside the turret's reach while a volley is still to come, then turn to the heading the next pickup starts with,
 * so the robot arrives lined up instead of stopping to turn. {@link AutoBlocks#shootDuring} sets it for every leg.
 * One auto runs at a time, so this is static (reset when AutoBlocks is made).
 */
public final class Aim {
    private Aim() {}

    /**
     * While a volley is to come, the robot turns toward the next pickup only until the up CELL is this far off its
     * front (deg). The turret reaches +/-90, but the chassis lags its target heading while driving, so stay well inside.
     */
    public static double AIM_REACH_DEG = 45;
    /**
     * Once the volley is done, finish turning to the end heading by this share of the rest of the leg (the robot
     * should be lined up before it slows down at the end).
     */
    public static double ALIGN_BY = 0.7;

    static volatile boolean aiming = false;
    /** Path completion (0-1) and robot heading (field, rad) when aiming ended; NaN heading = use the end heading. */
    static volatile double releasedAt = 0, releasedHeading = Double.NaN;
    /** The up CELL, field coordinates (AutoBlocks.update keeps it current). */
    static volatile double cellX = 59.25, cellY = 63.2;

    public static void reset() {
        aiming = false;
        releasedAt = 0;
        releasedHeading = Double.NaN;
    }

    /** A leg with a volley still to come starts now. */
    static void startAiming() {
        aiming = true;
        releasedAt = 0;
        releasedHeading = Double.NaN;
    }

    /** A leg with no volley on it starts now, at {@code heading}: turn smoothly to the end heading along it. */
    static void startLeg(double heading) {
        aiming = false;
        releasedAt = 0;
        releasedHeading = heading;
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
