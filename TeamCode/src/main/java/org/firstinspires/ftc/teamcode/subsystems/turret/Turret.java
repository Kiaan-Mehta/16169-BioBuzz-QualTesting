package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.*;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.pedro.CorrectedLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;

import java.util.function.Supplier;

/**
 * Turret: two Axon Minis driving the turret gear through a 1.345:1 compound train ({@link TurretConstants}).
 * The turret camera is fixed to it (no tilt servo); the flywheel and its hood ride on top.
 *
 * Each loop, {@link #update()}:
 *  1. reads where the turret really is from servo A's feedback wire (or, if that is not wired, advances a
 *     slew-rate model of it),
 *  2. records (time, robot pose, turret angle) so camera frames can be matched to the moment they were taken,
 *  3. lets {@link HiveTracker} fold in any new AprilTag sighting,
 *  4. aims at the tracker's aim point from the robot pose predicted {@link TurretConstants#AIM_LOOKAHEAD_SEC}
 *     ahead, which cancels most of the lag when the robot drives or spins,
 *  5. picks the reachable equivalent of that angle inside the travel limits and writes both servos.
 * Then {@link #correctPose} (called by {@code Robot}) moves the camera's odometry correction into the Pedro pose.
 *
 * This object is also the Ivy requirement for turret commands (see {@link TurretCommands}).
 */
public class Turret {
    public enum Mode { TRACK, FIXED }

    private final AxonServo servoA;
    private final AxonServo servoB;
    private final Supplier<Pose> poseSupplier;
    private final HiveTracker tracker;
    private final PoseHistory history = new PoseHistory(64);

    private Mode mode = Mode.FIXED;
    private double fixedRad = 0;
    private double trimRad = 0;

    private double desiredRad = 0;
    private double commandedRad = 0;
    private double estimatedRad = 0;
    private double measuredRad = 0;
    private boolean reachable = true;
    private double targetDistance = Double.NaN;
    /** How far (in) the aim is moved for the robot's motion ({@link TurretConstants#LEAD_MOVING_SHOTS}). */
    private double lead = 0;
    private long lastNanos = 0;
    private double lastDt = 0;
    /** Measured turret speed (deg/s, over the last 0.1 s) and its peak over the last PEAK_HOLD_SEC, for telemetry. */
    private double speedDegPerSec = 0, peakDegPerSec = 0;
    private long peakAtNanos = 0;
    private static final double SPEED_WINDOW_SEC = 0.1, PEAK_HOLD_SEC = 2.0;

    // Still hold (TurretConstants.STILL_HOLD_DEG): the tracking angle kept while the robot is still.
    private boolean holding = false;
    private double heldRad = 0;
    // What changed since the robot stopped, for telemetry (finding what makes a parked turret move).
    private long stillSinceNanos = -1;
    private double stillHeading = 0, stillDesiredRad = 0, stillMeasuredRad = 0;
    private double[] stillCorrection = {0, 0};
    private double lastHeading = 0;
    /** Sum of the pose shifts {@link #correctPose} applied, so telemetry can show the whole camera correction. */
    private double shiftedX = 0, shiftedY = 0;

    public Turret(HardwareMap hardwareMap, Supplier<Pose> poseSupplier, HiveTracker tracker) {
        this.servoA = new AxonServo(hardwareMap, SERVO_A_NAME, FEEDBACK_NAME);
        this.servoB = new AxonServo(hardwareMap, SERVO_B_NAME, "");
        this.poseSupplier = poseSupplier;
        this.tracker = tracker;
    }

    /** Call exactly once per loop, after the follower has updated. */
    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        lastDt = dt;

        double maxStep = Math.toRadians(SERVO_MAX_DEG_PER_SEC) * dt;
        estimatedRad += Range.clip(commandedRad - estimatedRad, -maxStep, maxStep);
        double feedbackPosition = servoA.measuredPosition(FEEDBACK_VOLTS_AT_ZERO, FEEDBACK_VOLTS_AT_ONE);
        measuredRad = Double.isNaN(feedbackPosition)
                ? estimatedRad
                : Math.toRadians((feedbackPosition - SERVO_A_ZERO) * degreesPerUnit(SERVO_A_DIRECTION));

        Pose pose = poseSupplier.get();
        history.add(now, pose, measuredRad);
        updateSpeed(now);
        tracker.update(history);

        double[] v = history.velocity(0.1);
        boolean still = Math.hypot(v[0], v[1]) < STILL_SPEED_IN_PER_SEC
                && Math.abs(Math.toDegrees(v[2])) < STILL_TURN_DEG_PER_SEC;
        lastHeading = pose.heading();
        // Worked out in every mode, so targetDistance() (the flywheel speed and hood angle in TeleOp) keeps
        // following the robot even while the turret holds a fixed angle (turret forward).
        double trackRad = trackingAngle(pose, v);
        desiredRad = mode == Mode.TRACK ? trackRad : fixedRad;
        trackStill(still, now);

        double aimRad = desiredRad;
        if (mode == Mode.TRACK && still && STILL_HOLD_DEG > 0) {
            if (!holding || Math.abs(Angle.normalizeSigned(desiredRad - heldRad)) > Math.toRadians(STILL_HOLD_DEG)) {
                heldRad = desiredRad;
                holding = true;
            }
            aimRad = heldRad;
        } else {
            holding = false;
        }
        double offsetRad = mode == Mode.TRACK ? Math.toRadians(AIM_OFFSET_DEG) : 0; // permanent aim offset
        commandedRad = reachableAngle(aimRad + offsetRad + trimRad);
        writeServos(commandedRad);
    }

    /**
     * Moves part of the camera's odometry correction into the Pedro pose (at most
     * {@link TurretConstants#POSE_CORRECTION_IN_PER_SEC}), so paths use it too, not just the aim. Call right after
     * {@link #update()}. Returns the field shift {dx, dy} applied this loop, or null if none; anything else that
     * keeps field positions from earlier poses should shift by the same amount.
     */
    public double[] correctPose(CorrectedLocalizer localizer) {
        // Cap dt so a stalled loop can't turn into one big jump.
        double[] shift = tracker.takePoseCorrection(POSE_CORRECTION_IN_PER_SEC * Math.min(lastDt, 0.1));
        if (shift == null) return null;
        localizer.shift(shift[0], shift[1]);
        history.shift(shift[0], shift[1]);
        shiftedX += shift[0];
        shiftedY += shift[1];
        return shift;
    }

    /**
     * The Pedro pose was set by something other than the camera (TeleOp's pose reset): forget the pose history, so
     * the jump in position and heading doesn't read as robot motion. It refills within a few loops.
     */
    public void poseReset() {
        history.clear();
    }

    /**
     * How fast the turret really turns, from the measured angle over the last SPEED_WINDOW_SEC (a window, so feedback
     * noise doesn't read as speed), plus the peak over the last PEAK_HOLD_SEC. Telemetry only.
     */
    private void updateSpeed(long now) {
        PoseHistory.Sample then = history.at(now - (long) (SPEED_WINDOW_SEC * 1e9));
        double span = then == null ? 0 : (now - then.nanos) / 1e9;
        speedDegPerSec = span < SPEED_WINDOW_SEC / 2 ? 0 : Math.toDegrees(Math.abs(measuredRad - then.turretRad)) / span;
        if (speedDegPerSec >= peakDegPerSec || (now - peakAtNanos) / 1e9 > PEAK_HOLD_SEC) {
            peakDegPerSec = speedDegPerSec;
            peakAtNanos = now;
        }
    }

    /** Remember where things stood when the robot stopped, for the "Still for" telemetry line. */
    private void trackStill(boolean still, long now) {
        if (!still) {
            stillSinceNanos = -1;
            return;
        }
        if (stillSinceNanos >= 0) return;
        stillSinceNanos = now;
        stillHeading = lastHeading;
        stillDesiredRad = desiredRad;
        stillMeasuredRad = measuredRad;
        stillCorrection = totalCorrection();
    }

    /** The whole camera correction: what the tracker still holds plus what was already moved into the pose. */
    private double[] totalCorrection() {
        double[] c = tracker.correction();
        return new double[]{c[0] - shiftedX, c[1] - shiftedY};
    }

    private double trackingAngle(Pose pose, double[] v) {
        double t = AIM_LOOKAHEAD_SEC;
        double heading = pose.heading() + v[2] * t;
        double x = pose.x() + v[0] * t;
        double y = pose.y() + v[1] * t;

        double pivotX = x + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
        double pivotY = y + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);
        double[] aim = tracker.aimPoint();
        double dx = aim[0] - pivotX;
        double dy = aim[1] - pivotY;
        if (LEAD_MOVING_SHOTS) {
            // The POLLEN keeps the robot's velocity after it leaves: aim (and set the flywheel / hood) for the point
            // the CELL will seem to be at from a robot that stays still, i.e. back along the turret's velocity by the
            // flight time. A few passes, since the flight time depends on that distance.
            double vx = v[0] - v[2] * (TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading));
            double vy = v[1] + v[2] * (TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading));
            double leadX = 0, leadY = 0;
            for (int i = 0; i < 3; i++) {
                double tof = Flywheel.flightSeconds(Math.hypot(aim[0] - leadX - pivotX, aim[1] - leadY - pivotY),
                        tracker.aimHeight());
                leadX = vx * tof;
                leadY = vy * tof;
                double len = Math.hypot(leadX, leadY);
                if (len > MAX_LEAD_IN) {
                    leadX *= MAX_LEAD_IN / len;
                    leadY *= MAX_LEAD_IN / len;
                }
            }
            lead = Math.hypot(leadX, leadY);
            dx -= leadX;
            dy -= leadY;
        }
        targetDistance = Math.hypot(dx, dy);
        return Angle.normalizeSigned(Math.atan2(dy, dx) - heading);
    }

    /** Equivalent angle (+/- 360) inside the travel limits closest to where we are, else the nearer limit. */
    private double reachableAngle(double angle) {
        double min = Math.toRadians(Math.min(MIN_ANGLE_DEG, MAX_ANGLE_DEG));
        double max = Math.toRadians(Math.max(MIN_ANGLE_DEG, MAX_ANGLE_DEG));
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double candidate = angle + k * 2 * Math.PI;
            if (candidate >= min && candidate <= max
                    && (Double.isNaN(best) || Math.abs(candidate - commandedRad) < Math.abs(best - commandedRad))) {
                best = candidate;
            }
        }
        reachable = !Double.isNaN(best);
        if (reachable) return best;
        // Out of reach (TeleOp, the CELL behind the robot; auto keeps it in front): wait at the end the turret is
        // nearer now, and only cross to the other end once the target is clearly nearer to that one. Picking the
        // nearer end every loop flipped +132 <-> -132 deg with the CELL right behind (a wobble across 180 deg), a
        // full-speed end-to-end swing each time, which can push the turret past its stops or skip a gear tooth.
        double normalized = Angle.normalizeSigned(angle);
        double toMin = Math.abs(Angle.normalizeSigned(normalized - min));
        double toMax = Math.abs(Angle.normalizeSigned(normalized - max));
        double margin = Math.toRadians(OUT_OF_REACH_SWITCH_DEG);
        boolean nearMax = Math.abs(commandedRad - max) < Math.abs(commandedRad - min); // commandedRad = last loop's
        if (nearMax) return toMin + margin < toMax ? min : max;
        return toMax + margin < toMin ? max : min;
    }

    private void writeServos(double angleRad) {
        // reachableAngle already keeps it inside the limits; this is the last stop before the servos, so nothing
        // added later (a new mode, a trim) can send the turret past them.
        double deg = clampAngleDeg(Math.toDegrees(angleRad));
        commandedRad = Math.toRadians(deg);
        servoA.setPosition(SERVO_A_ZERO + deg / degreesPerUnit(SERVO_A_DIRECTION));
        servoB.setPosition(SERVO_B_ZERO + deg / degreesPerUnit(SERVO_B_DIRECTION));
    }

    /** Turret degrees per unit of servo position. */
    private static double degreesPerUnit(double direction) {
        return direction * AxonServo.RANGE_DEG / TURRET_GEAR_RATIO;
    }

    public void track() {
        mode = Mode.TRACK;
    }

    /** Hold a fixed angle relative to the robot (0 = forward). */
    public void holdAngle(double degrees) {
        mode = Mode.FIXED;
        fixedRad = Math.toRadians(degrees);
    }

    /** Driver fine-tune added on top of whatever the turret is doing. */
    public void setTrimDegrees(double degrees) {
        trimRad = Math.toRadians(degrees);
    }

    public double trimDegrees() {
        return Math.toDegrees(trimRad);
    }

    /** Ready to shoot: tracking, target inside travel, and the turret has finished moving. */
    public boolean isOnTarget() {
        return mode == Mode.TRACK && reachable
                && Math.abs(commandedRad - measuredRad) < Math.toRadians(ON_TARGET_TOLERANCE_DEG);
    }

    /** Degrees between where the turret is told to point and where it is (feedback, or the slew model). */
    public double aimErrorDegrees() {
        return Math.toDegrees(Math.abs(commandedRad - measuredRad));
    }

    /** The up CELL is inside the turret's travel (else it points as near as it can). */
    public boolean reachable() {
        return reachable;
    }

    public Mode mode() {
        return mode;
    }

    /** Turret angle (degrees, + = left) from servo A's feedback wire, or the slew model without it. */
    public double measuredDegrees() {
        return Math.toDegrees(measuredRad);
    }

    /** Turret angle (degrees) last sent to the servos, after trim and travel limits. */
    public double commandedDegrees() {
        return Math.toDegrees(commandedRad);
    }

    /** Horizontal distance from the turret pivot to the raised CELL opening, for the shot table. */
    public double targetDistance() {
        return targetDistance;
    }

    public double targetHeight() {
        return tracker.aimHeight();
    }

    public HiveTracker tracker() {
        return tracker;
    }

    public void addTelemetry(Telemetry telemetry) {
        double[] aim = tracker.aimPoint();
        double[] corr = tracker.correction();
        telemetry.addData("Turret mode", mode);
        String angleLabel = servoA.hasFeedback() ? "measured" : "est";
        telemetry.addData("Turret desired / cmd / " + angleLabel + " (deg)", "%.1f / %.1f / %.1f",
                Math.toDegrees(desiredRad), Math.toDegrees(commandedRad), Math.toDegrees(measuredRad));
        telemetry.addData("Turret servo A cmd / feedback V", "%.3f / %.3f",
                SERVO_A_ZERO + Math.toDegrees(commandedRad) / degreesPerUnit(SERVO_A_DIRECTION),
                servoA.feedbackVolts());
        telemetry.addData("Turret reachable / on target", "%b / %b", reachable, isOnTarget());
        telemetry.addData("Turret speed now / peak " + (int) PEAK_HOLD_SEC + " s (deg/s)", servoA.hasFeedback()
                        ? String.format(java.util.Locale.US, "%.0f / %.0f", speedDegPerSec, peakDegPerSec)
                        : "no feedback wire (only the SERVO_MAX_DEG_PER_SEC model)");
        telemetry.addData("Trim (deg)", "%.1f", trimDegrees());
        if (stillSinceNanos < 0) {
            telemetry.addData("Still hold", "robot moving");
        } else {
            // While parked, which of these moves tells what moves the turret: heading = Pinpoint gyro drift,
            // camera correction = the camera moving the aim, measured alone = the turret moving on its own.
            double[] c = totalCorrection();
            telemetry.addData("Still for", "%.0f s%s: aim %+.1f deg, heading %+.1f deg, camera (%+.1f, %+.1f) in, "
                            + "turret measured %+.1f deg",
                    (System.nanoTime() - stillSinceNanos) / 1e9, holding ? " (holding)" : "",
                    Math.toDegrees(Angle.normalizeSigned(desiredRad - stillDesiredRad)),
                    Math.toDegrees(Angle.normalizeSigned(lastHeading - stillHeading)),
                    c[0] - stillCorrection[0], c[1] - stillCorrection[1],
                    Math.toDegrees(measuredRad - stillMeasuredRad));
        }
        telemetry.addData("Raised CELL", "%s (camera confirmed: %b)", tracker.raisedCell(), tracker.hasSeenHive());
        telemetry.addData("Aim point", "(%.1f, %.1f)  dist %.1f  lead %.1f in", aim[0], aim[1], targetDistance, lead);
        if (CAMERA_CORRECTION) {
            telemetry.addData("Camera correction (not yet in pose)", "(%.1f, %.1f)", corr[0], corr[1]);
        } else {
            telemetry.addData("Camera correction", "off: odometry aim, camera only picks the raised CELL");
        }
        telemetry.addData("Last sighting", "%s  h=%.1f in  %d%% tags  %.1fs ago",
                tracker.lastSeenCell(), tracker.lastSeenHeight(), tracker.lastPercentFound(), tracker.secondsSinceSeen());
        telemetry.addData("Camera", tracker.cameraState());
    }
}
