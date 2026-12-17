package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.*;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Knows where our alliance's raised CELL is in field coordinates.
 *
 * BIOBUZZ facts this relies on (manual section 9.6 / 9.9):
 *  - The HIVE frame is anchored at field center, so each CELL can only be in one of two known places
 *    (raised or lowered). {@link #priorPosition} computes those from {@link TurretConstants}.
 *  - Each CELL has an AprilTag cluster on its underside; the SDK reports the cluster origin, which is the
 *    center of the CELL opening, i.e. exactly what we want to shoot at.
 *  - The SDK cannot localize the robot from these tags (it gives every cluster a field position of 0,0,0
 *    because they tip), so instead we measure the CELL relative to the robot and compare it with where
 *    odometry says it should be. That difference ({@link #correctionX}/{@link #correctionY}) is mostly
 *    odometry drift; it is low-pass filtered and added to the aim point, and it keeps working after the
 *    camera loses sight of the HIVE. {@code Turret.correctPose} then moves it into the Pedro pose a little at a
 *    time ({@link #takePoseCorrection}), so paths use it too; the aim point doesn't move while that happens.
 *  - A sighted CELL's measured height tells us whether it is raised (~59 in.) or lowered (~44 in.). Seeing
 *    either of our CELLs is enough to know which one is raised.
 */
public class HiveTracker {
    public enum Cell { SCORING, AUDIENCE }

    /** Pass as {@code liveViewContainerId} to show the preview in the default Robot Controller view. */
    public static final int DEFAULT_LIVE_VIEW = -1;

    /** One AprilTag detection converted to the turret frame (inches). */
    public static final class Measurement {
        /** Horizontal distance ahead of / left of the turret pivot. */
        public final double forward, left;
        /** Height above the floor. */
        public final double height;
        /** Horizontal distance from the pivot and bearing (radians, + = left of the turret's pointing direction). */
        public final double range, bearing;

        Measurement(double forward, double left, double height) {
            this.forward = forward;
            this.left = left;
            this.height = height;
            this.range = Math.hypot(forward, left);
            this.bearing = Math.atan2(left, forward);
        }
    }

    private Alliance alliance;
    private final AprilTagProcessor processor;
    private final VisionPortal portal;

    private Cell raised;
    private boolean raisedConfirmedByCamera = false;
    private Cell pendingRaised = null;
    private int pendingRaisedFrames = 0;

    /** What the camera made of the last TIP auto expected ({@link #expectTip}). */
    public enum TipCheck {
        /** No TIP expected (or a manual {@link #setRaisedCell} since). */
        NONE,
        /**
         * No answer yet: POLLEN may still be in the air and the HIVE swinging, or the camera hasn't seen the HIVE
         * since. Stays until it does (an answer then still counts) or the next expectTip / setRaisedCell.
         */
        WAITING,
        /** The camera saw the new CELL up. */
        TIPPED,
        /** The camera still saw the old CELL up once the HIVE had had time to swing: that CELL is raised again. */
        NOT_TIPPED
    }

    private TipCheck tipCheck = TipCheck.NONE;
    /** The CELL that was up before the expected TIP, while WAITING. */
    private Cell tipFrom = null;
    private long tipExpectedNanos = 0;
    private int tipOldFrames = 0, tipNewFrames = 0;
    private int failedTips = 0;

    private boolean hasCorrection = false;
    private double correctionX = 0, correctionY = 0;
    private int outlierFrames = 0;

    private long lastSeenNanos = 0;
    private Cell lastSeenCell = null;
    private double lastSeenHeight = Double.NaN;
    private int lastPercentFound = 0;
    private List<AprilTagDetection> latestDetections = new ArrayList<>();
    private PoseHistory stationaryHistory;
    /** 0 = waiting for the stream, 1 = manual mode requested (at cameraModeNanos), 2 = done. */
    private int cameraSettingsStep = 0;
    private long cameraModeNanos = 0;

    /**
     * @param liveViewContainerId 0 for no preview, {@link #DEFAULT_LIVE_VIEW} for the normal preview. With two
     *                            cameras, pass one of the ids from {@code VisionPortal.makeMultiPortalView(2, ...)}
     *                            so both previews fit.
     */
    public HiveTracker(HardwareMap hardwareMap, Alliance alliance, int liveViewContainerId) {
        this.alliance = alliance;
        this.raised = startingRaisedCell(alliance);

        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
                .build();
        processor.setDecimation(APRILTAG_DECIMATION);

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT_PX))
                // MJPEG keeps USB bandwidth low enough for two cameras on one hub.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(processor);
        if (liveViewContainerId > 0) {
            builder.setLiveViewContainerId(liveViewContainerId);
        } else if (liveViewContainerId == 0) {
            builder.enableLiveView(false);
        }
        portal = builder.build();
        // Panels > Camera Stream shows what the camera sees (the raw image, without tag outlines).
        if (PANELS_STREAM_FPS > 0) PanelsCameraStream.INSTANCE.startStream(portal, PANELS_STREAM_FPS);
    }

    /**
     * Which CELL is raised at match start. Manual 10.3.1: "the CELL which points at a FLOWER should be the one
     * tilted down", which leaves red's AUDIENCE CELL and blue's SCORING CELL raised.
     */
    public static Cell startingRaisedCell(Alliance alliance) {
        return alliance == Alliance.RED ? Cell.AUDIENCE : Cell.SCORING;
    }

    /**
     * Continue from what an earlier OpMode (auto) learned: which CELL is raised and the odometry correction.
     * {@code cameraConfirmed} = the camera had actually seen the HIVE, so a tip needs several frames to accept.
     */
    public void restore(Cell raisedCell, double correctionX, double correctionY, boolean cameraConfirmed) {
        setRaisedCell(raisedCell);
        this.correctionX = correctionX;
        this.correctionY = correctionY;
        this.hasCorrection = true;
        this.raisedConfirmedByCamera = cameraConfirmed;
    }

    /** Switch alliance (e.g. from an init menu). Forgets everything learned so far. */
    public void setAlliance(Alliance newAlliance) {
        alliance = newAlliance;
        raised = startingRaisedCell(newAlliance);
        raisedConfirmedByCamera = false;
        pendingRaised = null;
        pendingRaisedFrames = 0;
        tipCheck = TipCheck.NONE;
        tipFrom = null;
        failedTips = 0;
        hasCorrection = false;
        correctionX = 0;
        correctionY = 0;
        outlierFrames = 0;
        lastSeenNanos = 0;
        lastSeenCell = null;
        lastSeenHeight = Double.NaN;
    }

    public Alliance alliance() {
        return alliance;
    }

    /** Tell the tracker which CELL is raised before the camera has seen one (e.g. chosen in init). */
    public void setRaisedCell(Cell cell) {
        raised = cell;
        pendingRaised = null;
        pendingRaisedFrames = 0;
        tipCheck = TipCheck.NONE;
        tipFrom = null;
    }

    /**
     * Auto: a volley just put enough into the raised CELL to TIP the HIVE. The turret switches to {@code newRaised}
     * at once, and the camera checks it: frames of the old CELL still up don't count for TIP_SETTLE_SEC (POLLEN still
     * in the air, the HIVE swinging), then FRAMES_TO_CONFIRM_TIP of them put the old CELL back ({@link
     * TipCheck#NOT_TIPPED}, {@link #failedTips}); FRAMES_TO_CONFIRM_TIP of the new CELL up = {@link TipCheck#TIPPED}.
     * Before this, a camera frame of the old CELL put it back within 3 frames, long before the HIVE could swing.
     */
    public void expectTip(Cell newRaised) {
        Cell from = raised;
        setRaisedCell(newRaised);
        if (from == newRaised) return;
        tipFrom = from;
        tipExpectedNanos = System.nanoTime();
        tipOldFrames = 0;
        tipNewFrames = 0;
        tipCheck = TipCheck.WAITING;
    }

    public TipCheck tipCheck() {
        return tipCheck;
    }

    /**
     * True while the last expected TIP has no answer yet and one is still likely soon: less than TIP_SETTLE_SEC +
     * TIP_ANSWER_SEC since the volley (auto waits that long at most before deciding where to go next).
     */
    public boolean tipAnswerDue() {
        return tipCheck == TipCheck.WAITING && secondsSinceTipExpected() < TIP_SETTLE_SEC + TIP_ANSWER_SEC;
    }

    /** How many expected TIPs the camera saw not happen. */
    public int failedTips() {
        return failedTips;
    }

    private double secondsSinceTipExpected() {
        return (System.nanoTime() - tipExpectedNanos) / 1e9;
    }

    /** While WAITING: what a camera frame says about the expected TIP. True if it was used (see expectTip). */
    private boolean checkTip(Cell observedRaised) {
        if (tipCheck != TipCheck.WAITING) return false;
        raisedConfirmedByCamera = true;
        if (observedRaised == raised) { // the new CELL up: it tipped
            tipOldFrames = 0;
            if (++tipNewFrames >= FRAMES_TO_CONFIRM_TIP) {
                tipCheck = TipCheck.TIPPED;
                tipFrom = null;
            }
            return true;
        }
        tipNewFrames = 0; // the old CELL still up
        if (secondsSinceTipExpected() < TIP_SETTLE_SEC) return true; // still swinging, or POLLEN still in the air
        if (++tipOldFrames >= FRAMES_TO_CONFIRM_TIP) {
            raised = tipFrom;
            tipFrom = null;
            tipCheck = TipCheck.NOT_TIPPED;
            failedTips++;
        }
        return true;
    }

    /** Process any new camera frame. Call once per loop, after the newest pose was added to {@code history}. */
    void update(PoseHistory history) {
        applyCameraSettings();
        List<AprilTagDetection> detections = processor.getFreshDetections();
        if (detections == null) return;
        latestDetections = detections;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            Cell cell = cellFromName(cluster.metadata.name);
            if (cell != null) {
                handleSighting(cell, cluster, history);
            }
        }
    }

    /**
     * Apply EXPOSURE_MS / GAIN once the camera streams. The camera needs a moment after switching to manual mode
     * before it takes an exposure value, so this spreads over two loops instead of sleeping.
     */
    private void applyCameraSettings() {
        if (cameraSettingsStep == 2 || portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        if (EXPOSURE_MS <= 0) {
            cameraSettingsStep = 2;
            return;
        }
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null) {
            cameraSettingsStep = 2;
            return;
        }
        if (cameraSettingsStep == 0) {
            if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
            cameraModeNanos = System.nanoTime();
            cameraSettingsStep = 1;
            return;
        }
        if (System.nanoTime() - cameraModeNanos < 50_000_000L) return;
        exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (gain != null && GAIN >= 0) gain.setGain(GAIN);
        cameraSettingsStep = 2;
    }

    /**
     * Convert a detection from the camera frame to the turret frame, using the fixed camera mount (CAMERA_* in
     * {@link TurretConstants}). Public so bench tests can check the geometry against a tape measure.
     */
    public static Measurement measure(AprilTagDetection d) {
        double[] t = cameraToTurret(d.ftcPose.x, d.ftcPose.y, d.ftcPose.z, CAMERA_FORWARD, CAMERA_LEFT,
                CAMERA_HEIGHT, CAMERA_PITCH_DEG, CAMERA_YAW_DEG, CAMERA_UPSIDE_DOWN);
        return new Measurement(t[0], t[1], t[2]);
    }

    /**
     * The mount math behind {@link #measure}, with the mount passed in so Turret Camera Calibration can try
     * other values. (x, y, z) = ftcPose. Returns {forward, left, height} in the turret frame (inches).
     */
    public static double[] cameraToTurret(double x, double y, double z, double camForward, double camLeft,
                                          double camHeight, double pitchDeg, double yawDeg, boolean upsideDown) {
        double pitchRad = Math.toRadians(pitchDeg);
        // ftcPose is in the camera frame: x right, y out of the lens, z up, as the IMAGE sees it. Upside down,
        // the image's right and up are the turret's left and down, so flip them back first.
        double flip = upsideDown ? -1 : 1;
        double camRight = flip * x;
        double camUp = flip * z;
        // Undo the camera tilt so we get horizontal-forward and true-vertical components.
        double forward = y * Math.cos(pitchRad) - camUp * Math.sin(pitchRad);
        double up = y * Math.sin(pitchRad) + camUp * Math.cos(pitchRad);
        double left = -camRight;

        // Camera -> turret frame.
        double camYaw = Math.toRadians(yawDeg);
        return new double[]{
                camForward + forward * Math.cos(camYaw) - left * Math.sin(camYaw),
                camLeft + forward * Math.sin(camYaw) + left * Math.cos(camYaw),
                camHeight + up};
    }

    /** Raised / lowered from a measured CELL height, or null inside the ambiguous band around the threshold. */
    public static Boolean isRaisedHeight(double height) {
        if (height > RAISED_HEIGHT_THRESHOLD + RAISED_HEIGHT_DEADBAND) return true;
        if (height < RAISED_HEIGHT_THRESHOLD - RAISED_HEIGHT_DEADBAND) return false;
        return null;
    }

    private void handleSighting(Cell cell, AprilTagClusterDetection d, PoseHistory history) {
        PoseHistory.Sample then = history.at(frameTime(d.frameAcquisitionNanoTime));
        if (then == null) return;
        Measurement m = measure(d);
        if (m.range > MAX_TRUSTED_RANGE) return;
        double turretForward = m.forward;
        double turretLeft = m.left;

        // Turret frame -> field, using where the robot and turret were when the frame was captured.
        double heading = then.pose.heading();
        double turretHeading = heading + then.turretRad;
        double pivotX = then.pose.x() + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
        double pivotY = then.pose.y() + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);
        double measuredX = pivotX + turretForward * Math.cos(turretHeading) - turretLeft * Math.sin(turretHeading);
        double measuredY = pivotY + turretForward * Math.sin(turretHeading) + turretLeft * Math.cos(turretHeading);
        double height = m.height;

        lastSeenNanos = System.nanoTime();
        lastSeenCell = cell;
        lastSeenHeight = height;
        lastPercentFound = d.percentClusterFound;

        // Near the threshold the HIVE is probably mid-tip; don't learn anything from that frame.
        Boolean raisedHeight = isRaisedHeight(height);
        if (raisedHeight == null) return;
        boolean isRaised = raisedHeight;

        updateRaised(isRaised ? cell : other(cell));
        updateCorrection(measuredX, measuredY, priorPosition(cell, isRaised), d.percentClusterFound);
    }

    /**
     * False: what the camera sees no longer changes which CELL is raised; only {@link #setRaisedCell} does. Auto's
     * PATHS ONLY and TEST MODE (shooting off) turn it off at the start: nothing is scored, so the HIVE the camera sees
     * never tips, and after the routine's planned TIP the camera put the old CELL back (now: once TIP_SETTLE_SEC is
     * up, see expectTip); the robot then turned and aimed for a different CELL than in a match (other turns, other
     * points). Pose correction still runs.
     */
    public boolean cameraSetsRaised = true;

    private void updateRaised(Cell observedRaised) {
        if (!cameraSetsRaised) return;
        if (checkTip(observedRaised)) return;
        if (!raisedConfirmedByCamera) {
            raised = observedRaised;
            raisedConfirmedByCamera = true;
            return;
        }
        if (observedRaised == raised) {
            pendingRaised = null;
            pendingRaisedFrames = 0;
            return;
        }
        if (observedRaised != pendingRaised) {
            pendingRaised = observedRaised;
            pendingRaisedFrames = 0;
        }
        if (++pendingRaisedFrames >= FRAMES_TO_CONFIRM_TIP) {
            raised = observedRaised;
            pendingRaised = null;
            pendingRaisedFrames = 0;
        }
    }

    private void updateCorrection(double measuredX, double measuredY, double[] prior, int percentFound) {
        double impliedX = measuredX - prior[0];
        double impliedY = measuredY - prior[1];
        if (!hasCorrection) {
            correctionX = impliedX;
            correctionY = impliedY;
            hasCorrection = true;
            return;
        }
        double dx = impliedX - correctionX;
        double dy = impliedY - correctionY;
        if (Math.hypot(dx, dy) > OUTLIER_DISTANCE) {
            if (++outlierFrames < OUTLIER_FRAMES_TO_RESET) return;
            correctionX = impliedX;
            correctionY = impliedY;
            outlierFrames = 0;
            return;
        }
        outlierFrames = 0;
        // Partially occluded clusters give noisier poses, so trust them less.
        double gain = FILTER_GAIN * Math.max(0.25, percentFound / 100.0);
        correctionX += gain * dx;
        correctionY += gain * dy;
    }

    /**
     * False: the camera's correction is left out of {@link #aimPoint()}, so the turret aims from odometry alone (the
     * camera still sees which CELL is up and answers TIP checks). Auto turns it off (AutoBlocks.CAMERA_CORRECTS).
     */
    public boolean cameraAims = true;
    /**
     * With {@link #cameraAims} off, added to the aim point instead of the camera's correction (field inches): auto puts
     * the HIVE where it really is in the robot's own coordinates (FieldPoses.HIVE_CENTER_X / Y, measured from where it
     * started), since without the camera nothing else moves the aim onto the real HIVE. The camera's correction is
     * still measured against TurretConstants.FIELD_CENTER_X / Y, as TeleOp (MatchState) takes it.
     */
    public double centerShiftX = 0, centerShiftY = 0;

    /** Where a CELL opening should be in Pedro field coordinates, ignoring odometry error. */
    double[] priorPosition(Cell cell, boolean isRaised) {
        double far = Math.toRadians(FAR_WALL_DIRECTION_DEG);
        double farX = Math.cos(far), farY = Math.sin(far);
        // Facing the field from the audience, blue is on the right: rotate "far" by -90 degrees.
        double blueX = farY, blueY = -farX;
        double side = alliance == Alliance.BLUE ? 1 : -1;
        double end = cell == Cell.SCORING ? 1 : -1;
        double reach = isRaised ? RAISED_CELL_REACH : LOWERED_CELL_REACH;
        return new double[]{
                FIELD_CENTER_X + side * HIVE_SIDE_OFFSET * blueX + end * reach * farX,
                FIELD_CENTER_Y + side * HIVE_SIDE_OFFSET * blueY + end * reach * farY
        };
    }

    /** Field position (x, y) of the raised CELL's opening center, including the camera correction ({@link #cameraAims}). */
    public double[] aimPoint() {
        double[] p = priorPosition(raised, true);
        return cameraAims ? new double[]{p[0] + correctionX, p[1] + correctionY}
                : new double[]{p[0] + centerShiftX, p[1] + centerShiftY};
    }

    public double aimHeight() {
        return RAISED_CELL_HEIGHT;
    }

    public Cell raisedCell() {
        return raised;
    }

    /** False until the camera has seen one of our CELLs; until then the aim point is pure odometry + prior. */
    public boolean hasSeenHive() {
        return raisedConfirmedByCamera;
    }

    public double secondsSinceSeen() {
        return lastSeenNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - lastSeenNanos) / 1e9;
    }

    /**
     * Hands part of the correction over to the robot pose: returns the field shift {dx, dy} the pose should get
     * (at most {@code maxStep} inches) and removes it from the correction, so the aim point stays where it was.
     * Null if the pose should not move ({@link TurretConstants#CORRECT_POSE} off, nothing measured yet, or a
     * correction over {@link TurretConstants#MAX_POSE_CORRECTION_IN}).
     */
    double[] takePoseCorrection(double maxStep) {
        if (!CORRECT_POSE || !hasCorrection || maxStep <= 0) return null;
        double size = Math.hypot(correctionX, correctionY);
        if (size < 1e-3 || size > MAX_POSE_CORRECTION_IN) return null;
        double scale = Math.min(1.0, maxStep / size);
        double stepX = correctionX * scale, stepY = correctionY * scale;
        correctionX -= stepX;
        correctionY -= stepY;
        // A CELL that looks too far +X means odometry reads too far +X, so the pose moves the other way.
        return new double[]{-stepX, -stepY};
    }

    /**
     * Filtered (measured - expected) CELL position that has not been moved into the robot pose yet. With pose
     * correction on ({@code Turret.correctPose}) this shrinks toward 0 as the pose absorbs it; odometry error is
     * roughly this plus what the pose has already absorbed.
     */
    public double[] correction() {
        return new double[]{correctionX, correctionY};
    }

    public Cell lastSeenCell() {
        return lastSeenCell;
    }

    public double lastSeenHeight() {
        return lastSeenHeight;
    }

    public int lastPercentFound() {
        return lastPercentFound;
    }

    /**
     * For testing without a turret or drivetrain: process new frames as if the robot sat still at {@code pose}
     * with the turret at {@code turretDegrees}. Uses the robot's camera mount (CAMERA_* in TurretConstants).
     */
    public void updateStationary(Pose pose, double turretDegrees) {
        if (stationaryHistory == null) stationaryHistory = new PoseHistory(8);
        stationaryHistory.add(System.nanoTime(), pose, Math.toRadians(turretDegrees));
        update(stationaryHistory);
    }

    /** Every detection (any tag or cluster, any alliance) from the most recent processed frame. */
    public List<AprilTagDetection> latestDetections() {
        return latestDetections;
    }

    public void setDecimation(float decimation) {
        processor.setDecimation(decimation);
    }

    public VisionPortal portal() {
        return portal;
    }

    public VisionPortal.CameraState cameraState() {
        return portal.getCameraState();
    }

    public void close() {
        if (PANELS_STREAM_FPS > 0) PanelsCameraStream.INSTANCE.stopStream();
        portal.close();
    }

    /**
     * {@link #close()} on its own thread, so an OpMode's stop() returns at once (Robot.stop): closing the portal while
     * the camera is busy can take longer than the 900 ms the SDK allows stop(), which restarts the app. Any error is
     * logged, not thrown.
     */
    public void closeInBackground() {
        Thread t = new Thread(() -> {
            try { close(); } catch (Throwable e) { com.qualcomm.robotcore.util.RobotLog.ee("HiveTracker", e, "camera close"); }
        }, "HiveTracker close");
        t.setDaemon(true);
        t.start();
    }

    private Cell cellFromName(String clusterName) {
        if (!alliance.ownsCluster(clusterName)) return null;
        if (clusterName.endsWith("SCORING")) return Cell.SCORING;
        if (clusterName.endsWith("AUDIENCE")) return Cell.AUDIENCE;
        return null;
    }

    private static Cell other(Cell cell) {
        return cell == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
    }

    /** The frame timestamp should be System.nanoTime(); fall back to a fixed latency if it looks wrong. */
    private static long frameTime(long frameNanos) {
        long now = System.nanoTime();
        long age = now - frameNanos;
        if (frameNanos == 0 || age < 0 || age > 500_000_000L) {
            return now - (long) (DEFAULT_CAMERA_LATENCY_SEC * 1e9);
        }
        return frameNanos;
    }
}
