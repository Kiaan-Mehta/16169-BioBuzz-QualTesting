package org.firstinspires.ftc.teamcode.subsystems.pollen;

import static org.firstinspires.ftc.teamcode.subsystems.pollen.PollenConstants.*;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.subsystems.turret.PoseHistory;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Finds POLLEN on the floor with the front camera. Other teams put yellow on their robots to fool cameras, so a
 * yellow blob only counts after five stages:
 * <ol>
 *   <li>yellow, round, and below the floor line (camera thread, {@link PollenProcessor});</li>
 *   <li>the right size for the floor distance its position implies (camera thread);</li>
 *   <li>up close, the ball's holes are visible (camera thread);</li>
 *   <li>its field position stays put for a few frames (here);</li>
 *   <li>it is inside the field walls and not inside a HIVE (here).</li>
 * </ol>
 * Positions come from projecting the blob center onto the floor through the camera's mounting geometry (a ball's
 * center sits at a known height), combined with the robot pose when the frame was captured. POLLEN that is not
 * on the floor (e.g. on a FLOWER) is rejected by design. Lens distortion is ignored.
 *
 * Used by the TeleOp assist (turn toward it) and by {@link PollenCommands#collectNearest} in auto.
 */
public class PollenTracker {
    /** Why a candidate was or wasn't accepted. The number is the stage that decided. */
    public enum Verdict {
        ACCEPTED("POLLEN"),
        CONFIRMING("4: not still yet"),
        AREA("1: area"),
        ROUNDNESS("1: not round"),
        ABOVE_FLOOR("1: above floor"),
        TOO_FAR("1: too far"),
        SIZE("2: wrong size"),
        HOLES("3: no holes"),
        OUTSIDE_FIELD("5: outside field"),
        IN_HIVE("5: in a HIVE");

        public final String label;

        Verdict(String label) {
            this.label = label;
        }
    }

    /** One yellow blob from one frame, with what each stage found. */
    public static final class Candidate {
        /** Blob circle in image pixels. */
        public final double u, v, radiusPx;
        public final int areaPx;
        public final double circularity;
        /** Ball center ahead of / left of the robot center at capture time, NaN if it can't be on the floor. */
        public final double forward, left;
        /** Measured / expected diameter (NaN if not checked). */
        public final double sizeRatio;
        /** Holes found (-1 if not checked: too far, or rejected earlier). */
        public final int holes;
        /** Calibration only: holes found at each level of the darkness sweep (null if not measured). */
        public final int[] holesByDarkness;
        /** Stage 1-3 result, null if all passed. */
        final Verdict imageVerdict;
        /** Final result, set once stages 4-5 have run. */
        Verdict verdict;
        double fieldX = Double.NaN, fieldY = Double.NaN;

        Candidate(double u, double v, double radiusPx, int areaPx, double circularity, double[] floor,
                  double sizeRatio, int holes, int[] holesByDarkness, Verdict imageVerdict) {
            this.u = u;
            this.v = v;
            this.radiusPx = radiusPx;
            this.areaPx = areaPx;
            this.circularity = circularity;
            this.forward = floor == null ? Double.NaN : floor[0];
            this.left = floor == null ? Double.NaN : floor[1];
            this.sizeRatio = sizeRatio;
            this.holes = holes;
            this.holesByDarkness = holesByDarkness;
            this.imageVerdict = imageVerdict;
            this.verdict = imageVerdict;
        }

        public Verdict verdict() {
            return verdict;
        }

        /** Stage 1-3 result, null if all passed. */
        public Verdict imageVerdict() {
            return imageVerdict;
        }
    }

    /** Calibration: Y, Cr and Cb histograms (0-255) of the pixels inside the sample circle, from one frame. */
    public static final class ColorSample {
        public final long frameId;
        /** [channel][value]: channel 0 = Y, 1 = Cr, 2 = Cb. */
        public final int[][] histograms;
        public final int count;

        ColorSample(long frameId, int[][] histograms, int count) {
            this.frameId = frameId;
            this.histograms = histograms;
            this.count = count;
        }

        /** Value below which this share (0..1) of the pixels fall, in one channel. */
        public int percentile(int channel, double share) {
            return percentile(histograms[channel], count, share);
        }

        public static int percentile(int[] histogram, int count, double share) {
            if (count == 0) return 0;
            int seen = 0;
            for (int value = 0; value < 256; value++) {
                seen += histogram[value];
                if (seen >= share * count) return value;
            }
            return 255;
        }

        /** Share of pixels (0..1) whose brightness (Y) is at least this. */
        public double shareAtOrAbove(int y) {
            if (count == 0) return 0;
            int n = 0;
            for (int value = y; value < 256; value++) n += histograms[0][value];
            return (double) n / count;
        }
    }

    /** One POLLEN position, relative to the robot's current pose. */
    public static final class Sighting {
        /** Ball center ahead of / left of the robot center. */
        public final double forward, left;
        /** Horizontal distance from the robot center and bearing (radians, + = left of straight ahead). */
        public final double range, bearing;
        /** Ball center on the field (Pedro coordinates). */
        public final double fieldX, fieldY;

        Sighting(double fieldX, double fieldY, Pose pose) {
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            double dx = fieldX - pose.x(), dy = fieldY - pose.y();
            double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
            this.forward = dx * cos + dy * sin;
            this.left = -dx * sin + dy * cos;
            this.range = Math.hypot(forward, left);
            this.bearing = Math.atan2(left, forward);
        }
    }

    /** A spot on the field where candidates keep appearing (stage 4). */
    private static final class Track {
        double anchorX, anchorY;
        double x, y;
        int frames = 1;
        long lastSeenNanos;

        Track(double x, double y, long now) {
            this.anchorX = this.x = x;
            this.anchorY = this.y = y;
            this.lastSeenNanos = now;
        }

        boolean confirmed() {
            return frames >= STILL_FRAMES;
        }
    }

    private final PollenProcessor processor;
    private final VisionPortal portal;
    private final PoseHistory history = new PoseHistory(32);
    private final List<Track> tracks = new ArrayList<>();
    /** Confirmed POLLEN in the latest camera frame, and when that frame was handled (for {@link #sightings}). */
    private List<Sighting> frameSightings = new ArrayList<>();
    private long frameHandledNanos = 0;
    private long lastFrameId = 0;
    private List<Candidate> candidates = Collections.emptyList();
    private Sighting nearest = null;

    // Camera settings (EXPOSURE_MS / GAIN) as last applied; the camera starts on auto exposure.
    private double appliedExposureMs = 0;
    private int appliedGain = -1;
    private long manualModeNanos = 0;
    private long settingsFrameId = 0;

    /** @param liveViewContainerId 0 for no preview, -1 for the normal preview, or a multi-portal view id. */
    public PollenTracker(HardwareMap hardwareMap, int liveViewContainerId) {
        processor = new PollenProcessor();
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
    }

    /** Run stages 4-5 on any new camera frame and pick the nearest POLLEN. Call once per loop. */
    public void update(Pose pose) {
        long now = System.nanoTime();
        history.add(now, pose, 0);
        applyCameraSettings(now);

        PollenProcessor.Frame frame = processor.latest();
        if (frame != null && frame.id != lastFrameId) {
            lastFrameId = frame.id;
            handleFrame(frame, now);
        }

        Track best = null;
        double bestRange = Double.POSITIVE_INFINITY;
        for (Iterator<Track> it = tracks.iterator(); it.hasNext(); ) {
            Track t = it.next();
            if ((now - t.lastSeenNanos) / 1e9 > LOST_AFTER_SEC) {
                it.remove();
                continue;
            }
            double range = Math.hypot(t.x - pose.x(), t.y - pose.y());
            if (t.confirmed() && range < bestRange) {
                best = t;
                bestRange = range;
            }
        }
        nearest = best == null ? null : new Sighting(best.x, best.y, pose);
    }

    /**
     * The robot pose was just corrected by (dx, dy) (turret camera, {@code Turret.correctPose}): move the stored
     * poses and the ball tracks with it so frames captured before the correction still line up. Call before
     * {@link #update}.
     */
    public void shiftField(double dx, double dy) {
        history.shift(dx, dy);
        for (Track t : tracks) {
            t.anchorX += dx;
            t.anchorY += dy;
            t.x += dx;
            t.y += dy;
        }
    }

    private void handleFrame(PollenProcessor.Frame frame, long now) {
        Pose then = history.at(frameTime(frame.captureNanos, now)).pose;
        List<Track> matchedThisFrame = new ArrayList<>();
        for (Candidate c : frame.candidates) {
            if (c.imageVerdict != null) continue;
            double cos = Math.cos(then.heading()), sin = Math.sin(then.heading());
            c.fieldX = then.x() + c.forward * cos - c.left * sin;
            c.fieldY = then.y() + c.forward * sin + c.left * cos;

            if (!insideField(c.fieldX, c.fieldY)) {
                c.verdict = Verdict.OUTSIDE_FIELD;
                continue;
            }
            if (insideHive(c.fieldX, c.fieldY)) {
                c.verdict = Verdict.IN_HIVE;
                continue;
            }

            Track track = null;
            double bestDistance = STILL_RADIUS_IN;
            for (Track t : tracks) {
                double d = Math.hypot(c.fieldX - t.anchorX, c.fieldY - t.anchorY);
                if (d <= bestDistance && !matchedThisFrame.contains(t)) {
                    track = t;
                    bestDistance = d;
                }
            }
            if (track == null) {
                track = new Track(c.fieldX, c.fieldY, now);
                tracks.add(track);
            } else {
                track.frames++;
                track.x = c.fieldX;
                track.y = c.fieldY;
                track.lastSeenNanos = now;
            }
            matchedThisFrame.add(track);
            c.verdict = track.confirmed() ? Verdict.ACCEPTED : Verdict.CONFIRMING;
        }
        List<Sighting> seen = new ArrayList<>();
        for (Track t : matchedThisFrame) if (t.confirmed()) seen.add(new Sighting(t.x, t.y, then));
        frameSightings = seen;
        frameHandledNanos = now;
        candidates = frame.candidates;
    }

    private static boolean insideField(double x, double y) {
        return x >= FIELD_MARGIN_IN && x <= FIELD_SIZE - FIELD_MARGIN_IN
                && y >= FIELD_MARGIN_IN && y <= FIELD_SIZE - FIELD_MARGIN_IN;
    }

    /** Within HIVE_KEEPOUT_RADIUS of either HIVE center (same HIVE geometry as the turret uses). */
    private static boolean insideHive(double x, double y) {
        if (HIVE_KEEPOUT_RADIUS <= 0) return false;
        double far = Math.toRadians(TurretConstants.FAR_WALL_DIRECTION_DEG);
        // Facing the field from the audience, blue is on the right: "far" rotated by -90 degrees.
        double blueX = Math.sin(far), blueY = -Math.cos(far);
        for (int side = -1; side <= 1; side += 2) {
            double hx = TurretConstants.FIELD_CENTER_X + side * TurretConstants.HIVE_SIDE_OFFSET * blueX;
            double hy = TurretConstants.FIELD_CENTER_Y + side * TurretConstants.HIVE_SIDE_OFFSET * blueY;
            if (Math.hypot(x - hx, y - hy) <= HIVE_KEEPOUT_RADIUS) return true;
        }
        return false;
    }

    private static long frameTime(long frameNanos, long now) {
        long age = now - frameNanos;
        if (frameNanos == 0 || age < 0 || age > 500_000_000L) {
            return now - (long) (CAMERA_LATENCY_SEC * 1e9);
        }
        return frameNanos;
    }

    /**
     * Robot-frame {forward, left, depth} of a ball whose center is at pixel (u, v), where depth is the distance
     * along the camera's optical axis. Null if that pixel looks at or above the height of a ball center (it can't
     * be POLLEN on the floor).
     */
    public static double[] project(double u, double v) {
        return project(u, v, CAMERA_PITCH_DEG, CAMERA_HEIGHT, CAMERA_FORWARD, CAMERA_LEFT);
    }

    /** {@link #project(double, double)} for a camera mounted at this pitch, height, forward and left offset. */
    public static double[] project(double u, double v, double pitchDeg, double cameraHeight, double cameraForward,
                                   double cameraLeft) {
        double x = (u - CX) / FX;   // right in the image
        double y = (v - CY) / FY;   // down in the image
        double pitch = Math.toRadians(pitchDeg);
        // Ray through the pixel, in the robot frame (forward, left, up), scaled so its optical-axis part is 1.
        double rayForward = Math.cos(pitch) + y * Math.sin(pitch);
        double rayLeft = -x;
        double rayUp = Math.sin(pitch) - y * Math.cos(pitch);
        double drop = POLLEN_DIAMETER / 2 - cameraHeight;
        if (rayUp >= -1e-6 || drop >= 0) return null;
        double t = drop / rayUp;
        return new double[]{cameraForward + t * rayForward, cameraLeft + t * rayLeft, t};
    }

    /**
     * Every confirmed POLLEN in the latest camera frame, not just the nearest (auto's PollenMap counts with these).
     * Unlike {@link #nearest}, a ball drops out of this list in the first frame that doesn't see it, not
     * LOST_AFTER_SEC later; empty if no frame came in for LOST_AFTER_SEC.
     */
    public List<Sighting> sightings() {
        if ((System.nanoTime() - frameHandledNanos) / 1e9 > LOST_AFTER_SEC) return new ArrayList<>();
        return new ArrayList<>(frameSightings);
    }

    public boolean hasTarget() {
        return nearest != null;
    }

    /** The nearest accepted POLLEN, relative to the pose last passed to {@link #update}, or null. */
    public Sighting nearest() {
        return nearest;
    }

    /** Every candidate from the most recent frame, with its verdict (for tuning). */
    public List<Candidate> candidates() {
        return candidates;
    }

    public VisionPortal portal() {
        return portal;
    }

    /**
     * Apply EXPOSURE_MS / GAIN whenever they change (Panels edits, calibration). Switching to manual mode needs a
     * moment before the camera takes an exposure value, so that waits a loop or two instead of sleeping.
     */
    private void applyCameraSettings(long now) {
        if (EXPOSURE_MS == appliedExposureMs && GAIN == appliedGain) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null) {
            markApplied();
            return;
        }
        if (EXPOSURE_MS <= 0) {
            if (appliedExposureMs > 0) {
                // Back to auto (webcams call it aperture priority).
                if (exposure.isModeSupported(ExposureControl.Mode.AperturePriority)) {
                    exposure.setMode(ExposureControl.Mode.AperturePriority);
                } else if (exposure.isModeSupported(ExposureControl.Mode.Auto)) {
                    exposure.setMode(ExposureControl.Mode.Auto);
                }
            }
        } else {
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
                manualModeNanos = now;
                return;
            }
            if (now - manualModeNanos < 50_000_000L) return;
            exposure.setExposure(Math.round(EXPOSURE_MS * 1000), TimeUnit.MICROSECONDS);
        }
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (gain != null && GAIN >= 0) gain.setGain(GAIN);
        markApplied();
    }

    private void markApplied() {
        appliedExposureMs = EXPOSURE_MS;
        appliedGain = GAIN;
        PollenProcessor.Frame frame = processor.latest();
        settingsFrameId = frame == null ? 0 : frame.id;
    }

    // ---------------- Calibration hooks (POLLEN Calibration) ----------------

    /** True once the current EXPOSURE_MS / GAIN have been sent to the camera. */
    public boolean cameraSettingsApplied() {
        return EXPOSURE_MS == appliedExposureMs && GAIN == appliedGain;
    }

    /** Id of the newest processed frame when the camera settings were last applied. */
    public long cameraSettingsFrameId() {
        return settingsFrameId;
    }

    /** Id of the newest processed frame (0 before the first). Ids count up by one per frame. */
    public long latestFrameId() {
        PollenProcessor.Frame frame = processor.latest();
        return frame == null ? 0 : frame.id;
    }

    /** Id of the frame that {@link #candidates()} came from. */
    public long candidatesFrameId() {
        return lastFrameId;
    }

    /** {min, max} manual exposure the camera allows, in ms, or null if it has no exposure control (yet). */
    public double[] exposureRangeMs() {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return null;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null) return null;
        return new double[]{exposure.getMinExposure(TimeUnit.MICROSECONDS) / 1000.0,
                exposure.getMaxExposure(TimeUnit.MICROSECONDS) / 1000.0};
    }

    /**
     * Calibration mode: search the whole image, measure every check on every candidate, and count holes out to
     * holeRange at each darkness level. Null turns it off.
     */
    public void setCalibrationMode(double[] darknessSweep, double holeRange) {
        processor.sweepHoleRange = holeRange;
        processor.darknessSweep = darknessSweep == null ? null : darknessSweep.clone();
        processor.fullFrame = darknessSweep != null;
    }

    /** Sample colors inside this circle {u, v, radius} every frame (null = stop). Drawn white on the stream. */
    public void setColorSampleCircle(double[] circle) {
        processor.sampleCircle = circle == null ? null : circle.clone();
    }

    /** The newest color sample, or null. */
    public ColorSample colorSample() {
        return processor.latestSample();
    }

    public void close() {
        portal.close();
    }

    public void addTelemetry(Telemetry telemetry) {
        int accepted = 0;
        for (Candidate c : candidates) if (c.verdict == Verdict.ACCEPTED) accepted++;
        Sighting s = nearest();
        if (s == null) {
            telemetry.addData("POLLEN", "none, %d yellow candidates (%s)", candidates.size(), portal.getCameraState());
        } else {
            telemetry.addData("POLLEN", "%d of %d candidates, nearest %.1f in at %.0f deg, field (%.1f, %.1f)",
                    accepted, candidates.size(), s.range, Math.toDegrees(s.bearing), s.fieldX, s.fieldY);
        }
    }
}
