package org.firstinspires.ftc.teamcode.subsystems.pollen;

import static org.firstinspires.ftc.teamcode.subsystems.pollen.PollenConstants.*;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.Candidate;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.ColorSample;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.Verdict;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * POLLEN stages 1-3, run on the camera thread because the hole check needs the image:
 *  1. yellow blobs (SDK {@link ColorBlobLocatorProcessor}) below the floor line, of plausible area and roundness;
 *  2. blob size matches a ball at the floor distance its position implies;
 *  3. up close, darker round spots (the holes) inside the blob.
 * Stages 4-5 need the robot pose and run in {@link PollenTracker#update}.
 *
 * The blob finder is rebuilt whenever COLOR_MIN/MAX or the search area change (Panels edits, calibration), so
 * those take effect live. For POLLEN Calibration it can also search the whole image, measure every check on
 * every candidate (instead of stopping at the first failure) and sample the colors inside a circle.
 *
 * On the camera stream: cyan box = search area, green circle = passed stages 1-3, red circle + label = rejected
 * (the label names the stage), white circle = the color-sample area while calibrating.
 */
final class PollenProcessor implements VisionProcessor {
    /** One processed camera frame. */
    static final class Frame {
        final long id;
        final long captureNanos;
        final List<Candidate> candidates;

        Frame(long id, long captureNanos, List<Candidate> candidates) {
            this.id = id;
            this.captureNanos = captureNanos;
            this.candidates = candidates;
        }
    }

    /** What onDrawFrame gets for each frame: the blob finder that made it, its context, and our candidates. */
    private static final class DrawContext {
        final ColorBlobLocatorProcessor blobs;
        final Object blobContext;
        final List<Candidate> candidates;
        final double[] sampleCircle;

        DrawContext(ColorBlobLocatorProcessor blobs, Object blobContext, List<Candidate> candidates,
                    double[] sampleCircle) {
            this.blobs = blobs;
            this.blobContext = blobContext;
            this.candidates = candidates;
            this.sampleCircle = sampleCircle;
        }
    }

    private ColorBlobLocatorProcessor blobs;
    private double[] blobKey;
    private int width = CAMERA_WIDTH, height = CAMERA_HEIGHT_PX;
    private CameraCalibration calibration;
    /** True once the portal has called init. The calibration it passes may be null (no lens data), so track this. */
    private boolean initialized = false;

    private volatile Frame latest = null;
    private long nextId = 1;
    private Paint passPaint, rejectPaint, samplePaint, textPaint;

    // ---- Calibration (set from the OpMode thread, read on the camera thread) ----
    /** Search the whole image instead of below the floor line. */
    volatile boolean fullFrame = false;
    /** Non-null: measure every check on every candidate and count holes at each of these darkness levels. */
    volatile double[] darknessSweep = null;
    /** With darknessSweep: count holes on candidates up to this far away. */
    volatile double sweepHoleRange = 60;
    /** Non-null: {u, v, radius} of a circle to sample colors in, every frame. */
    volatile double[] sampleCircle = null;
    private volatile ColorSample latestSample = null;

    PollenProcessor() {
        rebuildIfChanged();
    }

    /** Rebuild the SDK blob finder if the color range or search area changed. Camera thread (and constructor). */
    private void rebuildIfChanged() {
        int roiTop = fullFrame ? 0 : floorLineRow();
        double[] key = {COLOR_MIN[0], COLOR_MIN[1], COLOR_MIN[2], COLOR_MAX[0], COLOR_MAX[1], COLOR_MAX[2], roiTop};
        if (blobs != null && Arrays.equals(key, blobKey)) return;
        blobKey = key;
        blobs = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(colorRange())
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asImageCoordinates(0, roiTop, CAMERA_WIDTH, CAMERA_HEIGHT_PX))
                .setDrawContours(false)
                .setBoxFitColor(0)
                .setCircleFitColor(0)
                .setRoiColor(Color.CYAN)
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
        // A rebuilt blob finder needs init too: that's where it sets its search area. Without it, it finds nothing.
        if (initialized) blobs.init(width, height, calibration);
    }

    static ColorRange colorRange() {
        return new ColorRange(ColorSpace.YCrCb,
                new Scalar(COLOR_MIN[0], COLOR_MIN[1], COLOR_MIN[2]),
                new Scalar(COLOR_MAX[0], COLOR_MAX[1], COLOR_MAX[2]));
    }

    /**
     * Top image row of the search area: where the top of a ball MAX_RANGE straight ahead appears, minus
     * ROI_MARGIN_PX. A ball on the floor any closer appears lower in the image.
     */
    static int floorLineRow() {
        double elevation = Math.atan2(POLLEN_DIAMETER - CAMERA_HEIGHT, MAX_RANGE - CAMERA_FORWARD);
        double belowAxis = Math.toRadians(CAMERA_PITCH_DEG) - elevation;
        int row = (int) Math.floor(CY + FY * Math.tan(belowAxis)) - ROI_MARGIN_PX;
        return Math.max(0, Math.min(row, CAMERA_HEIGHT_PX - 20));
    }

    /** The most recent processed frame, or null before the first one. */
    Frame latest() {
        return latest;
    }

    /** The most recent color sample (only while {@link #sampleCircle} is set), or null. */
    ColorSample latestSample() {
        return latestSample;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        this.width = width;
        this.height = height;
        this.calibration = calibration;
        initialized = true;
        blobs.init(width, height, calibration);
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        rebuildIfChanged();
        ColorBlobLocatorProcessor blobs = this.blobs;
        Object blobContext = blobs.processFrame(frame, captureTimeNanos);
        double[] sweep = darknessSweep;
        List<Candidate> candidates = new ArrayList<>();
        for (ColorBlobLocatorProcessor.Blob blob : blobs.getBlobs()) {
            // Tiny specks aren't worth listing; real rejections start at a quarter of MIN_AREA_PX.
            if (blob.getContourArea() < MIN_AREA_PX / 4) continue;
            candidates.add(evaluate(frame, blob, sweep, sweepHoleRange));
        }
        candidates = Collections.unmodifiableList(candidates);
        long id = nextId++;
        latest = new Frame(id, captureTimeNanos, candidates);

        double[] circle = sampleCircle;
        latestSample = circle == null ? null : sampleColors(frame, circle, id);
        return new DrawContext(blobs, blobContext, candidates, circle);
    }

    /**
     * Run stages 1-3 on one blob. Normally this stops at the first failed check. With a darkness sweep
     * (calibration) every check is measured, so the calibration sees how real balls and decoys score on each;
     * holes are then counted out to sweepHoleRange at every sweep level.
     */
    private static Candidate evaluate(Mat frame, ColorBlobLocatorProcessor.Blob blob, double[] sweep,
                                      double sweepHoleRange) {
        boolean measureAll = sweep != null;
        Circle circle = blob.getCircle();
        double u = circle.getX(), v = circle.getY(), radius = circle.getRadius();
        int area = blob.getContourArea();
        double circularity = blob.getCircularity();

        Verdict verdict = null;
        if (area < MIN_AREA_PX || area > MAX_AREA_PX) verdict = Verdict.AREA;
        else if (circularity < MIN_CIRCULARITY) verdict = Verdict.ROUNDNESS;
        if (verdict != null && !measureAll) {
            return new Candidate(u, v, radius, area, circularity, null, Double.NaN, -1, null, verdict);
        }

        double[] floor = PollenTracker.project(u, v);
        if (floor == null) {
            return new Candidate(u, v, radius, area, circularity, null, Double.NaN, -1, null,
                    verdict != null ? verdict : Verdict.ABOVE_FLOOR);
        }
        double range = Math.hypot(floor[0], floor[1]);
        if (verdict == null && range > MAX_RANGE) verdict = Verdict.TOO_FAR;
        if (verdict != null && !measureAll) {
            return new Candidate(u, v, radius, area, circularity, floor, Double.NaN, -1, null, verdict);
        }

        // A ball at depth z (along the optical axis) is about FX * diameter / z pixels across.
        double sizeRatio = 2 * radius / (FX * POLLEN_DIAMETER / floor[2]);
        if (verdict == null && Math.abs(sizeRatio - 1) > SIZE_TOLERANCE) verdict = Verdict.SIZE;
        if (verdict != null && !measureAll) {
            return new Candidate(u, v, radius, area, circularity, floor, sizeRatio, -1, null, verdict);
        }

        int holes = -1;
        int[] holesByDarkness = null;
        if (measureAll) {
            if (range <= sweepHoleRange) {
                double[] levels = Arrays.copyOf(sweep, sweep.length + 1);
                levels[sweep.length] = HOLE_DARKNESS;
                int[] counts = countHoles(frame, u, v, radius, levels);
                holesByDarkness = Arrays.copyOf(counts, sweep.length);
                if (range <= HOLE_CHECK_RANGE_IN) holes = counts[sweep.length];
            }
        } else if (range <= HOLE_CHECK_RANGE_IN) {
            holes = countHoles(frame, u, v, radius, new double[]{HOLE_DARKNESS})[0];
        }
        if (verdict == null && holes >= 0 && holes < MIN_HOLES) verdict = Verdict.HOLES;
        return new Candidate(u, v, radius, area, circularity, floor, sizeRatio, holes, holesByDarkness, verdict);
    }

    /**
     * Number of dark, hole-sized spots inside the ball, at each darkness level (a spot is dark if it is below
     * level * the ball's median brightness). The ball is yellow inside too, so a hole shows as a patch noticeably
     * darker than the ball's typical brightness, not as a different color. Patches much bigger than a hole (the
     * shaded underside) or much smaller (noise) don't count.
     */
    static int[] countHoles(Mat rgb, double cx, double cy, double radius, double[] darknessLevels) {
        int[] result = new int[darknessLevels.length];
        double inner = HOLE_SEARCH_FRACTION * radius;
        int left = (int) Math.max(0, Math.floor(cx - inner));
        int top = (int) Math.max(0, Math.floor(cy - inner));
        int right = (int) Math.min(rgb.cols(), Math.ceil(cx + inner));
        int bottom = (int) Math.min(rgb.rows(), Math.ceil(cy + inner));
        int w = right - left, h = bottom - top;
        if (w < 8 || h < 8) return result;

        Mat gray = new Mat();
        Mat mask = new Mat(h, w, CvType.CV_8UC1);
        Mat labels = new Mat(), stats = new Mat(), centroids = new Mat();
        try {
            Mat sub = rgb.submat(new Rect(left, top, w, h));
            Imgproc.cvtColor(sub, gray, Imgproc.COLOR_RGB2GRAY);
            sub.release();
            byte[] pixels = new byte[w * h];
            gray.get(0, 0, pixels);

            // Median brightness inside the search disc.
            boolean[] inDisc = new boolean[w * h];
            int[] histogram = new int[256];
            int count = 0;
            double inner2 = inner * inner;
            for (int y = 0; y < h; y++) {
                double dy = top + y + 0.5 - cy;
                for (int x = 0; x < w; x++) {
                    double dx = left + x + 0.5 - cx;
                    if (dx * dx + dy * dy <= inner2) {
                        inDisc[y * w + x] = true;
                        histogram[pixels[y * w + x] & 0xFF]++;
                        count++;
                    }
                }
            }
            if (count == 0) return result;
            int median = 0;
            for (int seen = 0; median < 255; median++) {
                seen += histogram[median];
                if (seen * 2 >= count) break;
            }

            double holeArea = Math.PI * Math.pow(HOLE_RADIUS_RATIO * radius, 2);
            double minArea = Math.max(4, 0.2 * holeArea), maxArea = 2.5 * holeArea;
            byte[] dark = new byte[w * h];
            for (int level = 0; level < darknessLevels.length; level++) {
                double threshold = darknessLevels[level] * median;
                for (int i = 0; i < dark.length; i++) {
                    dark[i] = inDisc[i] && (pixels[i] & 0xFF) < threshold ? (byte) 255 : 0;
                }
                mask.put(0, 0, dark);
                int n = Imgproc.connectedComponentsWithStats(mask, labels, stats, centroids, 8, CvType.CV_32S);
                int holes = 0;
                for (int i = 1; i < n; i++) {   // label 0 is the background
                    double a = stats.get(i, Imgproc.CC_STAT_AREA)[0];
                    if (a >= minArea && a <= maxArea) holes++;
                }
                result[level] = holes;
            }
            return result;
        } finally {
            gray.release();
            mask.release();
            labels.release();
            stats.release();
            centroids.release();
        }
    }

    /** Y, Cr and Cb histograms of the pixels inside a circle {u, v, radius}. */
    private static ColorSample sampleColors(Mat rgb, double[] circle, long frameId) {
        double cx = circle[0], cy = circle[1], r = circle[2];
        int left = (int) Math.max(0, Math.floor(cx - r));
        int top = (int) Math.max(0, Math.floor(cy - r));
        int right = (int) Math.min(rgb.cols(), Math.ceil(cx + r));
        int bottom = (int) Math.min(rgb.rows(), Math.ceil(cy + r));
        int w = right - left, h = bottom - top;
        int[][] histograms = new int[3][256];
        if (w < 1 || h < 1) return new ColorSample(frameId, histograms, 0);

        Mat ycrcb = new Mat();
        try {
            Mat sub = rgb.submat(new Rect(left, top, w, h));
            Imgproc.cvtColor(sub, ycrcb, Imgproc.COLOR_RGB2YCrCb);
            sub.release();
            byte[] pixels = new byte[w * h * 3];
            ycrcb.get(0, 0, pixels);
            int count = 0;
            double r2 = r * r;
            for (int y = 0; y < h; y++) {
                double dy = top + y + 0.5 - cy;
                for (int x = 0; x < w; x++) {
                    double dx = left + x + 0.5 - cx;
                    if (dx * dx + dy * dy > r2) continue;
                    int i = (y * w + x) * 3;
                    histograms[0][pixels[i] & 0xFF]++;
                    histograms[1][pixels[i + 1] & 0xFF]++;
                    histograms[2][pixels[i + 2] & 0xFF]++;
                    count++;
                }
            }
            return new ColorSample(frameId, histograms, count);
        } finally {
            ycrcb.release();
        }
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx,
                            float scaleCanvasDensity, Object userContext) {
        if (!(userContext instanceof DrawContext)) return;
        DrawContext context = (DrawContext) userContext;
        context.blobs.onDrawFrame(canvas, onscreenWidth, onscreenHeight, scaleBmpPxToCanvasPx, scaleCanvasDensity,
                context.blobContext);

        if (passPaint == null) {
            passPaint = stroke(Color.GREEN, scaleCanvasDensity);
            rejectPaint = stroke(Color.RED, scaleCanvasDensity);
            samplePaint = stroke(Color.WHITE, scaleCanvasDensity);
            textPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
            textPaint.setColor(Color.WHITE);
            textPaint.setTextSize(14 * scaleCanvasDensity);
        }
        float s = scaleBmpPxToCanvasPx;
        for (Candidate c : context.candidates) {
            boolean passed = c.imageVerdict == null;
            float x = (float) c.u * s, y = (float) c.v * s, r = (float) c.radiusPx * s;
            canvas.drawCircle(x, y, r, passed ? passPaint : rejectPaint);
            String label = passed ? (c.holes >= 0 ? "1-3 ok, " + c.holes + " holes" : "1-3 ok") : c.imageVerdict.label;
            canvas.drawText(label, x - r, y - r - 4 * scaleCanvasDensity, textPaint);
        }
        if (context.sampleCircle != null) {
            double[] c = context.sampleCircle;
            canvas.drawCircle((float) c[0] * s, (float) c[1] * s, (float) c[2] * s, samplePaint);
        }
    }

    private static Paint stroke(int color, float density) {
        Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
        paint.setColor(color);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(3 * density);
        return paint;
    }
}
