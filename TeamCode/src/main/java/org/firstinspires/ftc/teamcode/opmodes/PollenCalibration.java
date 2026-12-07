package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.pollen.PollenConstants.*;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenConstants;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.Candidate;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.ColorSample;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Measures the POLLEN camera settings from real balls and decoys, so they don't have to be guessed. Needs ONLY
 * the front webcam ("PollenCam"). Watch it in Panels (http://192.168.43.1:8001 on the robot's Wi-Fi): live camera
 * stream plus this telemetry. Do the steps in order; each one uses the values the earlier ones found.
 *
 * <ol>
 *   <li><b>Color + exposure.</b> One ball about 24 in. ahead, nothing else yellow in view. A: tries each
 *       exposure in EXPOSURE_SWEEP_MS, keeps the one where the ball is bright but not washed out, then samples
 *       the ball's colors and sets COLOR_MIN/MAX around them. Sets EXPOSURE_MS, COLOR_MIN, COLOR_MAX.</li>
 *   <li><b>Mount.</b> Put the ball at each spot in MOUNT_SPOTS (measured from the robot center to the ball's
 *       center) and press A at each. Y: finds the camera pitch, height, forward and left offset that fit all the
 *       spots best. Sets CAMERA_PITCH_DEG, CAMERA_HEIGHT, CAMERA_FORWARD, CAMERA_LEFT. Measure POLLEN_DIAMETER on a
 *       real ball first.</li>
 *   <li><b>Record real balls.</b> Only real POLLEN in view. A starts/stops recording. Move balls around for
 *       about 20 s: near and far, left and right, turned different ways.</li>
 *   <li><b>Record decoys.</b> No real POLLEN in view. Point the camera at yellow robot parts, tape, bumpers,
 *       anything an opponent might use. A starts/stops recording.</li>
 *   <li><b>Results.</b> Picks MIN_CIRCULARITY and SIZE_TOLERANCE so BALL_PASS of the real balls pass, and the
 *       HOLE_DARKNESS / MIN_HOLES / HOLE_CHECK_RANGE_IN that reject the most decoys while still passing the real
 *       balls. Shows how well each check separates them. A: apply.</li>
 * </ol>
 *
 * Gamepad 1: dpad up/down = step, A = run / capture / record, B = cancel, X = clear, Y = solve (mount),
 * dpad left/right = choose the mount spot.
 *
 * Applied values go straight into PollenConstants (so later steps and other OpModes use them until the robot app
 * restarts) and are written to /sdcard/FIRST/PollenCalibration.txt as paste-ready lines. Copy them into
 * PollenConstants.java.
 */
@Configurable
@TeleOp(name = "POLLEN Calibration", group = "Test")
public class PollenCalibration extends OpMode {
    /** Robot pose for stages 4-5 (they don't affect calibration). Same as PollenCameraTest. */
    @IgnoreConfigurable
    public static Pose TEST_POSE = new Pose(72, 24, Math.toRadians(90));
    /** Mount step: ball spots as {forward, left} of the ball's center from the robot center, in inches. */
    public static double[][] MOUNT_SPOTS = {{18, 0}, {30, 0}, {48, 0}, {30, 12}, {30, -12}};
    /** Frames averaged for each mount spot and for the color sample. */
    public static int SAMPLE_FRAMES = 15;
    /** Exposures (ms) the color step tries. Values the camera can't do are skipped. */
    public static double[] EXPOSURE_SWEEP_MS = {0.5, 1, 1.5, 2, 3, 4, 6, 8, 10, 13};
    /** Frames to wait after changing the exposure before measuring. */
    public static int SETTLE_FRAMES = 4;
    /** Wanted median brightness (Y, 0-255) of the ball. */
    public static double TARGET_BALL_Y = 170;
    /** At most this share of the ball's pixels may be washed out (Y >= 250). */
    public static double MAX_SATURATED = 0.02;
    /** Ignore this share of the ball's pixels at each end of each color channel (holes, glare). */
    public static double COLOR_TRIM = 0.02;
    /** Added outside the measured color range: {Y, Cr, Cb}. Y gets more because shading changes it most. */
    public static double[] COLOR_MARGIN = {40, 8, 8};
    /** Darkness levels the hole check is measured at while recording. */
    public static double[] DARKNESS_SWEEP = {0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9};
    /** While recording, holes are counted out to this range (the hole range can't be set farther). */
    public static double HOLE_SWEEP_RANGE_IN = 60;
    /** Share of real balls each check must let through. */
    public static double BALL_PASS = 0.95;
    public static double CIRCULARITY_MARGIN = 0.05;
    public static double SIZE_MARGIN = 0.05;
    /** Range bins (in.) for working out how far out the hole check works. */
    public static double RANGE_BIN_IN = 6;
    /** A range bin needs this many real-ball samples to count. */
    public static int MIN_BIN_SAMPLES = 10;
    /** The hole check isn't used unless it works out to at least this range. */
    public static double MIN_HOLE_RANGE_IN = 18;
    public static int MAX_RECORDS = 4000;
    /** Panels camera stream frame rate. */
    public static int STREAM_FPS = 10;

    private static final String FILE_NAME = "PollenCalibration.txt";

    /** One candidate as recorded in the ball or decoy steps. */
    private static final class Sample {
        final double range, circularity, sizeRatio;
        final int area;
        final int[] holes;

        Sample(Candidate c) {
            range = Math.hypot(c.forward, c.left);
            circularity = c.circularity;
            sizeRatio = c.sizeRatio;
            area = c.areaPx;
            holes = c.holesByDarkness;
        }

        boolean areaOk() {
            return area >= MIN_AREA_PX && area <= MAX_AREA_PX;
        }
    }

    private PollenTracker pollen;
    private final List<Step> steps = new ArrayList<>();
    private int index = 0;
    private String message = "";
    private final List<Sample> balls = new ArrayList<>();
    private final List<Sample> decoys = new ArrayList<>();
    /** Decoy candidates that couldn't be on the floor (rejected by stage 1 anyway). */
    private int decoysAboveFloor = 0;
    /** Paste-ready line per constant, in the order first saved. */
    private final Map<String, String> savedLines = new LinkedHashMap<>();

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        pollen = new PollenTracker(hardwareMap, -1);
        pollen.setCalibrationMode(DARKNESS_SWEEP, HOLE_SWEEP_RANGE_IN);
        PanelsCameraStream.INSTANCE.startStream(pollen.portal(), STREAM_FPS);

        steps.add(new ColorStep());
        steps.add(new MountStep());
        steps.add(new RecordStep("Record real balls", balls, new String[]{
                "Only REAL POLLEN in view (no yellow robot parts).",
                "A = start/stop recording, X = clear. Move balls around for ~20 s:",
                "near and far, left and right, turned different ways."}));
        steps.add(new RecordStep("Record decoys", decoys, new String[]{
                "NO real POLLEN in view. Point the camera at yellow robot parts, tape,",
                "bumpers, anything an opponent might use, at different distances.",
                "A = start/stop recording, X = clear."}));
        steps.add(new ResultsStep());
    }

    @Override
    public void init_loop() {
        pollen.update(TEST_POSE);
        telemetry.addData("Camera", "%s  %.0f fps", pollen.portal().getCameraState(), pollen.portal().getFps());
        telemetry.addLine("Open Panels (http://192.168.43.1:8001) to see the camera, then press start.");
        telemetry.addLine("Measure POLLEN_DIAMETER on a real ball first (Panels > Configurables).");
    }

    @Override
    public void start() {
        steps.get(index).enter();
    }

    @Override
    public void loop() {
        pollen.update(TEST_POSE);

        // The WasPressed methods clear themselves when read, so read each one exactly once per loop.
        boolean next = gamepad1.dpadDownWasPressed();
        boolean previous = gamepad1.dpadUpWasPressed();
        Input in = new Input();
        in.a = gamepad1.aWasPressed();
        in.b = gamepad1.bWasPressed();
        in.x = gamepad1.xWasPressed();
        in.y = gamepad1.yWasPressed();
        in.left = gamepad1.dpadLeftWasPressed();
        in.right = gamepad1.dpadRightWasPressed();

        Step step = steps.get(index);
        if (next || previous) {
            step.exit();
            index = Math.floorMod(index + (next ? 1 : -1), steps.size());
            message = "";
            step = steps.get(index);
            step.enter();
        } else {
            step.loop(in);
        }

        telemetry.addData("Step", "%d of %d: %s", index + 1, steps.size(), step.title);
        for (String line : step.help) telemetry.addLine(line);
        telemetry.addLine();
        step.addTelemetry();
        if (!message.isEmpty()) telemetry.addData("Result", message);
        telemetry.addData("Camera", "%s  %.0f fps, exposure %s", pollen.portal().getCameraState(),
                pollen.portal().getFps(), EXPOSURE_MS > 0 ? f2(EXPOSURE_MS) + " ms" : "auto");
        telemetry.addLine("Dpad up/down = step, B = cancel");
    }

    @Override
    public void stop() {
        for (Step step : steps) step.exit();
        PanelsCameraStream.INSTANCE.stopStream();
        if (pollen != null) {
            pollen.setCalibrationMode(null, 0);
            pollen.close();
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Step 1: color + exposure
    // ------------------------------------------------------------------------------------------------------------

    private class ColorStep extends Step {
        private static final int IDLE = 0, SWEEP = 1, SAMPLE = 2;
        private int state = IDLE;
        private final List<Double> exposures = new ArrayList<>();
        private final List<String> sweepResults = new ArrayList<>();
        private int sweepIndex;
        private double bestExposure;
        private double bestError;
        private boolean sweepFoundUnsaturated;
        private long levelStartNanos;
        private final int[][] histograms = new int[3][256];
        private int sampleCount, sampleFrames;
        private long lastSampleFrame;
        private double originalExposure;

        ColorStep() {
            super("Color + exposure", new String[]{
                    "One ball ~24 in. ahead in the middle of the picture, nothing else yellow in view.",
                    "A = run: tries each exposure, then samples the ball's colors.",
                    "Sets EXPOSURE_MS, COLOR_MIN, COLOR_MAX."});
        }

        @Override
        void loop(Input in) {
            if (in.b && state != IDLE) {
                cancel();
                message = "Cancelled; exposure put back to " + exposureText(EXPOSURE_MS);
                return;
            }
            if (state == IDLE) {
                if (in.a) begin();
            } else if (state == SWEEP) {
                sweep();
            } else {
                sample();
            }
        }

        private void begin() {
            Candidate ball = largest(pollen.candidates(), false);
            double[] circle;
            if (ball != null) {
                circle = new double[]{ball.u, ball.v, 0.7 * ball.radiusPx};
                message = "";
            } else {
                circle = new double[]{CAMERA_WIDTH / 2.0, CAMERA_HEIGHT_PX / 2.0, 25};
                message = "No yellow blob found: sampling the middle of the picture (white circle). "
                        + "Put the ball there if it isn't.";
            }
            pollen.setColorSampleCircle(circle);
            originalExposure = EXPOSURE_MS;
            sweepResults.clear();
            exposures.clear();
            double[] limits = pollen.exposureRangeMs();
            if (limits != null) {
                for (double e : EXPOSURE_SWEEP_MS) {
                    if (e >= limits[0] - 1e-9 && e <= limits[1] + 1e-9) exposures.add(e);
                }
            }
            if (exposures.isEmpty()) {
                sweepResults.add("No exposure control: keeping " + exposureText(EXPOSURE_MS));
                startSampling();
                return;
            }
            sweepIndex = 0;
            bestExposure = exposures.get(0);
            bestError = Double.POSITIVE_INFINITY;
            sweepFoundUnsaturated = false;
            setLevel();
            state = SWEEP;
        }

        private void setLevel() {
            PollenConstants.EXPOSURE_MS = exposures.get(sweepIndex);
            levelStartNanos = System.nanoTime();
        }

        private void sweep() {
            ColorSample s = pollen.colorSample();
            boolean settled = pollen.cameraSettingsApplied() && s != null && s.count > 0
                    && s.frameId >= pollen.cameraSettingsFrameId() + SETTLE_FRAMES;
            boolean timedOut = System.nanoTime() - levelStartNanos > 2_000_000_000L;
            if (!settled && !timedOut) return;

            double exposure = exposures.get(sweepIndex);
            if (settled) {
                int median = s.percentile(0, 0.5);
                double saturated = s.shareAtOrAbove(250);
                sweepResults.add(String.format(Locale.US, "%5.1f ms: ball Y %3d, washed out %4.1f%%",
                        exposure, median, 100 * saturated));
                boolean ok = saturated <= MAX_SATURATED;
                double error = Math.abs(median - TARGET_BALL_Y);
                // Prefer any exposure that isn't washed out; among those, the one closest to the target.
                if ((ok && !sweepFoundUnsaturated) || (ok == sweepFoundUnsaturated && error < bestError)) {
                    sweepFoundUnsaturated = ok;
                    bestError = error;
                    bestExposure = exposure;
                }
            } else {
                sweepResults.add(String.format(Locale.US, "%5.1f ms: no frame (skipped)", exposure));
            }
            sweepIndex++;
            if (sweepIndex < exposures.size()) {
                setLevel();
                return;
            }
            if (bestError == Double.POSITIVE_INFINITY) {
                cancel();
                message = "No frames came back during the sweep; exposure put back.";
                return;
            }
            PollenConstants.EXPOSURE_MS = bestExposure;
            sweepResults.add("Picked " + exposureText(bestExposure)
                    + (sweepFoundUnsaturated ? "" : " (every exposure was washed out: add light? lower GAIN?)"));
            startSampling();
        }

        private void startSampling() {
            for (int[] h : histograms) Arrays.fill(h, 0);
            sampleCount = 0;
            sampleFrames = 0;
            lastSampleFrame = -1;
            state = SAMPLE;
        }

        private void sample() {
            ColorSample s = pollen.colorSample();
            if (!pollen.cameraSettingsApplied() || s == null || s.count == 0 || s.frameId == lastSampleFrame
                    || s.frameId < pollen.cameraSettingsFrameId() + SETTLE_FRAMES) {
                return;
            }
            lastSampleFrame = s.frameId;
            for (int ch = 0; ch < 3; ch++) {
                for (int v = 0; v < 256; v++) histograms[ch][v] += s.histograms[ch][v];
            }
            sampleCount += s.count;
            if (++sampleFrames < SAMPLE_FRAMES) return;

            double[] min = new double[3], max = new double[3];
            for (int ch = 0; ch < 3; ch++) {
                int lo = ColorSample.percentile(histograms[ch], sampleCount, COLOR_TRIM);
                int hi = ColorSample.percentile(histograms[ch], sampleCount, 1 - COLOR_TRIM);
                min[ch] = clip255(lo - COLOR_MARGIN[ch]);
                max[ch] = clip255(hi + COLOR_MARGIN[ch]);
            }
            max[0] = 255;   // never cut off highlights
            PollenConstants.COLOR_MIN = min;
            PollenConstants.COLOR_MAX = max;
            pollen.setColorSampleCircle(null);
            state = IDLE;

            save("EXPOSURE_MS", "double", f2(EXPOSURE_MS), f2(original.exposureMs));
            save("COLOR_MIN", "double[]", arrayText(min), arrayText(original.colorMin));
            save("COLOR_MAX", "double[]", arrayText(max), arrayText(original.colorMax));
            message = String.format(Locale.US, "Exposure %s, color {Y, Cr, Cb} %s to %s. Check that the ball "
                    + "still gets a circle near and far, then go to the mount step.",
                    exposureText(EXPOSURE_MS), arrayText(min), arrayText(max));
        }

        private void cancel() {
            pollen.setColorSampleCircle(null);
            PollenConstants.EXPOSURE_MS = originalExposure;
            state = IDLE;
        }

        @Override
        void exit() {
            if (state != IDLE) cancel();
        }

        @Override
        void addTelemetry() {
            telemetry.addData("State", state == IDLE ? "ready (A = run)"
                    : state == SWEEP ? "trying exposures " + (sweepIndex + 1) + " of " + exposures.size()
                    : "sampling colors, frame " + sampleFrames + " of " + SAMPLE_FRAMES);
            for (String line : sweepResults) telemetry.addLine(line);
            telemetry.addData("COLOR_MIN / MAX", "%s / %s", arrayText(COLOR_MIN), arrayText(COLOR_MAX));
            Candidate ball = largest(pollen.candidates(), false);
            telemetry.addData("Largest yellow blob", ball == null ? "none"
                    : String.format(Locale.US, "area %d px, round %.2f, %s", ball.areaPx, ball.circularity,
                    ball.imageVerdict() == null ? "passes 1-3" : ball.imageVerdict().label));
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Step 2: camera mount
    // ------------------------------------------------------------------------------------------------------------

    private class MountStep extends Step {
        private double[][] pixels;
        private int spot = 0;
        private boolean capturing = false;
        private double sumU, sumV;
        private int frames;
        private long lastFrame;
        private long captureStartNanos;
        private double[] residuals;

        MountStep() {
            super("Camera mount", new String[]{
                    "Put the ball's CENTER at the spot shown (from the robot center), A = capture.",
                    "Dpad left/right = choose spot, X = clear spot, Y = solve (3+ spots).",
                    "Sets CAMERA_PITCH_DEG, CAMERA_HEIGHT, CAMERA_FORWARD, CAMERA_LEFT."});
        }

        @Override
        void enter() {
            if (pixels == null || pixels.length != MOUNT_SPOTS.length) {
                pixels = new double[MOUNT_SPOTS.length][];
                spot = 0;
                residuals = null;
                capturing = false;
            }
        }

        @Override
        void loop(Input in) {
            if (pixels.length != MOUNT_SPOTS.length) enter();   // spots edited in Panels
            if (capturing) {
                if (in.b) {
                    capturing = false;
                    message = "Capture cancelled";
                    return;
                }
                capture();
                return;
            }
            if (in.left) spot = Math.floorMod(spot - 1, pixels.length);
            if (in.right) spot = Math.floorMod(spot + 1, pixels.length);
            if (in.x) {
                pixels[spot] = null;
                residuals = null;
            }
            if (in.a) {
                capturing = true;
                sumU = sumV = 0;
                frames = 0;
                lastFrame = pollen.candidatesFrameId();
                captureStartNanos = System.nanoTime();
            }
            if (in.y) solve();
        }

        private void capture() {
            long id = pollen.candidatesFrameId();
            if (id != lastFrame) {
                lastFrame = id;
                Candidate ball = largest(pollen.candidates(), true);
                if (ball != null) {
                    sumU += ball.u;
                    sumV += ball.v;
                    frames++;
                }
            }
            if (frames >= SAMPLE_FRAMES) {
                pixels[spot] = new double[]{sumU / frames, sumV / frames};
                capturing = false;
                residuals = null;
                message = String.format(Locale.US, "Spot %d captured at pixel (%.0f, %.0f)", spot + 1,
                        pixels[spot][0], pixels[spot][1]);
                for (int i = 1; i <= pixels.length; i++) {
                    int next = (spot + i) % pixels.length;
                    if (pixels[next] == null) {
                        spot = next;
                        break;
                    }
                }
            } else if (System.nanoTime() - captureStartNanos > 4_000_000_000L) {
                capturing = false;
                message = "No ball found (needs a round yellow blob of at least MIN_AREA_PX). Redo the color step?";
            }
        }

        private void solve() {
            List<double[]> observations = new ArrayList<>();
            for (int i = 0; i < pixels.length; i++) {
                if (pixels[i] != null) {
                    observations.add(new double[]{pixels[i][0], pixels[i][1], MOUNT_SPOTS[i][0], MOUNT_SPOTS[i][1]});
                }
            }
            if (observations.size() < 3) {
                message = "Capture at least 3 spots first (use spots at different distances and sides).";
                return;
            }
            double[] start = {CAMERA_PITCH_DEG, CAMERA_HEIGHT, CAMERA_FORWARD, CAMERA_LEFT};
            double[] fit = MountSolver.solve(observations, start);
            double[] r = MountSolver.spotErrors(observations, fit);
            double sum = 0;
            for (double e : r) sum += e * e;
            double rms = Math.sqrt(sum / r.length);

            PollenConstants.CAMERA_PITCH_DEG = fit[0];
            PollenConstants.CAMERA_HEIGHT = fit[1];
            PollenConstants.CAMERA_FORWARD = fit[2];
            PollenConstants.CAMERA_LEFT = fit[3];
            save("CAMERA_PITCH_DEG", "double", f2(fit[0]), f2(original.pitch));
            save("CAMERA_HEIGHT", "double", f2(fit[1]), f2(original.height));
            save("CAMERA_FORWARD", "double", f2(fit[2]), f2(original.forward));
            save("CAMERA_LEFT", "double", f2(fit[3]), f2(original.left));
            residuals = r;
            message = String.format(Locale.US, "Pitch %.2f deg, height %.2f, forward %.2f, left %.2f in. "
                    + "Average spot error %.2f in%s", fit[0], fit[1], fit[2], fit[3], rms,
                    rms > 1.0 ? ": HIGH, check the spot positions and POLLEN_DIAMETER, then redo." : ".");
        }

        @Override
        void exit() {
            capturing = false;
        }

        @Override
        void addTelemetry() {
            if (pixels.length != MOUNT_SPOTS.length) enter();
            telemetry.addData("Spot", "%d of %d: forward %.0f, left %.0f in%s", spot + 1, pixels.length,
                    MOUNT_SPOTS[spot][0], MOUNT_SPOTS[spot][1], capturing ? "  CAPTURING " + frames : "");
            int residual = 0;
            for (int i = 0; i < pixels.length; i++) {
                String state;
                if (pixels[i] == null) {
                    state = "-";
                } else {
                    double[] floor = PollenTracker.project(pixels[i][0], pixels[i][1]);
                    state = floor == null ? "captured, can't be on the floor with this mount"
                            : String.format(Locale.US, "captured, reads forward %.1f left %.1f", floor[0], floor[1]);
                    if (residuals != null) state += String.format(Locale.US, " (fit error %.2f in)",
                            residuals[residual++]);
                }
                telemetry.addLine(String.format(Locale.US, "%s %d. (%.0f, %.0f): %s", i == spot ? ">" : " ",
                        i + 1, MOUNT_SPOTS[i][0], MOUNT_SPOTS[i][1], state));
            }
            Candidate ball = largest(pollen.candidates(), true);
            telemetry.addData("Ball now reads", ball == null || Double.isNaN(ball.forward) ? "no ball"
                    : String.format(Locale.US, "forward %.1f, left %.1f in", ball.forward, ball.left));
        }
    }

    /** Finds the camera mount (pitch, height, forward, left) that best maps the captured pixels to the spots. */
    private static final class MountSolver {
        /** Weak pull toward the starting height/forward/left (1 in. off costs this many inches of error). */
        static final double PRIOR = 0.05;

        static double[] solve(List<double[]> obs, double[] start) {
            double[] p = start.clone();
            double lambda = 1e-2;
            double cost = cost(obs, p, start);
            for (int iter = 0; iter < 200; iter++) {
                double[] r = residuals(obs, p, start);
                double[][] jacobian = new double[r.length][4];
                for (int k = 0; k < 4; k++) {
                    double[] q = p.clone();
                    double h = 1e-4;
                    q[k] += h;
                    double[] rq = residuals(obs, q, start);
                    for (int i = 0; i < r.length; i++) jacobian[i][k] = (rq[i] - r[i]) / h;
                }
                double[][] a = new double[4][4];
                double[] g = new double[4];
                for (int i = 0; i < r.length; i++) {
                    for (int k = 0; k < 4; k++) {
                        g[k] -= jacobian[i][k] * r[i];
                        for (int l = 0; l < 4; l++) a[k][l] += jacobian[i][k] * jacobian[i][l];
                    }
                }
                boolean improved = false;
                for (int tries = 0; tries < 10 && !improved; tries++) {
                    double[][] damped = new double[4][4];
                    for (int k = 0; k < 4; k++) {
                        damped[k] = a[k].clone();
                        damped[k][k] += lambda * Math.max(a[k][k], 1e-9);
                    }
                    double[] step = gauss(damped, g.clone());
                    if (step == null) {
                        lambda *= 10;
                        continue;
                    }
                    double[] q = new double[4];
                    for (int k = 0; k < 4; k++) q[k] = p[k] + step[k];
                    q[1] = Math.max(q[1], POLLEN_DIAMETER / 2 + 0.1);   // camera above the ball centers
                    double c = cost(obs, q, start);
                    if (c < cost) {
                        double change = 0;
                        for (int k = 0; k < 4; k++) change += Math.abs(q[k] - p[k]);
                        p = q;
                        cost = c;
                        lambda = Math.max(lambda / 3, 1e-9);
                        improved = true;
                        if (change < 1e-7) return p;
                    } else {
                        lambda *= 3;
                    }
                }
                if (!improved) break;
            }
            return p;
        }

        /** Distance (in.) between where each spot reads with this mount and where it really is. */
        static double[] spotErrors(List<double[]> obs, double[] p) {
            double[] errors = new double[obs.size()];
            for (int i = 0; i < obs.size(); i++) {
                double[] o = obs.get(i);
                double[] floor = PollenTracker.project(o[0], o[1], p[0], p[1], p[2], p[3]);
                errors[i] = floor == null ? 99 : Math.hypot(floor[0] - o[2], floor[1] - o[3]);
            }
            return errors;
        }

        private static double[] residuals(List<double[]> obs, double[] p, double[] start) {
            double[] r = new double[obs.size() * 2 + 3];
            for (int i = 0; i < obs.size(); i++) {
                double[] o = obs.get(i);
                double[] floor = PollenTracker.project(o[0], o[1], p[0], p[1], p[2], p[3]);
                r[2 * i] = floor == null ? 50 : floor[0] - o[2];
                r[2 * i + 1] = floor == null ? 50 : floor[1] - o[3];
            }
            int n = obs.size() * 2;
            r[n] = PRIOR * (p[1] - start[1]);
            r[n + 1] = PRIOR * (p[2] - start[2]);
            r[n + 2] = PRIOR * (p[3] - start[3]);
            return r;
        }

        private static double cost(List<double[]> obs, double[] p, double[] start) {
            double sum = 0;
            for (double v : residuals(obs, p, start)) sum += v * v;
            return sum;
        }

        /** Solve a x = b (4x4) by Gaussian elimination; null if singular. */
        private static double[] gauss(double[][] a, double[] b) {
            int n = b.length;
            for (int col = 0; col < n; col++) {
                int pivot = col;
                for (int row = col + 1; row < n; row++) {
                    if (Math.abs(a[row][col]) > Math.abs(a[pivot][col])) pivot = row;
                }
                if (Math.abs(a[pivot][col]) < 1e-12) return null;
                double[] t = a[col]; a[col] = a[pivot]; a[pivot] = t;
                double tb = b[col]; b[col] = b[pivot]; b[pivot] = tb;
                for (int row = col + 1; row < n; row++) {
                    double f = a[row][col] / a[col][col];
                    for (int k = col; k < n; k++) a[row][k] -= f * a[col][k];
                    b[row] -= f * b[col];
                }
            }
            double[] x = new double[n];
            for (int row = n - 1; row >= 0; row--) {
                double s = b[row];
                for (int k = row + 1; k < n; k++) s -= a[row][k] * x[k];
                x[row] = s / a[row][row];
            }
            return x;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Steps 3-4: recording
    // ------------------------------------------------------------------------------------------------------------

    private class RecordStep extends Step {
        private final List<Sample> samples;
        private final boolean isDecoys;
        private boolean recording = false;
        private long lastFrame = -1;

        RecordStep(String title, List<Sample> samples, String[] help) {
            super(title, help);
            this.samples = samples;
            this.isDecoys = samples == decoys;
        }

        @Override
        void loop(Input in) {
            if (in.a) recording = !recording;
            if (in.b) recording = false;
            if (in.x) {
                samples.clear();
                if (isDecoys) decoysAboveFloor = 0;
            }
            if (!recording) return;
            long id = pollen.candidatesFrameId();
            if (id == lastFrame) return;
            lastFrame = id;
            for (Candidate c : pollen.candidates()) {
                if (samples.size() >= MAX_RECORDS) {
                    recording = false;
                    message = "Recording full (" + MAX_RECORDS + ")";
                    return;
                }
                if (Double.isNaN(c.forward)) {
                    if (isDecoys) decoysAboveFloor++;
                    continue;
                }
                samples.add(new Sample(c));
            }
        }

        @Override
        void exit() {
            recording = false;
        }

        @Override
        void addTelemetry() {
            telemetry.addData("Recording", recording ? "YES (A = stop)" : "no (A = start)");
            telemetry.addData("Samples", "%d%s", samples.size(),
                    isDecoys ? " (+" + decoysAboveFloor + " too high to be on the floor)" : "");
            StringBuilder bins = new StringBuilder();
            int[] counts = new int[7];
            for (Sample s : samples) counts[Math.min(6, (int) (s.range / 12))]++;
            for (int i = 0; i < 7; i++) {
                bins.append(i < 6 ? (i * 12) + "-" + (i * 12 + 12) : "72+").append(": ").append(counts[i])
                        .append(i < 6 ? ", " : "");
            }
            telemetry.addData("By range (in)", bins.toString());
            if (!isDecoys) telemetry.addLine("Get at least " + MIN_BIN_SAMPLES + " per 6 in. out to "
                    + (int) HOLE_SWEEP_RANGE_IN + " in. if you can.");
            List<Candidate> now = pollen.candidates();
            telemetry.addData("In view now", "%d candidates", now.size());
            for (Candidate c : now) {
                telemetry.addLine(String.format(Locale.US, "  %s: range %s, round %.2f, size %s, holes %s",
                        c.imageVerdict() == null ? "passes 1-3" : c.imageVerdict().label,
                        Double.isNaN(c.forward) ? "-" : f1(Math.hypot(c.forward, c.left)), c.circularity,
                        Double.isNaN(c.sizeRatio) ? "-" : f2(c.sizeRatio), c.holes < 0 ? "-" : c.holes));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Step 5: results
    // ------------------------------------------------------------------------------------------------------------

    private class ResultsStep extends Step {
        private final List<String> lines = new ArrayList<>();
        private boolean ready = false;
        private double circularity, sizeTolerance, darkness, holeRange;
        private int minHoles;
        private boolean holesFound;

        ResultsStep() {
            super("Results", new String[]{
                    "Thresholds from the recordings. A = apply them (and write the file).",
                    "X = work them out again."});
        }

        @Override
        void enter() {
            analyze();
        }

        @Override
        void loop(Input in) {
            if (in.x) analyze();
            if (in.a && ready) apply();
        }

        private void analyze() {
            lines.clear();
            ready = false;
            List<Sample> usable = new ArrayList<>();
            int ballAreaFail = 0, ballTooFar = 0;
            for (Sample s : balls) {
                if (s.range > MAX_RANGE) ballTooFar++;
                else if (!s.areaOk()) ballAreaFail++;
                else usable.add(s);
            }
            if (usable.size() < 30) {
                lines.add("Need at least 30 real-ball samples within MAX_RANGE (have " + usable.size()
                        + "). Record more balls.");
                return;
            }
            if (ballAreaFail > 0 || ballTooFar > 0) {
                lines.add(String.format(Locale.US, "Not used: %d ball samples outside MIN/MAX_AREA_PX, %d past "
                        + "MAX_RANGE.", ballAreaFail, ballTooFar));
            }

            // Roundness and size: let BALL_PASS of the real balls through, plus a margin.
            List<Double> round = new ArrayList<>(), sizeError = new ArrayList<>(), ratios = new ArrayList<>();
            for (Sample s : usable) {
                round.add(s.circularity);
                if (!Double.isNaN(s.sizeRatio)) {
                    sizeError.add(Math.abs(s.sizeRatio - 1));
                    ratios.add(s.sizeRatio);
                }
            }
            circularity = clip(percentile(round, 1 - BALL_PASS) - CIRCULARITY_MARGIN, 0.2, 0.9);
            sizeTolerance = clip(percentile(sizeError, BALL_PASS) + SIZE_MARGIN, 0.1, 0.8);
            double medianRatio = percentile(ratios, 0.5);
            lines.add(String.format(Locale.US, "MIN_CIRCULARITY %.2f (was %.2f), SIZE_TOLERANCE %.2f (was %.2f)",
                    circularity, MIN_CIRCULARITY, sizeTolerance, SIZE_TOLERANCE));
            if (Math.abs(medianRatio - 1) > 0.1) {
                lines.add(String.format(Locale.US, "Real balls read %.2fx their expected size: check POLLEN_DIAMETER "
                        + "and redo the mount step, or the size check stays loose.", medianRatio));
            }

            // Holes: for each darkness level and hole count, how far out the real balls still pass, and how
            // many decoys the whole set of checks then rejects. Keep the one that rejects the most decoys.
            holesFound = false;
            holeRange = -1;
            double bestReject = -1, bestBallPass = -1;
            for (int j = 0; j < DARKNESS_SWEEP.length; j++) {
                for (int m = 1; m <= 8; m++) {
                    double range = holeRange(usable, j, m);
                    if (range < MIN_HOLE_RANGE_IN) continue;
                    double reject = decoyRejectShare(circularity, sizeTolerance, j, m, range);
                    double ballPass = ballPassShare(usable, circularity, sizeTolerance, j, m, range);
                    if (reject > bestReject + 1e-9
                            || (Math.abs(reject - bestReject) <= 1e-9 && (range > holeRange
                            || (range == holeRange && ballPass > bestBallPass)))) {
                        bestReject = reject;
                        bestBallPass = ballPass;
                        darkness = DARKNESS_SWEEP[j];
                        minHoles = m;
                        holeRange = range;
                        holesFound = true;
                    }
                }
            }
            if (holesFound) {
                lines.add(String.format(Locale.US, "HOLE_DARKNESS %.2f (was %.2f), MIN_HOLES %d (was %d), "
                        + "HOLE_CHECK_RANGE_IN %.0f (was %.0f)", darkness, HOLE_DARKNESS, minHoles, MIN_HOLES,
                        holeRange, HOLE_CHECK_RANGE_IN));
            } else {
                lines.add("Hole check: real balls don't reliably show holes out to " + (int) MIN_HOLE_RANGE_IN
                        + " in. at any setting (need " + MIN_BIN_SAMPLES + "+ close samples per 6 in.). "
                        + "Keeping the current hole settings.");
                darkness = HOLE_DARKNESS;
                minHoles = MIN_HOLES;
                holeRange = HOLE_CHECK_RANGE_IN;
            }
            int darkIndex = indexOf(DARKNESS_SWEEP, darkness);

            double ballPass = ballPassShare(usable, circularity, sizeTolerance, darkIndex, minHoles, holeRange);
            lines.add(String.format(Locale.US, "Real balls passing stages 1-3: %.0f%% of %d", 100 * ballPass,
                    usable.size()));
            if (decoys.isEmpty()) {
                lines.add("No decoys recorded: the hole settings can't be checked against decoys. Record some.");
            } else {
                int[] rejectedBy = new int[5];   // 0 area/range, 1 roundness, 2 size, 3 holes, 4 passed
                for (Sample d : decoys) rejectedBy[decoyStage(d, circularity, sizeTolerance, darkIndex, minHoles,
                        holeRange)]++;
                int total = decoys.size() + decoysAboveFloor;
                lines.add(String.format(Locale.US, "Decoys rejected: %.0f%% of %d", 100.0 * (total - rejectedBy[4])
                        / total, total));
                lines.add(String.format(Locale.US, "  by: above floor %d, area/range %d, roundness %d, size %d, "
                        + "holes %d; PASSED %d", decoysAboveFloor, rejectedBy[0], rejectedBy[1], rejectedBy[2],
                        rejectedBy[3], rejectedBy[4]));
                if (rejectedBy[4] > 0) {
                    lines.add("Decoys that pass 1-3 still have to stay still (4) and be inside the field (5).");
                }
            }
            ready = true;
        }

        /** Farthest range (in.) out to which BALL_PASS of real balls show at least m holes at darkness j. */
        private double holeRange(List<Sample> usable, int j, int m) {
            int bins = (int) Math.floor(HOLE_SWEEP_RANGE_IN / RANGE_BIN_IN);
            int[] n = new int[bins], pass = new int[bins];
            for (Sample s : usable) {
                if (s.holes == null) continue;
                int bin = (int) (s.range / RANGE_BIN_IN);
                if (bin >= bins) continue;
                n[bin]++;
                if (s.holes[j] >= m) pass[bin]++;
            }
            double range = 0;
            boolean started = false;
            for (int b = 0; b < bins; b++) {
                if (n[b] < MIN_BIN_SAMPLES) {
                    if (started) break;   // can't vouch for this range
                    continue;             // closer than the ball ever got
                }
                if (pass[b] < BALL_PASS * n[b]) break;
                started = true;
                range = (b + 1) * RANGE_BIN_IN;
            }
            return range;
        }

        private double ballPassShare(List<Sample> usable, double round, double size, int j, int m, double range) {
            int pass = 0;
            for (Sample s : usable) {
                if (s.circularity < round) continue;
                if (Double.isNaN(s.sizeRatio) || Math.abs(s.sizeRatio - 1) > size) continue;
                if (j >= 0 && s.range <= range && (s.holes == null || s.holes[j] < m)) continue;
                pass++;
            }
            return (double) pass / usable.size();
        }

        private double decoyRejectShare(double round, double size, int j, int m, double range) {
            if (decoys.isEmpty()) return 0;
            int rejected = 0;
            for (Sample d : decoys) if (decoyStage(d, round, size, j, m, range) < 4) rejected++;
            return (double) rejected / decoys.size();
        }

        /** Which check rejects this decoy: 0 area/range, 1 roundness, 2 size, 3 holes, 4 = passes them all. */
        private int decoyStage(Sample d, double round, double size, int j, int m, double range) {
            if (!d.areaOk() || d.range > MAX_RANGE) return 0;
            if (d.circularity < round) return 1;
            if (Double.isNaN(d.sizeRatio) || Math.abs(d.sizeRatio - 1) > size) return 2;
            if (d.range <= range && j >= 0 && d.holes != null && d.holes[j] < m) return 3;
            return 4;
        }

        private void apply() {
            PollenConstants.MIN_CIRCULARITY = circularity;
            PollenConstants.SIZE_TOLERANCE = sizeTolerance;
            save("MIN_CIRCULARITY", "double", f2(circularity), f2(original.circularity));
            save("SIZE_TOLERANCE", "double", f2(sizeTolerance), f2(original.sizeTolerance));
            if (holesFound) {
                PollenConstants.HOLE_DARKNESS = darkness;
                PollenConstants.MIN_HOLES = minHoles;
                PollenConstants.HOLE_CHECK_RANGE_IN = holeRange;
                save("HOLE_DARKNESS", "double", f2(darkness), f2(original.darkness));
                save("MIN_HOLES", "int", Integer.toString(minHoles), Integer.toString(original.minHoles));
                save("HOLE_CHECK_RANGE_IN", "double", f1(holeRange), f1(original.holeRange));
            }
            message = "Applied. Check with POLLEN Camera Test, then copy " + FILE_NAME + " into PollenConstants.";
        }

        @Override
        void addTelemetry() {
            for (String line : lines) telemetry.addLine(line);
            telemetry.addData("Recorded", "%d real-ball samples, %d decoy samples", balls.size(),
                    decoys.size() + decoysAboveFloor);
            if (!savedLines.isEmpty()) {
                telemetry.addLine();
                telemetry.addLine("Saved so far (" + FILE_NAME + "):");
                for (String line : savedLines.values()) telemetry.addLine(line);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------------------------------------------------

    /** Values before this run, for the "was" notes. */
    private static final class Original {
        final double exposureMs = EXPOSURE_MS;
        final double[] colorMin = COLOR_MIN.clone(), colorMax = COLOR_MAX.clone();
        final double pitch = CAMERA_PITCH_DEG, height = CAMERA_HEIGHT, forward = CAMERA_FORWARD, left = CAMERA_LEFT;
        final double circularity = MIN_CIRCULARITY, sizeTolerance = SIZE_TOLERANCE, darkness = HOLE_DARKNESS;
        final double holeRange = HOLE_CHECK_RANGE_IN;
        final int minHoles = MIN_HOLES;
    }

    private final Original original = new Original();

    /**
     * Largest candidate of plausible area. With roundOnly, it must also be round enough (the mount step ignores
     * the later checks, since they depend on the mount being right).
     */
    private static Candidate largest(List<Candidate> candidates, boolean roundOnly) {
        Candidate best = null;
        for (Candidate c : candidates) {
            if (c.areaPx < MIN_AREA_PX || c.areaPx > MAX_AREA_PX) continue;
            if (roundOnly && c.circularity < MIN_CIRCULARITY) continue;
            if (best == null || c.areaPx > best.areaPx) best = c;
        }
        return best;
    }

    private void save(String name, String type, String value, String was) {
        String line = "public static " + type + " " + name + " = " + value + ";";
        if (!value.equals(was)) line += "   // was " + was;
        savedLines.put(name, line);
        StringBuilder text = new StringBuilder("// POLLEN Calibration results for PollenConstants.java. "
                + "\"was\" = changed in this run.\n");
        for (String l : savedLines.values()) text.append(l).append('\n');
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(text.toString());
        } catch (IOException e) {
            message = "Could not write " + file + ": " + e.getMessage();
        }
    }

    private static double percentile(List<Double> values, double share) {
        if (values.isEmpty()) return Double.NaN;
        List<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int i = (int) Math.floor(clip(share, 0, 1) * (sorted.size() - 1));
        return sorted.get(i);
    }

    private static int indexOf(double[] values, double value) {
        for (int i = 0; i < values.length; i++) if (Math.abs(values[i] - value) < 1e-9) return i;
        return -1;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double clip255(double value) {
        return clip(Math.round(value), 0, 255);
    }

    private static String exposureText(double ms) {
        return ms > 0 ? f2(ms) + " ms" : "auto";
    }

    private static String arrayText(double[] values) {
        StringBuilder text = new StringBuilder("{");
        for (int i = 0; i < values.length; i++) {
            if (i > 0) text.append(", ");
            text.append(String.format(Locale.US, "%.0f", values[i]));
        }
        return text.append('}').toString();
    }

    private static String f1(double value) {
        return String.format(Locale.US, "%.1f", value);
    }

    private static String f2(double value) {
        return String.format(Locale.US, "%.2f", value);
    }

    private static class Input {
        boolean a, b, x, y, left, right;
    }

    private abstract static class Step {
        final String title;
        final String[] help;

        Step(String title, String[] help) {
            this.title = title;
            this.help = help;
        }

        void enter() {}

        void exit() {}

        abstract void loop(Input in);

        abstract void addTelemetry();
    }
}
