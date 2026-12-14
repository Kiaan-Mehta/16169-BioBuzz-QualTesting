package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.EXPOSURE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.GAIN;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.MAX_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.MIN_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.SERVO_A_NAME;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.SERVO_B_NAME;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_X;
import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_Y;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Turret camera test and exposure / gain auto-tuner. Needs the turret webcam ("TurretCam"); the turret servos are
 * optional (with them, the auto-tune swings the turret so it tests motion blur, and the bumpers aim the camera).
 * Runs the real {@link HiveTracker} code as if the robot sat still at {@link #BENCH_POSE}, and shows every number
 * so it can be checked with a tape measure.
 *
 * AUTO-TUNE (Y while running): point the camera at a HIVE cluster from about as far away as you shoot from (the
 * far end is hardest: the tags are smallest), in the lighting you'll play in. Press Y. It tries every exposure in
 * {@link #TUNE_EXPOSURES_MS} at {@link #GAIN_STEPS} gains across the camera's range, scoring each by how many of
 * that cluster's tags it finds per frame (a missed frame scores 0). With turret servos, the turret swings
 * +/-{@link #SWING_DEG} the whole time, so long exposures lose tags to blur. Best score wins; on a near-tie the
 * shorter exposure and lower gain win (less blur, less noise), then it steps one exposure longer if that scores
 * the same, as headroom for a darker venue. The result is applied live (TurretConstants.EXPOSURE_MS / GAIN until
 * the app restarts) and written to /sdcard/FIRST/CameraSettings.txt; copy it into TurretConstants.java. Y during
 * the tune cancels and puts the old settings back. Takes about a minute.
 *
 * Manual checks (print the BIOBUZZ AprilTag cluster sheet at 100% scale from the Playing Field Resources page;
 * on the field the clusters face DOWN from the bottom of each CELL):
 *  1. Detection: "Detections" lists the cluster by name (e.g. RED AUDIENCE) and % of its 4 tags found.
 *  NOTE: a cluster's reported position is its ORIGIN, which the SDK puts at the center of the CELL opening, a
 *  few inches off the sticker (offset 7.19 in. along the sheet and 5.62 in. out of it). So on a bench compare
 *  CHANGES, not absolute numbers:
 *  2. Lens calibration: move the sheet exactly 12 in. farther from the camera; "raw range" should grow by
 *     ~12 in. at several distances.
 *  3. Raised/lowered: on the field a raised opening is ~59.5 in. up, lowered ~44 in. Check the RAISED/LOWERED
 *     line on the real field.
 *
 * Init: X = blue, B = red (alliance used for raised-CELL logic).
 * Run: Y = auto-tune exposure / gain (Y again = cancel). dpad up/down = exposure +/- 1 ms, dpad right/left =
 * gain +/- 10, X = save the current exposure / gain (live + file), A = cycle decimation 1-4,
 * bumpers = turn the turret 5 deg (if it is connected).
 * The Driver Station camera stream (3-dot menu > Camera Stream, during INIT) shows the image with tag outlines.
 */
@TeleOp(name = "Camera Bench Test", group = "Test")
public class CameraBenchTest extends OpMode {
    /** Where to pretend the bench camera is (Pedro coordinates). Only matters for the aim point / correction. */
    public static Pose BENCH_POSE = new Pose(72, 24, Math.toRadians(90));

    /** Exposures (ms) the auto-tune tries; values outside the camera's range are skipped. */
    public static int[] TUNE_EXPOSURES_MS = {1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20};
    /** Gains tried per exposure, spread evenly from the camera's minimum to its maximum. */
    public static int GAIN_STEPS = 4;
    /** After changing a setting, ignore frames this long (the camera takes a few frames to switch). */
    public static double TUNE_SETTLE_SEC = 0.3;
    /** Score frames for this long per setting (one whole swing, so every setting sees the same motion). */
    public static double TUNE_COLLECT_SEC = 1.0;
    /** Turret swing during the auto-tune (degrees either side), one cycle per TUNE_COLLECT_SEC. 0 = hold still. */
    public static double SWING_DEG = 10;
    /** Scores this close (0..1) to the best count as a tie. */
    public static double TIE = 0.03;
    /** Below this best score nothing is applied: move closer or fix the lighting. */
    public static double MIN_SCORE = 0.5;

    private static final float[] DECIMATIONS = {1, 2, 3, 4};
    private static final String FILE_NAME = "CameraSettings.txt";
    private static final double JOG_DEG = 5;

    private HiveTracker tracker;
    private Turret turret;
    private boolean hasTurret;
    private double turretDeg = 0;
    private int decimationIndex = 1;
    private boolean cameraControlsRead = false;
    private ExposureControl exposureControl;
    private GainControl gainControl;
    private long exposureMs = 0, minExposureMs = 0, maxExposureMs = 0;
    private int gain = 0, minGain = 0, maxGain = 0;
    private boolean lastA, lastX, lastY, lastUp, lastDown, lastLeft, lastRight, lastLb, lastRb;
    private String message = "";

    // Auto-tune state
    private boolean tuning;
    private int[] tuneExposures;
    private int[] tuneGains;
    private double[][] scores;
    private int[][] frames;
    private int tuneIndex;
    private double stepTime, tuneTime;
    private boolean resent;
    private String targetCluster;
    private double swingCenter;
    private double scoreSum;
    private int frameCount;
    private List<AprilTagDetection> lastFrame;
    private ExposureControl.Mode oldMode;
    private long oldExposureMs;
    private int oldGain;
    private boolean haveResults;
    private long lastNanos;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        tracker = new HiveTracker(hardwareMap, Alliance.RED, HiveTracker.DEFAULT_LIVE_VIEW);
        tracker.setDecimation(DECIMATIONS[decimationIndex]);
        hasTurret = hardwareMap.tryGet(ServoImplEx.class, SERVO_A_NAME) != null
                && hardwareMap.tryGet(ServoImplEx.class, SERVO_B_NAME) != null;
    }

    @Override
    public void init_loop() {
        if (gamepad1.x && tracker.alliance() != Alliance.BLUE) tracker.setAlliance(Alliance.BLUE);
        if (gamepad1.b && tracker.alliance() != Alliance.RED) tracker.setAlliance(Alliance.RED);
        tracker.updateStationary(BENCH_POSE, 0);
        showCamera();
        telemetry.addData("Alliance (X blue / B red)", tracker.alliance());
        telemetry.addData("Turret", hasTurret ? "connected: START moves it to forward" : "not configured");
        showDetections(tracker.latestDetections());
        showTrackerResult();
        telemetry.addLine("\nPress START for the auto-tune and the exposure / gain / decimation controls.");
    }

    @Override
    public void start() {
        if (hasTurret) {
            // The turret feeds the tracker itself (with its measured angle), so it replaces updateStationary.
            turret = new Turret(hardwareMap, () -> BENCH_POSE, tracker);
            turret.holdAngle(turretDeg);
        }
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        lastNanos = now;

        boolean yPressed = gamepad1.y && !lastY;
        lastY = gamepad1.y;
        boolean controls = readControls();

        if (tuning) {
            if (yPressed) cancelTune();
            else tuneStep(dt);
        } else {
            if (controls) {
                if (yPressed) startTune();
                handleManualControls();
            }
            handleTurretJog();
        }

        if (turret != null) turret.update();
        else tracker.updateStationary(BENCH_POSE, 0);

        showCamera();
        if (!message.isEmpty()) telemetry.addData("Result", message);
        if (tuning) {
            showTuneProgress();
        } else {
            if (haveResults) showTuneTable();
            telemetry.addData("Alliance", tracker.alliance());
            showDetections(tracker.latestDetections());
            showTrackerResult();
            telemetry.addLine("\nY = auto-tune. dpad = exposure / gain, X = save them, A = decimation"
                    + (turret != null ? ", bumpers = turn turret." : "."));
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Camera controls
    // ------------------------------------------------------------------------------------------------------------

    /** Grab the camera's exposure / gain controls once it streams. False until they are available. */
    private boolean readControls() {
        if (cameraControlsRead) return true;
        if (tracker.cameraState() != VisionPortal.CameraState.STREAMING) return false;
        exposureControl = tracker.portal().getCameraControl(ExposureControl.class);
        gainControl = tracker.portal().getCameraControl(GainControl.class);
        if (exposureControl == null || gainControl == null) return false;
        exposureMs = exposureControl.getExposure(TimeUnit.MILLISECONDS);
        minExposureMs = exposureControl.getMinExposure(TimeUnit.MILLISECONDS);
        maxExposureMs = exposureControl.getMaxExposure(TimeUnit.MILLISECONDS);
        gain = gainControl.getGain();
        minGain = gainControl.getMinGain();
        maxGain = gainControl.getMaxGain();
        cameraControlsRead = true;
        return true;
    }

    private void setCamera(long exposure, int newGain) {
        exposureMs = exposure;
        gain = newGain;
        if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
        }
        exposureControl.setExposure(exposureMs, TimeUnit.MILLISECONDS);
        gainControl.setGain(gain);
    }

    private void handleManualControls() {
        long newExposure = exposureMs;
        int newGain = gain;
        if (gamepad1.dpad_up && !lastUp) newExposure = Math.min(exposureMs + 1, maxExposureMs);
        if (gamepad1.dpad_down && !lastDown) newExposure = Math.max(exposureMs - 1, Math.max(minExposureMs, 1));
        if (gamepad1.dpad_right && !lastRight) newGain = Math.min(gain + 10, maxGain);
        if (gamepad1.dpad_left && !lastLeft) newGain = Math.max(gain - 10, minGain);
        if (newExposure != exposureMs || newGain != gain) setCamera(newExposure, newGain);
        if (gamepad1.x && !lastX) save("Saved the current settings.");
        if (gamepad1.a && !lastA) {
            decimationIndex = (decimationIndex + 1) % DECIMATIONS.length;
            tracker.setDecimation(DECIMATIONS[decimationIndex]);
        }
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastX = gamepad1.x;
        lastA = gamepad1.a;
    }

    private void handleTurretJog() {
        if (turret == null) return;
        if (gamepad1.left_bumper && !lastLb) turretDeg += JOG_DEG;
        if (gamepad1.right_bumper && !lastRb) turretDeg -= JOG_DEG;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
        turretDeg = Range.clip(turretDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        turret.holdAngle(turretDeg);
    }

    /** Make the settings live for every OpMode until the app restarts, and write them out for pasting. */
    private void save(String what) {
        EXPOSURE_MS = (int) exposureMs;
        GAIN = gain;
        StringBuilder text = new StringBuilder();
        text.append(String.format(Locale.US, "// Camera Bench Test: %s Decimation %.0f, %s. Paste into"
                        + " TurretConstants.java.\n", what, DECIMATIONS[decimationIndex],
                turret != null && haveResults ? "tuned with the turret swinging" : "camera held still"));
        text.append(String.format(Locale.US, "public static int EXPOSURE_MS = %d;\n", EXPOSURE_MS));
        text.append(String.format(Locale.US, "public static int GAIN = %d;\n", GAIN));
        if (haveResults) {
            text.append("// Auto-tune scores (average share of the cluster's tags found per frame):\n");
            text.append("//   exposure ms: gains ");
            for (int g : tuneGains) text.append(String.format(Locale.US, "%6d", g));
            text.append('\n');
            for (int e = 0; e < tuneExposures.length; e++) {
                text.append(String.format(Locale.US, "//   %2d ms:           ", tuneExposures[e]));
                for (int g = 0; g < tuneGains.length; g++) {
                    text.append(String.format(Locale.US, "%6.0f", 100 * scores[e][g]));
                }
                text.append('\n');
            }
        }
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(text.toString());
            message = what + " Exposure " + EXPOSURE_MS + " ms, gain " + GAIN
                    + " (live until restart) written to " + file + ".";
        } catch (IOException e) {
            message = what + " Live, but could not write " + file + ": " + e.getMessage();
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Auto-tune
    // ------------------------------------------------------------------------------------------------------------

    private void startTune() {
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : tracker.latestDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (best == null || c.percentClusterFound > best.percentClusterFound) best = c;
        }
        if (best == null) {
            message = "No cluster in view: aim the camera at a HIVE CELL (bumpers turn the turret), then Y.";
            return;
        }
        targetCluster = best.metadata.name;

        List<Integer> exposures = new ArrayList<>();
        for (int e : TUNE_EXPOSURES_MS) {
            if (e >= Math.max(minExposureMs, 1) && e <= maxExposureMs && !exposures.contains(e)) exposures.add(e);
        }
        if (exposures.isEmpty()) {
            message = "None of TUNE_EXPOSURES_MS fits the camera's range " + minExposureMs + "-" + maxExposureMs;
            return;
        }
        tuneExposures = new int[exposures.size()];
        for (int i = 0; i < tuneExposures.length; i++) tuneExposures[i] = exposures.get(i);
        int steps = maxGain > minGain ? Math.max(1, GAIN_STEPS) : 1;
        tuneGains = new int[steps];
        for (int i = 0; i < steps; i++) {
            tuneGains[i] = steps == 1 ? gain
                    : (int) Math.round(minGain + (double) i * (maxGain - minGain) / (steps - 1));
        }
        scores = new double[tuneExposures.length][tuneGains.length];
        frames = new int[tuneExposures.length][tuneGains.length];

        oldMode = exposureControl.getMode();
        oldExposureMs = exposureMs;
        oldGain = gain;

        if (turret != null) {
            // Center the swing on the cluster so it stays in view.
            swingCenter = Range.clip(turret.measuredDegrees() + Math.toDegrees(HiveTracker.measure(best).bearing),
                    MIN_ANGLE_DEG + SWING_DEG, MAX_ANGLE_DEG - SWING_DEG);
        }
        tuning = true;
        haveResults = false;
        tuneIndex = 0;
        tuneTime = 0;
        beginSetting();
        message = "";
    }

    private void beginSetting() {
        int e = tuneIndex / tuneGains.length, g = tuneIndex % tuneGains.length;
        setCamera(tuneExposures[e], tuneGains[g]);
        stepTime = 0;
        resent = false;
        scoreSum = 0;
        frameCount = 0;
        lastFrame = tracker.latestDetections();
    }

    private void tuneStep(double dt) {
        stepTime += dt;
        tuneTime += dt;
        if (turret != null) {
            double phase = 2 * Math.PI * tuneTime / TUNE_COLLECT_SEC;
            turret.holdAngle(swingCenter + SWING_DEG * Math.sin(phase));
        }
        // The camera can drop a setting sent right after switching to manual; send it once more.
        if (!resent && stepTime > 0.1) {
            setCamera(exposureMs, gain);
            resent = true;
        }

        List<AprilTagDetection> frame = tracker.latestDetections();
        if (frame != lastFrame) {
            lastFrame = frame;
            if (stepTime >= TUNE_SETTLE_SEC) {
                frameCount++;
                scoreSum += targetScore(frame);
            }
        }
        if (stepTime < TUNE_SETTLE_SEC + TUNE_COLLECT_SEC) return;

        int e = tuneIndex / tuneGains.length, g = tuneIndex % tuneGains.length;
        scores[e][g] = frameCount == 0 ? 0 : scoreSum / frameCount;
        frames[e][g] = frameCount;
        tuneIndex++;
        if (tuneIndex < tuneExposures.length * tuneGains.length) beginSetting();
        else finishTune();
    }

    /** Share of the target cluster's tags found in this frame (0 if it wasn't found). */
    private double targetScore(List<AprilTagDetection> frame) {
        for (AprilTagDetection d : frame) {
            if (d instanceof AprilTagClusterDetection
                    && ((AprilTagClusterDetection) d).metadata.name.equals(targetCluster)) {
                return ((AprilTagClusterDetection) d).percentClusterFound / 100.0;
            }
        }
        return 0;
    }

    private void finishTune() {
        tuning = false;
        haveResults = true;
        if (turret != null) turret.holdAngle(turretDeg);

        double best = 0;
        for (double[] row : scores) for (double s : row) best = Math.max(best, s);
        if (best < MIN_SCORE) {
            restoreOld();
            message = String.format(Locale.US, "Best score only %.0f%%: nothing applied. Move closer, check the"
                    + " lighting, or lower SWING_DEG.", 100 * best);
            return;
        }
        // Shortest exposure, then lowest gain, that ties the best.
        int bestE = -1, bestG = -1;
        for (int e = 0; e < tuneExposures.length && bestE < 0; e++) {
            for (int g = 0; g < tuneGains.length; g++) {
                if (scores[e][g] >= best - TIE) {
                    bestE = e;
                    bestG = g;
                    break;
                }
            }
        }
        // One step of headroom for a darker venue, if it costs nothing here.
        boolean headroom = bestE + 1 < tuneExposures.length && scores[bestE + 1][bestG] >= best - TIE;
        if (headroom) bestE++;
        setCamera(tuneExposures[bestE], tuneGains[bestG]);
        save(String.format(Locale.US, "Auto-tuned on %s: score %.0f%%%s.", targetCluster,
                100 * scores[bestE][bestG], headroom ? " (one exposure step of headroom)" : ""));
    }

    private void cancelTune() {
        tuning = false;
        if (turret != null) turret.holdAngle(turretDeg);
        restoreOld();
        message = "Auto-tune cancelled; old settings back.";
    }

    private void restoreOld() {
        if (oldMode != null && oldMode != ExposureControl.Mode.Manual) {
            exposureControl.setMode(oldMode);
            exposureMs = exposureControl.getExposure(TimeUnit.MILLISECONDS);
            gain = oldGain;
            gainControl.setGain(gain);
        } else {
            setCamera(oldExposureMs, oldGain);
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Telemetry
    // ------------------------------------------------------------------------------------------------------------

    private void showCamera() {
        telemetry.addData("Camera", "%s  %.0f fps  decimation %.0f",
                tracker.cameraState(), tracker.portal().getFps(), DECIMATIONS[decimationIndex]);
        if (cameraControlsRead) {
            telemetry.addData("Exposure / gain", "%d ms (%d-%d) / %d (%d-%d)",
                    exposureMs, minExposureMs, maxExposureMs, gain, minGain, maxGain);
            telemetry.addData("In TurretConstants now", "EXPOSURE_MS %d, GAIN %d", EXPOSURE_MS, GAIN);
        }
    }

    private void showTuneProgress() {
        int total = tuneExposures.length * tuneGains.length;
        int e = tuneIndex / tuneGains.length, g = tuneIndex % tuneGains.length;
        telemetry.addData("AUTO-TUNE", "%d of %d: exposure %d ms, gain %d  (Y = cancel)", tuneIndex + 1, total,
                tuneExposures[e], tuneGains[g]);
        telemetry.addData("Target", "%s, %s", targetCluster,
                turret != null ? String.format(Locale.US, "turret swinging +/-%.0f deg", SWING_DEG) : "camera still");
        telemetry.addData("This setting so far", "%.0f%% over %d frames",
                frameCount == 0 ? 0 : 100 * scoreSum / frameCount, frameCount);
        telemetry.addLine("Keep the camera's view of the tags clear.");
        showTuneTable();
    }

    /** Score grid: rows = exposure, columns = gain, in % of the cluster's tags found per frame. */
    private void showTuneTable() {
        StringBuilder header = new StringBuilder("exp \\ gain");
        for (int gv : tuneGains) header.append(String.format(Locale.US, "%6d", gv));
        telemetry.addLine("\n==== Auto-tune scores (% of tags found per frame)");
        telemetry.addLine(header.toString());
        for (int e = 0; e < tuneExposures.length; e++) {
            StringBuilder row = new StringBuilder(String.format(Locale.US, "%4d ms   ", tuneExposures[e]));
            for (int g = 0; g < tuneGains.length; g++) {
                int index = e * tuneGains.length + g;
                if (tuning && index >= tuneIndex) row.append("     -");
                else row.append(String.format(Locale.US, "%6.0f", 100 * scores[e][g]));
            }
            telemetry.addLine(row.toString());
        }
    }

    private void showDetections(List<AprilTagDetection> detections) {
        telemetry.addLine(String.format(Locale.US, "\n==== Detections: %d", detections.size()));
        for (AprilTagDetection d : detections) {
            String label;
            String extra = "";
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                label = c.metadata.name;
                extra = String.format(Locale.US, "  %d%% of tags", c.percentClusterFound);
            } else if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                label = s.metadata != null ? "tag " + s.id + " (" + s.metadata.name + ")" : "unknown tag " + s.id;
            } else {
                label = d.getClass().getSimpleName();
            }
            telemetry.addLine(String.format("-- %s%s", label, extra));
            telemetry.addLine(String.format(Locale.US, "   raw range %.1f in  bearing %.1f°  elevation %.1f°",
                    d.ftcPose.range, Math.toDegrees(d.ftcPose.bearing), Math.toDegrees(d.ftcPose.elevation)));

            HiveTracker.Measurement m = HiveTracker.measure(d);
            telemetry.addLine(String.format(Locale.US, "   turret frame: fwd %.1f  left %.1f  height %.1f in",
                    m.forward, m.left, m.height));
            telemetry.addLine(String.format(Locale.US, "   horizontal %.1f in at %.1f° (turn turret this way to"
                    + " center it)", m.range, Math.toDegrees(m.bearing)));

            if (d instanceof AprilTagClusterDetection) {
                Boolean raised = HiveTracker.isRaisedHeight(m.height);
                String state = raised == null ? "AMBIGUOUS (near threshold)" : raised ? "RAISED" : "LOWERED";
                boolean ours = tracker.alliance().ownsCluster(((AprilTagClusterDetection) d).metadata.name);
                telemetry.addLine(String.format("   -> %s, %s", state, ours ? "OUR alliance" : "other alliance"));
            }
        }
    }

    private void showTrackerResult() {
        double[] aim = tracker.aimPoint();
        double[] correction = tracker.correction();
        double heading = BENCH_POSE.heading();
        double pivotX = BENCH_POSE.x() + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
        double pivotY = BENCH_POSE.y() + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);
        double aimDeg = Math.toDegrees(Angle.normalizeSigned(Math.atan2(aim[1] - pivotY, aim[0] - pivotX) - heading));

        telemetry.addLine("\n==== Tracker (robot assumed still at BENCH_POSE)");
        telemetry.addData("Raised CELL", "%s  (camera confirmed: %b)", tracker.raisedCell(), tracker.hasSeenHive());
        telemetry.addData("Last sighting", "%s  h=%.1f in  %.1f s ago",
                tracker.lastSeenCell(), tracker.lastSeenHeight(), tracker.secondsSinceSeen());
        telemetry.addData("Aim point (field)", "(%.1f, %.1f)", aim[0], aim[1]);
        telemetry.addData("Correction", "(%.1f, %.1f)  (only meaningful with the bench at BENCH_POSE on a field)",
                correction[0], correction[1]);
        telemetry.addData("Turret would point", "%.1f° (0 = forward, + = left)", aimDeg);
        if (turret != null) telemetry.addData("Turret measured", "%.1f°", turret.measuredDegrees());
    }

    @Override
    public void stop() {
        if (tracker != null) tracker.closeInBackground(); // quick stop(): see Robot.stop
    }
}
