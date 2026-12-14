package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Measures CAMERA_PITCH_DEG and the turret zero (SERVO_A/B_ZERO) from the real HIVE tags. CAMERA_UPSIDE_DOWN is
 * taken from TurretConstants as it is (the camera is mounted upside down).
 * The lens position (CAMERA_FORWARD, CAMERA_LEFT, CAMERA_HEIGHT) is taken from TurretConstants as exact (it comes
 * from the CAD); set FIT_POSITION to fit forward/left too.
 *
 * How it works: at each spot ("station") the turret stops at several angles around the HIVE and records every
 * cluster sighting together with the robot pose (Pinpoint) and the turret angle (servo A's feedback). A CELL does
 * not move, so with the right mount numbers every sighting of it lands on the same field point. The fit looks for
 * the mount numbers that make each CELL's sightings agree best. The CELL positions themselves are unknowns too,
 * so the HIVE estimates in TurretConstants don't bias the result.
 *
 * What it can't separate:
 *  - CAMERA_HEIGHT: raising the camera looks the same as lowering every CELL, so it is never fitted. The CELL
 *    heights it reports use it.
 *  - Camera yaw vs turret zero: a camera aimed 2 deg left of the shooter looks the same as a turret pointing 2 deg
 *    right of where it thinks. With YAW_IS_TURRET_ZERO (default) CAMERA_YAW_DEG stays as it is and the fit finds
 *    the turret zero error, which goes into SERVO_A/B_ZERO. That is right if the camera mount is square to the
 *    shooter (the CAD says it is).
 *
 * Steps:
 *  1. Push the robot's back flat against the audience wall, facing the far wall, at
 *     START_POSE. The heading must be right (the wall does that); x/y only move the reported CELL positions.
 *  2. Init: X = blue, B = red, dpad = which CELL is raised (only used to point the turret while driving).
 *  3. Drive to a spot (left stick / right stick, slow) where the camera sees the HIVE, stop, press A. The turret
 *     sweeps SWEEP_OFFSETS_DEG around the tags it sees; keep clear until "Station done".
 *  4. Repeat for at least MIN_STATIONS spots: near (about 20 in.) to far (about 75 in.) from the CELLs, and from
 *     two directions (in front of the HIVE and off to its side). More spread = better numbers.
 *  5. Y = fit. Check the RMS (under about 1 in. is good) and the +/- values. X = apply: the numbers go live and
 *     to /sdcard/FIRST/TurretCameraCalibration.txt as paste-ready lines; copy them into TurretConstants.java.
 *  Dpad left = drop the last station, back = start over.
 */
@TeleOp(name = "Turret Camera Calibration", group = "Test")
public class TurretCameraCalibration extends OpMode {
    /** Robot back flat against the audience wall, facing the far wall. Only the heading has to be exact. */
    public static Pose START_POSE = new Pose(58.5, 9, Math.toRadians(90));
    /** Turret stops at each station, in degrees around the direction of the tags. */
    public static double[] SWEEP_OFFSETS_DEG = {-20, -10, 0, 10, 20};
    /** Wait this long after the turret arrives before recording (servo settling, camera latency). */
    public static double SETTLE_SEC = 0.6;
    /** Record for this long at each turret stop. */
    public static double COLLECT_SEC = 0.6;
    /** The turret has arrived when its feedback is this close to the command. */
    public static double ARRIVED_DEG = 1.0;
    /** Give up waiting for the turret after this long (stuck against a limit) and record anyway. */
    public static double ARRIVE_TIMEOUT_SEC = 2.0;
    /** The robot counts as still below this speed. */
    public static double STILL_IN_PER_SEC = 0.5;
    /** Ignore cluster sightings with fewer of their 4 tags found than this. */
    public static int MIN_PERCENT_FOUND = 50;
    public static int MIN_STATIONS = 4;
    public static double DRIVE_SCALE = 0.5;
    /** Put the fitted yaw into the turret zeros (camera square to the shooter) instead of CAMERA_YAW_DEG. */
    public static boolean YAW_IS_TURRET_ZERO = true;
    /** Also fit CAMERA_FORWARD / CAMERA_LEFT. Off: they are the CAD values in TurretConstants, taken as exact. */
    public static boolean FIT_POSITION = false;
    /** Sightings farther than this many times the RMS from their CELL are dropped before the final fit. */
    public static double OUTLIER_RMS = 3.0;

    private static final String FILE_NAME = "TurretCameraCalibration.txt";

    private enum Phase { DRIVE, SWEEP, FITTED }

    /** One cluster sighting: raw ftcPose, plus where the robot and turret were. */
    private static final class Sample {
        final String cluster;
        final double x, y, z;
        final double robotX, robotY, heading, turretDeg;
        final int station;

        Sample(String cluster, double x, double y, double z, Pose pose, double turretDeg, int station) {
            this.cluster = cluster;
            this.x = x;
            this.y = y;
            this.z = z;
            this.robotX = pose.x();
            this.robotY = pose.y();
            this.heading = pose.heading();
            this.turretDeg = turretDeg;
            this.station = station;
        }
    }

    /** A fit: params = {forward, left, pitch deg, yaw deg}. */
    private static final class Fit {
        boolean upsideDown;
        double[] params;
        double[] stdErr;
        double rms;
        int used, dropped;
        Map<String, double[]> cells = new LinkedHashMap<>();
    }

    private Alliance alliance = Alliance.RED;
    private HiveTracker.Cell startRaised = HiveTracker.startingRaisedCell(Alliance.RED);
    private Follower follower;
    private Turret turret;

    private final List<Sample> samples = new ArrayList<>();
    private int stations = 0;
    private Phase phase = Phase.DRIVE;
    private String message = "";

    // Sweep state
    private double[] sweepAngles;
    private int sweepIndex;
    private double phaseTime;
    private boolean arrived;
    private int stationSamples;
    private List<AprilTagDetection> lastFrame;

    // Robot speed from pose changes
    private Pose lastPose;
    private double speed;

    private Fit fit;
    private boolean applied;
    private boolean lastA, lastY, lastX, lastLeft, lastBack;
    private long lastNanos;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            startRaised = HiveTracker.startingRaisedCell(alliance);
        }
        if (gamepad1.b && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            startRaised = HiveTracker.startingRaisedCell(alliance);
        }
        if (gamepad1.dpad_up) startRaised = HiveTracker.Cell.SCORING;
        if (gamepad1.dpad_down) startRaised = HiveTracker.Cell.AUDIENCE;
        telemetry.addLine("Back flat against the audience wall, facing the far wall, at START_POSE.");
        telemetry.addData("START_POSE", "(%.1f, %.1f) heading %.0f", START_POSE.x(), START_POSE.y(),
                Math.toDegrees(START_POSE.heading()));
        telemetry.addData("Lens position (" + (FIT_POSITION ? "start values" : "fixed, from CAD") + ")",
                "forward %.2f  left %.2f  height %.2f in", CAMERA_FORWARD, CAMERA_LEFT, CAMERA_HEIGHT);
        telemetry.addData("CAMERA_UPSIDE_DOWN (fixed)", CAMERA_UPSIDE_DOWN);
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Raised CELL (dpad, for pointing only)", startRaised);
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance, 0);
        tracker.setRaisedCell(startRaised);
        turret = new Turret(hardwareMap, follower::pose, tracker);
        turret.track();
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        lastNanos = now;

        boolean a = gamepad1.a && !lastA;
        boolean y = gamepad1.y && !lastY;
        boolean x = gamepad1.x && !lastX;
        boolean left = gamepad1.dpad_left && !lastLeft;
        boolean back = gamepad1.back && !lastBack;
        lastA = gamepad1.a;
        lastY = gamepad1.y;
        lastX = gamepad1.x;
        lastLeft = gamepad1.dpad_left;
        lastBack = gamepad1.back;

        if (phase == Phase.DRIVE) {
            // Pedro wants strafe positive to the LEFT and turn positive counterclockwise; stick x is positive right.
            follower.manual(-gamepad1.left_stick_y * DRIVE_SCALE, -gamepad1.left_stick_x * DRIVE_SCALE,
                    -gamepad1.right_stick_x * DRIVE_SCALE);
        } else {
            follower.manual(0, 0, 0);
        }
        follower.update();
        turret.update();
        updateSpeed(dt);

        switch (phase) {
            case DRIVE:
                if (a) startSweep();
                if (y) runFit();
                if (left) dropLastStation();
                if (back) clearAll();
                break;
            case SWEEP:
                sweep(dt);
                break;
            case FITTED:
                if (x && !applied) apply();
                if (a || y || left || back) {
                    // Back to collecting (more stations, or a refit).
                    phase = Phase.DRIVE;
                    turret.track();
                    if (left) dropLastStation();
                    if (back) clearAll();
                    if (y) runFit();
                    if (a) startSweep();
                }
                break;
        }

        showTelemetry();
    }

    // ------------------------------------------------------------------------------------------------------------
    // Collecting
    // ------------------------------------------------------------------------------------------------------------

    private void startSweep() {
        if (applied) {
            message = "Numbers were applied: restart the OpMode before collecting again (old sightings used the old"
                    + " turret zero).";
            return;
        }
        AprilTagClusterDetection best = bestCluster(turret.tracker().latestDetections());
        if (best == null) {
            message = "No HIVE tags in view: turn or drive until the camera sees a CELL, then press A.";
            return;
        }
        double center = turret.measuredDegrees() + Math.toDegrees(HiveTracker.measure(best).bearing);
        sweepAngles = new double[SWEEP_OFFSETS_DEG.length];
        for (int i = 0; i < sweepAngles.length; i++) {
            sweepAngles[i] = Range.clip(center + SWEEP_OFFSETS_DEG[i], MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        }
        sweepIndex = 0;
        stationSamples = 0;
        beginStop();
        phase = Phase.SWEEP;
        message = "Sweeping: keep clear of the robot.";
    }

    private void beginStop() {
        turret.holdAngle(sweepAngles[sweepIndex]);
        phaseTime = 0;
        arrived = false;
        lastFrame = turret.tracker().latestDetections();
    }

    private void sweep(double dt) {
        phaseTime += dt;
        if (!arrived) {
            boolean there = Math.abs(turret.commandedDegrees() - turret.measuredDegrees()) < ARRIVED_DEG;
            if ((there && speed < STILL_IN_PER_SEC) || phaseTime > ARRIVE_TIMEOUT_SEC) {
                arrived = true;
                phaseTime = 0;
            }
            return;
        }
        if (phaseTime < SETTLE_SEC) {
            lastFrame = turret.tracker().latestDetections();
            return;
        }
        List<AprilTagDetection> frame = turret.tracker().latestDetections();
        if (frame != lastFrame) {
            lastFrame = frame;
            record(frame);
        }
        if (phaseTime >= SETTLE_SEC + COLLECT_SEC) {
            sweepIndex++;
            if (sweepIndex < sweepAngles.length) {
                beginStop();
            } else {
                finishStation();
            }
        }
    }

    private void record(List<AprilTagDetection> frame) {
        Pose pose = follower.pose();
        double turretDeg = turret.measuredDegrees();
        for (AprilTagDetection d : frame) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.percentClusterFound < MIN_PERCENT_FOUND) continue;
            samples.add(new Sample(c.metadata.name, d.ftcPose.x, d.ftcPose.y, d.ftcPose.z, pose, turretDeg,
                    stations));
            stationSamples++;
        }
    }

    private void finishStation() {
        phase = Phase.DRIVE;
        turret.track();
        if (stationSamples == 0) {
            message = "Station had no usable sightings; not counted. Move so the tags stay in view and try again.";
            return;
        }
        stations++;
        message = String.format(Locale.US, "Station %d done (%d sightings). %s", stations, stationSamples,
                stations < MIN_STATIONS ? "Drive to a new spot and press A." : "Add more spots, or Y = fit.");
    }

    private void dropLastStation() {
        if (stations == 0) return;
        int last = stations - 1;
        for (int i = samples.size() - 1; i >= 0; i--) {
            if (samples.get(i).station == last) samples.remove(i);
        }
        stations--;
        message = "Dropped station " + (last + 1) + ".";
    }

    private void clearAll() {
        samples.clear();
        stations = 0;
        fit = null;
        message = "Cleared. Push the robot back against the wall at START_POSE and restart if it has moved far.";
    }

    private static AprilTagClusterDetection bestCluster(List<AprilTagDetection> detections) {
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (best == null || c.percentClusterFound > best.percentClusterFound) best = c;
        }
        return best;
    }

    private void updateSpeed(double dt) {
        Pose pose = follower.pose();
        if (lastPose != null && dt > 0) {
            double v = Math.hypot(pose.x() - lastPose.x(), pose.y() - lastPose.y()) / dt;
            speed += (v - speed) * Math.min(1, dt / 0.1);
        }
        lastPose = pose;
    }

    // ------------------------------------------------------------------------------------------------------------
    // Fitting
    // ------------------------------------------------------------------------------------------------------------

    private void runFit() {
        if (stations < 2) {
            message = "Need at least 2 stations (" + MIN_STATIONS + "+ recommended).";
            return;
        }
        Fit result = fitAll(CAMERA_UPSIDE_DOWN);
        if (result == null) {
            message = "Fit failed: not enough sightings of any one CELL from different spots.";
            return;
        }
        fit = result;
        applied = false;
        phase = Phase.FITTED;
        message = stations < MIN_STATIONS
                ? "Fitted with only " + stations + " stations: add more for trustworthy numbers."
                : "Fitted. X = apply and write " + FILE_NAME + ".";
    }

    /** Fit, drop outliers, fit again. */
    private Fit fitAll(boolean upsideDown) {
        List<Sample> use = usable(samples);
        if (use.size() < 6) return null;
        // p = {forward, left, pitch, p3}; p3 = turret zero error (deg) with YAW_IS_TURRET_ZERO, else camera yaw.
        double[] start = {CAMERA_FORWARD, CAMERA_LEFT, CAMERA_PITCH_DEG, YAW_IS_TURRET_ZERO ? 0 : CAMERA_YAW_DEG};
        double[] p = solve(use, start, upsideDown);
        double rms = rms(use, p, upsideDown);

        List<Sample> kept = new ArrayList<>();
        Map<String, double[]> cells = cellMeans(use, p, upsideDown);
        for (Sample s : use) {
            double[] f = fieldPoint(s, p, upsideDown);
            double[] c = cells.get(s.cluster);
            double err = Math.sqrt(sq(f[0] - c[0]) + sq(f[1] - c[1]) + sq(f[2] - c[2]));
            if (err <= OUTLIER_RMS * Math.max(rms, 0.25)) kept.add(s);
        }
        kept = usable(kept);
        if (kept.size() >= 6 && kept.size() < use.size()) p = solve(kept, p, upsideDown);
        else kept = use;

        Fit result = new Fit();
        result.upsideDown = upsideDown;
        result.params = p;
        result.used = kept.size();
        result.dropped = samples.size() - kept.size();
        result.rms = rms(kept, p, upsideDown);
        result.cells = cellMeans(kept, p, upsideDown);
        result.stdErr = stdErr(kept, p, upsideDown, result.cells.size());
        return result;
    }

    /** Only CELLs seen at least twice count; a single sighting can't disagree with anything. */
    private static List<Sample> usable(List<Sample> in) {
        Map<String, Integer> counts = new LinkedHashMap<>();
        for (Sample s : in) counts.put(s.cluster, counts.containsKey(s.cluster) ? counts.get(s.cluster) + 1 : 1);
        List<Sample> out = new ArrayList<>();
        for (Sample s : in) if (counts.get(s.cluster) >= 2) out.add(s);
        return out;
    }

    /** Which of the 4 params the fit may change. */
    private static boolean[] free() {
        return new boolean[]{FIT_POSITION, FIT_POSITION, true, true};
    }

    /** Field position (x, y, height) of the CELL opening this sighting implies, for mount params p. */
    private static double[] fieldPoint(Sample s, double[] p, boolean upsideDown) {
        double yaw = YAW_IS_TURRET_ZERO ? CAMERA_YAW_DEG : p[3];
        // A turret zero error e means the turret really pointed at (measured + e).
        double turretDeg = s.turretDeg + (YAW_IS_TURRET_ZERO ? p[3] : 0);
        double[] t = HiveTracker.cameraToTurret(s.x, s.y, s.z, p[0], p[1], CAMERA_HEIGHT, p[2], yaw, upsideDown);
        double h = s.heading;
        double th = h + Math.toRadians(turretDeg);
        double pivotX = s.robotX + TURRET_OFFSET_X * Math.cos(h) - TURRET_OFFSET_Y * Math.sin(h);
        double pivotY = s.robotY + TURRET_OFFSET_X * Math.sin(h) + TURRET_OFFSET_Y * Math.cos(h);
        return new double[]{
                pivotX + t[0] * Math.cos(th) - t[1] * Math.sin(th),
                pivotY + t[0] * Math.sin(th) + t[1] * Math.cos(th),
                t[2]};
    }

    private static Map<String, double[]> cellMeans(List<Sample> use, double[] p, boolean upsideDown) {
        Map<String, double[]> sums = new LinkedHashMap<>();
        for (Sample s : use) {
            double[] f = fieldPoint(s, p, upsideDown);
            double[] sum = sums.get(s.cluster);
            if (sum == null) {
                sum = new double[4];
                sums.put(s.cluster, sum);
            }
            sum[0] += f[0];
            sum[1] += f[1];
            sum[2] += f[2];
            sum[3]++;
        }
        for (double[] sum : sums.values()) {
            sum[0] /= sum[3];
            sum[1] /= sum[3];
            sum[2] /= sum[3];
        }
        return sums;
    }

    /** Each sighting minus its CELL's mean position (the best CELL position for these params). */
    private static double[] residuals(List<Sample> use, double[] p, boolean upsideDown) {
        Map<String, double[]> cells = cellMeans(use, p, upsideDown);
        double[] r = new double[use.size() * 3];
        for (int i = 0; i < use.size(); i++) {
            Sample s = use.get(i);
            double[] f = fieldPoint(s, p, upsideDown);
            double[] c = cells.get(s.cluster);
            r[3 * i] = f[0] - c[0];
            r[3 * i + 1] = f[1] - c[1];
            r[3 * i + 2] = f[2] - c[2];
        }
        return r;
    }

    private static double sumSquares(double[] r) {
        double sum = 0;
        for (double v : r) sum += v * v;
        return sum;
    }

    /** RMS distance (inches) of the sightings from their CELL. */
    private static double rms(List<Sample> use, double[] p, boolean upsideDown) {
        return Math.sqrt(sumSquares(residuals(use, p, upsideDown)) / use.size());
    }

    /** Numeric Jacobian of the residuals (central differences). */
    private static double[][] jacobian(List<Sample> use, double[] p, boolean upsideDown) {
        double[] steps = {0.01, 0.01, 0.01, 0.01};
        boolean[] free = free();
        double[][] j = new double[use.size() * 3][p.length];
        for (int k = 0; k < p.length; k++) {
            if (!free[k]) continue;
            double[] plus = p.clone();
            double[] minus = p.clone();
            plus[k] += steps[k];
            minus[k] -= steps[k];
            double[] rp = residuals(use, plus, upsideDown);
            double[] rm = residuals(use, minus, upsideDown);
            for (int i = 0; i < rp.length; i++) j[i][k] = (rp[i] - rm[i]) / (2 * steps[k]);
        }
        return j;
    }

    /** Levenberg-Marquardt over the free mount params (the fixed ones get a zero step). */
    private static double[] solve(List<Sample> use, double[] start, boolean upsideDown) {
        boolean[] free = free();
        double[] p = start.clone();
        double cost = sumSquares(residuals(use, p, upsideDown));
        double lambda = 1e-3;
        for (int iter = 0; iter < 100; iter++) {
            double[] r = residuals(use, p, upsideDown);
            double[][] j = jacobian(use, p, upsideDown);
            int n = p.length;
            double[][] jtj = new double[n][n];
            double[] jtr = new double[n];
            for (int i = 0; i < r.length; i++) {
                for (int a = 0; a < n; a++) {
                    jtr[a] += j[i][a] * r[i];
                    for (int b = 0; b < n; b++) jtj[a][b] += j[i][a] * j[i][b];
                }
            }
            boolean improved = false;
            while (lambda < 1e8) {
                double[][] m = new double[n][n];
                double[] rhs = new double[n];
                for (int a = 0; a < n; a++) {
                    for (int b = 0; b < n; b++) m[a][b] = jtj[a][b];
                    m[a][a] += lambda * Math.max(jtj[a][a], 1e-9);
                    rhs[a] = -jtr[a];
                    if (!free[a]) {
                        for (int b = 0; b < n; b++) m[a][b] = m[b][a] = 0;
                        m[a][a] = 1;
                        rhs[a] = 0;
                    }
                }
                double[] step = solveLinear(m, rhs);
                if (step == null) {
                    lambda *= 10;
                    continue;
                }
                double[] next = p.clone();
                for (int a = 0; a < n; a++) next[a] += step[a];
                double nextCost = sumSquares(residuals(use, next, upsideDown));
                if (nextCost < cost) {
                    double change = cost - nextCost;
                    p = next;
                    cost = nextCost;
                    lambda = Math.max(lambda / 10, 1e-9);
                    improved = true;
                    if (change < 1e-9 * Math.max(cost, 1e-9)) return p;
                    break;
                }
                lambda *= 10;
            }
            if (!improved) break;
        }
        return p;
    }

    /** Rough 1-sigma uncertainty of each param (sightings within a stop are correlated, so it is optimistic). */
    private static double[] stdErr(List<Sample> use, double[] p, boolean upsideDown, int cellCount) {
        double[] r = residuals(use, p, upsideDown);
        double[][] j = jacobian(use, p, upsideDown);
        boolean[] free = free();
        int n = p.length;
        int freeCount = 0;
        for (boolean f : free) if (f) freeCount++;
        double[][] jtj = new double[n][n];
        for (int i = 0; i < r.length; i++) {
            for (int a = 0; a < n; a++) {
                for (int b = 0; b < n; b++) jtj[a][b] += j[i][a] * j[i][b];
            }
        }
        for (int a = 0; a < n; a++) {
            if (!free[a]) jtj[a][a] = 1;  // fixed: its row and column are already zero
        }
        int dof = Math.max(1, r.length - freeCount - 3 * cellCount);
        double sigma2 = sumSquares(r) / dof;
        double[] out = new double[n];
        double[][] inv = invert(jtj);
        for (int a = 0; a < n; a++) {
            if (!free[a]) out[a] = 0;
            else out[a] = inv == null || inv[a][a] < 0 ? Double.NaN : Math.sqrt(sigma2 * inv[a][a]);
        }
        return out;
    }

    private static double[] solveLinear(double[][] m, double[] rhs) {
        int n = rhs.length;
        double[][] a = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(m[i], 0, a[i], 0, n);
            a[i][n] = rhs[i];
        }
        for (int col = 0; col < n; col++) {
            int pivot = col;
            for (int row = col + 1; row < n; row++) {
                if (Math.abs(a[row][col]) > Math.abs(a[pivot][col])) pivot = row;
            }
            if (Math.abs(a[pivot][col]) < 1e-12) return null;
            double[] tmp = a[col];
            a[col] = a[pivot];
            a[pivot] = tmp;
            for (int row = 0; row < n; row++) {
                if (row == col) continue;
                double f = a[row][col] / a[col][col];
                for (int k = col; k <= n; k++) a[row][k] -= f * a[col][k];
            }
        }
        double[] x = new double[n];
        for (int i = 0; i < n; i++) x[i] = a[i][n] / a[i][i];
        return x;
    }

    private static double[][] invert(double[][] m) {
        int n = m.length;
        double[][] inv = new double[n][n];
        for (int c = 0; c < n; c++) {
            double[] e = new double[n];
            e[c] = 1;
            double[] col = solveLinear(m, e);
            if (col == null) return null;
            for (int r = 0; r < n; r++) inv[r][c] = col[r];
        }
        return inv;
    }

    // ------------------------------------------------------------------------------------------------------------
    // Results
    // ------------------------------------------------------------------------------------------------------------

    /** The fit as the constants to use: {forward, left, pitch, cameraYaw, turretZeroErrorDeg}. */
    private double[] resultConstants(Fit f) {
        double[] p = f.params;
        if (!YAW_IS_TURRET_ZERO) return new double[]{p[0], p[1], p[2], p[3], 0};
        return new double[]{p[0], p[1], p[2], CAMERA_YAW_DEG, p[3]};
    }

    /** Turret degrees per unit of servo position (same as Turret). */
    private static double degreesPerUnit(double direction) {
        return direction * AxonServo.RANGE_DEG / TURRET_GEAR_RATIO;
    }

    private void apply() {
        double[] c = resultConstants(fit);
        double oldA = SERVO_A_ZERO, oldB = SERVO_B_ZERO;
        CAMERA_FORWARD = c[0];
        CAMERA_LEFT = c[1];
        CAMERA_PITCH_DEG = c[2];
        CAMERA_YAW_DEG = c[3];
        // The turret really points at (measured + e): shift both zeros so measured = real.
        SERVO_A_ZERO = oldA - c[4] / degreesPerUnit(SERVO_A_DIRECTION);
        SERVO_B_ZERO = oldB - c[4] / degreesPerUnit(SERVO_B_DIRECTION);
        applied = true;
        message = writeFile(c, oldA, oldB);
    }

    private String writeFile(double[] c, double oldA, double oldB) {
        StringBuilder text = new StringBuilder();
        text.append(String.format(Locale.US, "// Turret Camera Calibration: %d stations, %d sightings, RMS %.2f in."
                + " Paste into TurretConstants.java.\n", stations, fit.used, fit.rms));
        String position = FIT_POSITION ? "" : "   // fixed (CAD), not fitted";
        text.append(String.format(Locale.US, "public static double CAMERA_FORWARD = %.2f;%s\n", c[0], position));
        text.append(String.format(Locale.US, "public static double CAMERA_LEFT = %.2f;%s\n", c[1], position));
        text.append(String.format(Locale.US, "public static double CAMERA_PITCH_DEG = %.1f;\n", c[2]));
        text.append(String.format(Locale.US, "public static double CAMERA_YAW_DEG = %.1f;\n", c[3]));
        if (YAW_IS_TURRET_ZERO) {
            text.append(String.format(Locale.US, "public static double SERVO_A_ZERO = %.4f;   // was %.4f\n",
                    SERVO_A_ZERO, oldA));
            text.append(String.format(Locale.US, "public static double SERVO_B_ZERO = %.4f;   // was %.4f\n",
                    SERVO_B_ZERO, oldB));
        }
        text.append(String.format(Locale.US, "// CAMERA_HEIGHT was not fitted: %.2f\n",
                CAMERA_HEIGHT));
        text.append("// CELL openings seen (field inches; x/y assume START_POSE was exact):\n");
        for (Map.Entry<String, double[]> e : fit.cells.entrySet()) {
            double[] v = e.getValue();
            text.append(String.format(Locale.US, "//   %s: x %.1f  y %.1f  height %.1f  (%d sightings)\n",
                    e.getKey(), v[0], v[1], v[2], (int) v[3]));
        }
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(text.toString());
        } catch (IOException ex) {
            return "Applied, but could not write " + file + ": " + ex.getMessage();
        }
        return "Applied (live until the app restarts) and written to " + file + ". Copy it into TurretConstants.";
    }

    private void showTelemetry() {
        telemetry.addData("Phase", phase);
        if (!message.isEmpty()) telemetry.addData("Result", message);
        telemetry.addData("Stations / sightings", "%d / %d", stations, samples.size());

        if (phase == Phase.SWEEP) {
            telemetry.addData("Turret stop", "%d of %d at %.1f deg (measured %.1f)%s", sweepIndex + 1,
                    sweepAngles.length, sweepAngles[sweepIndex], turret.measuredDegrees(),
                    arrived ? (phaseTime < SETTLE_SEC ? ", settling" : ", recording") : ", moving");
            telemetry.addData("Sightings this station", stationSamples);
        }

        if (phase == Phase.FITTED && fit != null) {
            double[] c = resultConstants(fit);
            telemetry.addLine();
            telemetry.addData("RMS (under ~1 in. is good)", "%.2f in  (%d used, %d dropped as outliers)",
                    fit.rms, fit.used, fit.dropped);
            if (FIT_POSITION) {
                telemetry.addData("CAMERA_FORWARD", "%.2f  +/- %.2f  (was %.2f)", c[0], fit.stdErr[0],
                        CAMERA_FORWARD);
                telemetry.addData("CAMERA_LEFT", "%.2f  +/- %.2f  (was %.2f)", c[1], fit.stdErr[1], CAMERA_LEFT);
            } else {
                telemetry.addData("CAMERA_FORWARD / LEFT / HEIGHT", "%.2f / %.2f / %.2f  fixed (CAD)", c[0], c[1],
                        CAMERA_HEIGHT);
            }
            telemetry.addData("CAMERA_PITCH_DEG", "%.1f  +/- %.1f  (was %.1f)", c[2], fit.stdErr[2],
                    CAMERA_PITCH_DEG);
            if (YAW_IS_TURRET_ZERO) {
                telemetry.addData("Turret zero error", "%+.1f deg +/- %.1f  (goes into SERVO_A/B_ZERO)", c[4],
                        fit.stdErr[3]);
            } else {
                telemetry.addData("CAMERA_YAW_DEG", "%.1f  +/- %.1f  (was %.1f)", c[3], fit.stdErr[3],
                        CAMERA_YAW_DEG);
            }
            telemetry.addLine("CELL openings (x/y assume START_POSE was exact):");
            for (Map.Entry<String, double[]> e : fit.cells.entrySet()) {
                double[] v = e.getValue();
                Boolean raised = HiveTracker.isRaisedHeight(v[2]);
                telemetry.addLine(String.format(Locale.US, "  %s: (%.1f, %.1f) height %.1f %s", e.getKey(), v[0],
                        v[1], v[2], raised == null ? "(ambiguous)" : raised ? "(raised)" : "(lowered)"));
            }
            telemetry.addData("Expected heights", "raised %.1f, lowered %.1f (far off = check CAMERA_HEIGHT)",
                    RAISED_CELL_HEIGHT, LOWERED_CELL_HEIGHT);
            telemetry.addLine(applied ? "Applied." : "X = apply and write the file. A = add a station, Y = refit.");
        }

        if (phase == Phase.DRIVE) {
            telemetry.addLine();
            List<AprilTagDetection> seen = turret.tracker().latestDetections();
            int clusters = 0;
            for (AprilTagDetection d : seen) {
                if (!(d instanceof AprilTagClusterDetection)) continue;
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                HiveTracker.Measurement m = HiveTracker.measure(d);
                telemetry.addLine(String.format(Locale.US, "Sees %s: %d%% of tags, %.0f in away, height %.0f",
                        c.metadata.name, c.percentClusterFound, m.range, m.height));
                clusters++;
            }
            if (clusters == 0) telemetry.addLine("No HIVE tags in view.");
            telemetry.addLine("Drive (slow) to a new spot, stop, A = sweep here. Y = fit (after "
                    + MIN_STATIONS + "+ stations). Dpad left = drop last station, back = clear.");
            telemetry.addLine("Spread the spots: about 20 to 75 in. from the CELLs, in front of and beside the HIVE.");
        }

        Pose pose = follower.pose();
        telemetry.addData("Pose", "(%.1f, %.1f) %.0f deg, %.1f in/s", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()), speed);
        telemetry.addData("Turret measured / commanded", "%.1f / %.1f deg", turret.measuredDegrees(),
                turret.commandedDegrees());
    }

    @Override
    public void stop() {
        if (turret != null) turret.tracker().closeInBackground(); // quick stop(): see Robot.stop
    }

    private static double sq(double v) {
        return v * v;
    }
}
