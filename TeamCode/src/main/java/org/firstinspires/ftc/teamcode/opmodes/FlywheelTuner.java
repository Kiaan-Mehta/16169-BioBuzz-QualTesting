package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hardware.AxonServo;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Tunes the flywheel velocity loop (FlywheelConstants KS, KV, KP) on its own, with real balls for KP.
 *
 * Step 1, KS / KV (no balls): the wheel runs at fixed powers ({@link #SWEEP_POWERS}), waits until the speed is
 * steady at each, and records speed and battery voltage. A straight-line fit of (power scaled to 12 V) against
 * speed gives KS (the intercept) and KV (the slope): the feedforward that does almost all the work. It also
 * measures the top speed, so you can see how much headroom the fastest shot in the table has.
 *
 * Step 2, KP (real balls): for each value in {@link #KP_CANDIDATES} the wheel spins up to {@link #TEST_RPM} and
 * holds it (measuring the speed wobble), then you load balls and fire a burst exactly like a match shot (both
 * intake motors for IntakeConstants.FEED_ALL_SEC). It measures how far the wheel drops, how long it takes from the
 * bottom of the last drop until it is steady within READY_TOLERANCE_RPM again, and how far it overshoots. The
 * winner is the fastest recovery that doesn't overshoot more than {@link #MAX_OVERSHOOT_RPM} or wobble more than
 * {@link #MAX_RIPPLE_RPM}. The bursts run without the shot boost (FlywheelConstants.SHOT_BOOST), so the numbers show
 * the feedback alone.
 *
 * With two flywheel motors (FlywheelConstants.MOTOR2_NAME) both get the same power, so the fit covers the pair:
 * rerun both steps when a motor is added or removed. Check each motor's direction in Motor Servo Test first.
 *
 * Results go live (until the app restarts) and to /sdcard/FIRST/FlywheelTuning.txt as paste-ready lines.
 *
 * Before you start: set IntakeConstants.FEED_RPM_B to its final value (the transfer speed changes how hard each
 * ball hits the wheel), aim the robot where balls can fly safely, and keep hands away from the wheel. The turret
 * is held straight ahead and the hood at {@link #HOOD_TEST_DEG}.
 *
 * Controls: A = start / fire / next, B = stop the wheel and go back to the menu, Y = redo the step,
 * left trigger (while waiting to fire) = run the intake to load balls, dpad left = redo the previous KP.
 * Init: dpad up/down = TEST_RPM +/- 100.
 */
@TeleOp(name = "Flywheel Tuner", group = "Test")
public class FlywheelTuner extends OpMode {
    /** Fixed powers for the KS/KV sweep, low to high. */
    public static double[] SWEEP_POWERS = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
    /** Wait at least this long at each sweep power before checking for steady speed. */
    public static double SWEEP_MIN_SEC = 1.5;
    /** Averaging window; two windows in a row within STEADY_RPM = steady. */
    public static double SWEEP_WINDOW_SEC = 0.5;
    public static double STEADY_RPM = 15;
    /** Give up waiting for steady and take the reading anyway. */
    public static double SWEEP_MAX_SEC = 6.0;
    /** Points slower than this are left out of the fit (the wheel barely turns, friction dominates). */
    public static double MIN_FIT_RPM = 300;

    /** KP values tried, in order. */
    public static double[] KP_CANDIDATES = {0, 0.0005, 0.001, 0.002, 0.004};
    /** Bursts fired per KP value (averaged). */
    public static int BURSTS_PER_KP = 1;
    /** Speed for the KP trials: a typical shot. */
    public static double TEST_RPM = 3700;
    /** Hood angle during the trials. */
    public static double HOOD_TEST_DEG = MAX_SHOT_DEG;
    /** At speed this long before measuring the wobble. */
    public static double HOLD_SETTLE_SEC = 0.5;
    /** Measure the wobble (standard deviation of speed) over this long. */
    public static double RIPPLE_SEC = 1.0;
    /** Recovered = within READY_TOLERANCE_RPM continuously for this long. */
    public static double SETTLE_HOLD_SEC = 0.3;
    /** Stop watching a burst this long after the feed ends. */
    public static double RECOVERY_TIMEOUT_SEC = 3.0;
    /** A KP passes only if the wheel overshoots the target by at most this after a burst... */
    public static double MAX_OVERSHOOT_RPM = 50;
    /** ...and wobbles (standard deviation) at most this much while holding speed. */
    public static double MAX_RIPPLE_RPM = 25;

    private static final String FILE_NAME = "FlywheelTuning.txt";

    private enum Phase { MENU, SWEEP, SPIN_UP, HOLD, LOAD, FIRE, DONE }

    /** One KS/KV sweep point. */
    private static final class Point {
        final double power, rpm, volts;
        final boolean steady;

        Point(double power, double rpm, double volts, boolean steady) {
            this.power = power;
            this.rpm = rpm;
            this.volts = volts;
            this.steady = steady;
        }

        /** The power that would hold this speed at NOMINAL_VOLTAGE. */
        double power12() {
            return power * volts / NOMINAL_VOLTAGE;
        }
    }

    /** One KP trial (may average several bursts). */
    private static final class Trial {
        final double kp;
        double rippleStd, meanError;
        int bursts, shots;
        double dropSum, recoverySum, overshootMax;
        boolean timedOut;

        Trial(double kp) {
            this.kp = kp;
        }

        double recovery() {
            return bursts == 0 ? Double.NaN : recoverySum / bursts;
        }

        double drop() {
            return bursts == 0 ? Double.NaN : dropSum / bursts;
        }

        boolean passes() {
            return bursts > 0 && !timedOut && overshootMax <= MAX_OVERSHOOT_RPM && rippleStd <= MAX_RIPPLE_RPM;
        }
    }

    private Flywheel flywheel;
    private Intake intake;
    private AxonServo turretA, turretB;

    private Phase phase = Phase.MENU;
    private String message = "";
    private double phaseTime;
    private long lastNanos;
    private boolean lastA, lastB, lastY, lastLeft, lastUp, lastDown;

    // Sweep
    private final List<Point> points = new ArrayList<>();
    private int sweepIndex;
    private double windowSum, windowVolts, previousWindow = Double.NaN;
    private int windowCount;
    private double windowTime;
    private boolean feedforwardFitted;
    private double fitRmsRpm, fittedTopRpm, measuredTopRpm, measuredTopVolts;
    private double oldKs = KS, oldKv = KV, oldKp = KP;

    // KP trials
    private final List<Trial> trials = new ArrayList<>();
    private int trialIndex;
    private double rippleSum, rippleSumSq;
    private int rippleCount;
    private double inToleranceSince;
    // Burst tracking
    private boolean inDrop;
    private int burstShots;
    private double burstMin, lastDropMinRpm, lastDropMinTime, overshoot, settleStart;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        flywheel = new Flywheel(hardwareMap);
        intake = new Intake(hardwareMap);
        if (hardwareMap.tryGet(ServoImplEx.class, TurretConstants.SERVO_A_NAME) != null) {
            turretA = new AxonServo(hardwareMap, TurretConstants.SERVO_A_NAME, "");
        }
        if (hardwareMap.tryGet(ServoImplEx.class, TurretConstants.SERVO_B_NAME) != null) {
            turretB = new AxonServo(hardwareMap, TurretConstants.SERVO_B_NAME, "");
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !lastUp) TEST_RPM += 100;
        if (gamepad1.dpad_down && !lastDown) TEST_RPM = Math.max(500, TEST_RPM - 100);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        telemetry.addLine("Flywheel Tuner: step 1 KS/KV (no balls, ~40 s), step 2 KP (real balls).");
        telemetry.addData("Test speed (dpad up/down)", "%.0f rpm", TEST_RPM);
        telemetry.addData("FEED_RPM_B (set it to its final value first)", "%.0f", IntakeConstants.FEED_RPM_B);
        telemetry.addData("Now", "KS %.4f  KV %.7f  KP %.5f", KS, KV, KP);
        telemetry.addLine("Aim where balls can fly safely. Keep hands away from the wheel.");
    }

    @Override
    public void start() {
        if (turretA != null) turretA.setPosition(TurretConstants.SERVO_A_ZERO);
        if (turretB != null) turretB.setPosition(TurretConstants.SERVO_B_ZERO);
        flywheel.setShotAngle(HOOD_TEST_DEG);
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        lastNanos = now;
        phaseTime += dt;

        boolean a = gamepad1.a && !lastA;
        boolean b = gamepad1.b && !lastB;
        boolean y = gamepad1.y && !lastY;
        boolean left = gamepad1.dpad_left && !lastLeft;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastY = gamepad1.y;
        lastLeft = gamepad1.dpad_left;

        if (b && phase != Phase.MENU) {
            stopWheel();
            phase = Phase.MENU;
            message = "Stopped.";
        }

        switch (phase) {
            case MENU:
                if (a) startSweep();
                if (y) startTrials();
                break;
            case SWEEP:
                sweepStep(dt);
                break;
            case SPIN_UP:
                spinUpStep();
                break;
            case HOLD:
                holdStep();
                break;
            case LOAD:
                if (gamepad1.left_trigger > 0.3) intake.intake();
                else intake.stop();
                if (left && trialIndex > 0) {
                    trialIndex--;
                    trials.set(trialIndex, new Trial(KP_CANDIDATES[trialIndex]));
                    beginTrial();
                } else if (y) {
                    trials.set(trialIndex, new Trial(KP_CANDIDATES[trialIndex]));
                    beginTrial();
                } else if (a) {
                    fire();
                }
                break;
            case FIRE:
                fireStep();
                break;
            case DONE:
                if (y) startTrials();
                if (a) startSweep();
                break;
        }

        flywheel.update();
        intake.update();
        showTelemetry();
    }

    private void setPhase(Phase next) {
        phase = next;
        phaseTime = 0;
    }

    private void stopWheel() {
        flywheel.setOpenLoopPower(Double.NaN);
        flywheel.stop();
        intake.stop();
    }

    // ------------------------------------------------------------------------------------------------------------
    // Step 1: KS / KV
    // ------------------------------------------------------------------------------------------------------------

    private void startSweep() {
        points.clear();
        sweepIndex = 0;
        beginSweepPoint();
        setPhase(Phase.SWEEP);
        message = "Sweeping powers: hands clear.";
    }

    private void beginSweepPoint() {
        flywheel.setOpenLoopPower(SWEEP_POWERS[sweepIndex]);
        phaseTime = 0;
        previousWindow = Double.NaN;
        resetWindow();
    }

    private void resetWindow() {
        windowSum = 0;
        windowVolts = 0;
        windowCount = 0;
        windowTime = 0;
    }

    private void sweepStep(double dt) {
        if (phaseTime < SWEEP_MIN_SEC) return;
        windowSum += flywheel.rpm();
        windowVolts += flywheel.batteryVolts();
        windowCount++;
        windowTime += dt;
        if (windowTime < SWEEP_WINDOW_SEC) return;

        double mean = windowSum / windowCount;
        double volts = windowVolts / windowCount;
        boolean steady = !Double.isNaN(previousWindow) && Math.abs(mean - previousWindow) < STEADY_RPM;
        if (steady || phaseTime > SWEEP_MAX_SEC) {
            points.add(new Point(SWEEP_POWERS[sweepIndex], mean, volts, steady));
            sweepIndex++;
            if (sweepIndex < SWEEP_POWERS.length) {
                beginSweepPoint();
            } else {
                stopWheel();
                fitFeedforward();
            }
            return;
        }
        previousWindow = mean;
        resetWindow();
    }

    private void fitFeedforward() {
        // Least squares: power12 = KS + KV * rpm.
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (Point p : points) {
            if (p.rpm < MIN_FIT_RPM) continue;
            n++;
            sx += p.rpm;
            sy += p.power12();
            sxx += p.rpm * p.rpm;
            sxy += p.rpm * p.power12();
        }
        double denominator = n * sxx - sx * sx;
        if (n < 3 || Math.abs(denominator) < 1e-9) {
            message = "Fit failed: fewer than 3 points above " + MIN_FIT_RPM + " rpm. Is the motor plugged in?";
            setPhase(Phase.MENU);
            return;
        }
        double kv = (n * sxy - sx * sy) / denominator;
        double ks = (sy - kv * sx) / n;
        if (kv <= 0) {
            message = "Fit failed: speed didn't rise with power. Check MOTOR_REVERSED, MOTOR2_REVERSED and the encoder cable.";
            setPhase(Phase.MENU);
            return;
        }
        double sumSq = 0;
        for (Point p : points) {
            if (p.rpm < MIN_FIT_RPM) continue;
            sumSq += Math.pow((p.power12() - ks - kv * p.rpm) / kv, 2);
        }
        fitRmsRpm = Math.sqrt(sumSq / n);
        Point top = points.get(points.size() - 1);
        measuredTopRpm = top.rpm;
        measuredTopVolts = top.volts;
        fittedTopRpm = (1 - ks) / kv;

        oldKs = KS;
        oldKv = KV;
        KS = Math.max(0, ks);
        KV = kv;
        feedforwardFitted = true;
        writeFile();
        setPhase(Phase.DONE);
        message = String.format(Locale.US, "KS %.4f, KV %.7f applied (fit within %.0f rpm). Y = KP trials with"
                + " balls.", KS, KV, fitRmsRpm);
    }

    // ------------------------------------------------------------------------------------------------------------
    // Step 2: KP with real balls
    // ------------------------------------------------------------------------------------------------------------

    private void startTrials() {
        trials.clear();
        for (double kp : KP_CANDIDATES) trials.add(new Trial(kp));
        oldKp = KP;
        trialIndex = 0;
        beginTrial();
    }

    private void beginTrial() {
        KP = trials.get(trialIndex).kp;
        flywheel.setOpenLoopPower(Double.NaN);
        flywheel.setTargetRpm(TEST_RPM);
        inToleranceSince = -1;
        setPhase(Phase.SPIN_UP);
        message = String.format(Locale.US, "KP %.5f: spinning up.", KP);
    }

    private boolean inTolerance() {
        return Math.abs(flywheel.rpm() - TEST_RPM) < READY_TOLERANCE_RPM;
    }

    private void spinUpStep() {
        if (inTolerance()) {
            if (inToleranceSince < 0) inToleranceSince = phaseTime;
        } else {
            inToleranceSince = -1;
        }
        if (inToleranceSince >= 0 && phaseTime - inToleranceSince >= HOLD_SETTLE_SEC) {
            rippleSum = 0;
            rippleSumSq = 0;
            rippleCount = 0;
            setPhase(Phase.HOLD);
        } else if (phaseTime > 6) {
            // Never settles: oscillating or can't reach the speed. Record the wobble anyway.
            rippleSum = 0;
            rippleSumSq = 0;
            rippleCount = 0;
            setPhase(Phase.HOLD);
            message = String.format(Locale.US, "KP %.5f never settled within %.0f rpm.", KP, READY_TOLERANCE_RPM);
        }
    }

    private void holdStep() {
        double rpm = flywheel.rpm();
        rippleSum += rpm;
        rippleSumSq += rpm * rpm;
        rippleCount++;
        if (phaseTime < RIPPLE_SEC) return;
        Trial t = trials.get(trialIndex);
        double mean = rippleSum / rippleCount;
        t.rippleStd = Math.sqrt(Math.max(0, rippleSumSq / rippleCount - mean * mean));
        t.meanError = mean - TEST_RPM;
        setPhase(Phase.LOAD);
        message = String.format(Locale.US, "KP %.5f holding (wobble %.0f rpm). Load balls (left trigger), then A ="
                + " fire.", KP, t.rippleStd);
    }

    private void fire() {
        intake.feed();
        inDrop = false;
        burstShots = 0;
        burstMin = flywheel.rpm();
        lastDropMinRpm = Double.NaN;
        lastDropMinTime = 0;
        overshoot = 0;
        settleStart = -1;
        setPhase(Phase.FIRE);
    }

    private void fireStep() {
        double t = phaseTime;
        double rpm = flywheel.rpm();
        if (t >= IntakeConstants.FEED_ALL_SEC) intake.stop();
        burstMin = Math.min(burstMin, rpm);

        // A drop below target - SHOT_DROP_RPM is a ball; it ends once the wheel is back above half that.
        if (!inDrop && rpm < TEST_RPM - SHOT_DROP_RPM) {
            inDrop = true;
            burstShots++;
            lastDropMinRpm = rpm;
            lastDropMinTime = t;
            overshoot = 0;
            settleStart = -1;
        } else if (inDrop) {
            if (rpm < lastDropMinRpm) {
                lastDropMinRpm = rpm;
                lastDropMinTime = t;
            }
            if (rpm > TEST_RPM - SHOT_DROP_RPM / 2) inDrop = false;
        }

        if (burstShots > 0 && !inDrop) {
            overshoot = Math.max(overshoot, rpm - TEST_RPM);
            if (inTolerance()) {
                if (settleStart < 0) settleStart = t;
            } else {
                settleStart = -1;
            }
        }

        boolean feedDone = t >= IntakeConstants.FEED_ALL_SEC;
        boolean settled = settleStart >= 0 && t - settleStart >= SETTLE_HOLD_SEC;
        boolean timedOut = t > IntakeConstants.FEED_ALL_SEC + RECOVERY_TIMEOUT_SEC;
        if (!(feedDone && (settled || timedOut))) return;

        intake.stop();
        if (burstShots == 0) {
            setPhase(Phase.LOAD);
            message = "No shots seen (no speed drop over " + SHOT_DROP_RPM + " rpm). Load balls and fire again.";
            return;
        }
        Trial trial = trials.get(trialIndex);
        trial.bursts++;
        trial.shots += burstShots;
        trial.dropSum += TEST_RPM - burstMin;
        trial.overshootMax = Math.max(trial.overshootMax, overshoot);
        if (settled) {
            trial.recoverySum += settleStart - lastDropMinTime;
        } else {
            trial.timedOut = true;
            trial.recoverySum += t - lastDropMinTime;
        }

        if (trial.bursts < BURSTS_PER_KP) {
            setPhase(Phase.LOAD);
            message = String.format(Locale.US, "Burst %d of %d done. Load and fire again.", trial.bursts,
                    BURSTS_PER_KP);
        } else if (trialIndex + 1 < trials.size()) {
            trialIndex++;
            beginTrial();
        } else {
            finishTrials();
        }
    }

    private void finishTrials() {
        Trial best = null;
        for (Trial t : trials) {
            if (t.passes() && (best == null || t.recovery() < best.recovery())) best = t;
        }
        if (best == null) {
            KP = oldKp;
            message = String.format(Locale.US, "No KP passed (overshoot <= %.0f, wobble <= %.0f, recovered). KP left"
                    + " at %.5f. Check the table; try smaller KP values.", MAX_OVERSHOOT_RPM, MAX_RIPPLE_RPM, KP);
        } else {
            KP = best.kp;
            message = String.format(Locale.US, "KP %.5f applied: recovers in %.2f s. Written to %s.", KP,
                    best.recovery(), FILE_NAME);
        }
        writeFile();
        // Keep the wheel at speed with the chosen KP so the result can be watched.
        flywheel.setTargetRpm(TEST_RPM);
        setPhase(Phase.DONE);
    }

    // ------------------------------------------------------------------------------------------------------------
    // Output
    // ------------------------------------------------------------------------------------------------------------

    private void writeFile() {
        StringBuilder text = new StringBuilder("// Flywheel Tuner results. Paste into FlywheelConstants.java.\n");
        text.append(String.format(Locale.US, "public static double KS = %.4f;   // was %.4f\n", KS, oldKs));
        text.append(String.format(Locale.US, "public static double KV = %.7f;   // was %.7f\n", KV, oldKv));
        text.append(String.format(Locale.US, "public static double KP = %.5f;   // was %.5f\n", KP, oldKp));
        if (feedforwardFitted) {
            text.append(String.format(Locale.US, "// Fit within %.0f rpm. Top speed %.0f rpm at %.1f V, about %.0f"
                    + " rpm at %.0f V.\n", fitRmsRpm, measuredTopRpm, measuredTopVolts, fittedTopRpm,
                    NOMINAL_VOLTAGE));
            text.append("// power   rpm   volts   power@12V\n");
            for (Point p : points) {
                text.append(String.format(Locale.US, "//  %.2f  %5.0f  %5.2f   %.3f%s\n", p.power, p.rpm, p.volts,
                        p.power12(), p.steady ? "" : "  (not steady)"));
            }
        }
        if (!trials.isEmpty()) {
            text.append(String.format(Locale.US, "// KP trials at %.0f rpm, FEED_RPM_B %.0f:\n", TEST_RPM,
                    IntakeConstants.FEED_RPM_B));
            text.append("//   KP        wobble  error  shots  drop  recovery  overshoot\n");
            for (Trial t : trials) {
                if (t.bursts == 0) continue;
                text.append(String.format(Locale.US, "//   %.5f  %5.0f  %5.0f  %5d  %5.0f  %6.2f s  %6.0f%s\n",
                        t.kp, t.rippleStd, t.meanError, t.shots, t.drop(), t.recovery(), t.overshootMax,
                        t.passes() ? "" : "  FAIL"));
            }
        }
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(text.toString());
        } catch (IOException e) {
            message = "Could not write " + file + ": " + e.getMessage();
        }
    }

    private void showTelemetry() {
        telemetry.addData("Phase", phase);
        if (!message.isEmpty()) telemetry.addData("Result", message);
        telemetry.addData("Wheel", "%.0f rpm (target %.0f), battery %.1f V", flywheel.rpm(), flywheel.targetRpm(),
                flywheel.batteryVolts());
        telemetry.addData("Now", "KS %.4f  KV %.7f  KP %.5f", KS, KV, KP);

        switch (phase) {
            case MENU:
                telemetry.addLine("A = step 1: KS/KV sweep (no balls, ~40 s). Y = step 2: KP trials with balls"
                        + " (uses the current KS/KV).");
                break;
            case SWEEP:
                telemetry.addData("Sweep", "power %.2f (%d of %d), %.1f s", SWEEP_POWERS[sweepIndex],
                        sweepIndex + 1, SWEEP_POWERS.length, phaseTime);
                break;
            case SPIN_UP:
            case HOLD:
            case LOAD:
            case FIRE:
                telemetry.addData("KP trial", "%d of %d: KP %.5f at %.0f rpm", trialIndex + 1, trials.size(),
                        KP, TEST_RPM);
                if (phase == Phase.LOAD) {
                    telemetry.addLine("Left trigger = intake to load. A = fire. Y = redo this KP, dpad left ="
                            + " redo the previous one. B = stop.");
                }
                if (phase == Phase.FIRE) {
                    telemetry.addData("Burst", "%d shots, low %.0f rpm, %.2f s", burstShots, burstMin, phaseTime);
                }
                break;
            default:
                break;
        }

        if (feedforwardFitted) {
            telemetry.addLine();
            telemetry.addData("KS / KV fit", "within %.0f rpm", fitRmsRpm);
            telemetry.addData("Top speed", "%.0f rpm at %.1f V (about %.0f at %.0f V)", measuredTopRpm,
                    measuredTopVolts, fittedTopRpm, NOMINAL_VOLTAGE);
            double fastest = 0;
            for (double r : TABLE_RPM) fastest = Math.max(fastest, r);
            if (fastest > 0.85 * fittedTopRpm) {
                telemetry.addLine(String.format(Locale.US, "WARNING: the shot table goes up to %.0f rpm, over 85%%"
                        + " of top speed. Recovery will be slow on a tired battery.", fastest));
            }
        }
        if (!trials.isEmpty()) {
            telemetry.addLine();
            telemetry.addLine("KP        wobble  shots  drop  recovery  overshoot");
            for (Trial t : trials) {
                if (t.bursts == 0 && t.rippleStd == 0) continue;
                telemetry.addLine(String.format(Locale.US, "%.5f  %5.0f  %5d  %5.0f  %6.2f s  %6.0f %s", t.kp,
                        t.rippleStd, t.shots, t.drop(), t.recovery(), t.overshootMax,
                        t.bursts == 0 ? "" : t.passes() ? "ok" : "FAIL"));
            }
        }
        if (phase == Phase.DONE) {
            telemetry.addLine("\nY = redo the KP trials, A = redo the KS/KV sweep, B = stop the wheel.");
        }
    }

    @Override
    public void stop() {
        if (flywheel != null) stopWheel();
    }
}
