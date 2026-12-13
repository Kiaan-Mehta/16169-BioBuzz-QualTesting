package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * The shooter: one flywheel (one or two motors, see FlywheelConstants.MOTOR2_NAME) with its own velocity loop, plus the adjustable {@link Hood} that sets the launch
 * angle. {@link #setTargetForDistance} picks both from the shot table in {@link FlywheelConstants}.
 *
 * It also watches for shots: a sudden drop below target while at speed is a ball going through. Telemetry shows
 * how far the wheel dropped and how long it took to recover, for diagnosing inconsistent shots.
 *
 * Shot boost: {@link #startShotBoost()}, called when a shooting feed starts, pushes the wheel harder through the
 * burst before the speed reading can show any drop (see FlywheelConstants.SHOT_BOOST).
 *
 * Call {@link #update()} once per loop. Enable bulk caching (LynxModule.BulkCachingMode.AUTO) in the OpMode so the
 * velocity read doesn't cost a separate hub transaction.
 */
public class Flywheel {
    private static final int RECENT_DROPS = 6;
    /** Full power this long with the wheel under STUCK_RPM = something is wrong (telemetry warning only). */
    private static final double STUCK_SEC = 1.0, STUCK_RPM = 200;

    private final DcMotorEx motor;
    /** Second motor on the same shaft; null = not configured (one-motor shooter). */
    private final DcMotorEx motor2;
    private final VoltageSensor battery;
    private final Hood hood;

    private double targetRpm = 0;
    private double rpm = 0;
    /** Motor 2's encoder (NaN = no motor 2); only for the direction check, the loop uses motor 1's. */
    private double rpm2 = Double.NaN;
    private double batteryVolts = NOMINAL_VOLTAGE;
    /** Fixed motor power for the Flywheel Tuner's KS/KV sweep; NaN = normal velocity control. */
    private double openLoopPower = Double.NaN;
    private double readySinceNanos = -1;
    private long stuckSinceNanos = -1;
    private long lastNanos = 0;

    // Shot boost window (System.nanoTime); boostEndNanos < 0 = no boost pending
    private long boostStartNanos = -1;
    private long boostEndNanos = -1;
    private boolean boostingNow = false;

    /** Balls loaded (1-4; TeleOp: set by hand, auto: counted); picks the BALL_COUNT_RPM_OFFSET entry. */
    private int ballCount = DEFAULT_BALL_COUNT;

    // Shot detector
    private double lastTargetRpm = 0;
    private boolean atSpeed = false;
    private boolean inDrop = false;
    private long dropStartNanos = 0;
    private double dropTargetRpm = 0;
    private double dropMinRpm = 0;
    private int shotsSeen = 0;
    private double lastRecoverySec = Double.NaN;
    private final ArrayDeque<Integer> recentDrops = new ArrayDeque<>();

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        setUp(motor, MOTOR_REVERSED);
        motor2 = MOTOR2_NAME.isEmpty() ? null : hardwareMap.tryGet(DcMotorEx.class, MOTOR2_NAME);
        if (motor2 != null) setUp(motor2, MOTOR2_REVERSED);
        battery = hardwareMap.voltageSensor.iterator().next();
        hood = new Hood(hardwareMap);
    }

    private static void setUp(DcMotorEx m, boolean reversed) {
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // We run our own velocity loop; the encoder is still read in this mode.
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Coast down instead of braking the wheel (and shaking the turret) hard.
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Same power to both motors (they drive one shaft). */
    private void setPower(double power) {
        motor.setPower(power);
        if (motor2 != null) motor2.setPower(power);
    }

    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        hood.update(dt);

        rpm = motor.getVelocity() / TICKS_PER_REV * 60.0;
        if (motor2 != null) rpm2 = motor2.getVelocity() / TICKS_PER_REV * 60.0;
        batteryVolts = battery.getVoltage();
        double voltageScale = NOMINAL_VOLTAGE / Math.max(batteryVolts, 1.0);
        if (!Double.isNaN(openLoopPower)) {
            setPower(openLoopPower);
            return;
        }
        double power = power(targetRpm, rpm, voltageScale);
        boostingNow = boosting(now);
        if (boostingNow) power = Math.max(power, Math.min(1, SHOT_BOOST_POWER * voltageScale));
        setPower(power);
        if (power < 0.99 || rpm > STUCK_RPM) stuckSinceNanos = -1;
        else if (stuckSinceNanos < 0) stuckSinceNanos = now;

        boolean inTolerance = targetRpm > 0 && Math.abs(targetRpm - rpm) < READY_TOLERANCE_RPM;
        if (!inTolerance) readySinceNanos = -1;
        else if (readySinceNanos < 0) readySinceNanos = now;

        detectShots(now, inTolerance);
    }

    private static double power(double target, double measured, double voltageScale) {
        if (target <= 0) return 0;
        if (target - measured > FULL_POWER_BELOW_RPM) return 1;
        double power = KS + KV * target + KP * (target - measured);
        // Never drive backwards to slow down; let it coast.
        return Range.clip(power * voltageScale, 0, 1);
    }

    /** Inside the boost window, and the wheel isn't already too far above target. */
    private boolean boosting(long now) {
        if (boostEndNanos < 0) return false;
        if (now >= boostEndNanos || targetRpm <= 0) {
            boostEndNanos = -1;
            return false;
        }
        return now >= boostStartNanos && rpm < targetRpm + SHOT_BOOST_MAX_OVER_RPM;
    }

    private void detectShots(long now, boolean inTolerance) {
        // A new target (spin-up, a different distance) is not a shot: wait until the wheel is at speed again.
        if (targetRpm <= 0 || Math.abs(targetRpm - lastTargetRpm) > READY_TOLERANCE_RPM) {
            atSpeed = false;
            inDrop = false;
        }
        lastTargetRpm = targetRpm;
        if (targetRpm <= 0) return;

        if (inDrop) {
            dropMinRpm = Math.min(dropMinRpm, rpm);
            if (inTolerance) {
                inDrop = false;
                lastRecoverySec = (now - dropStartNanos) / 1e9;
                recentDrops.addFirst((int) Math.round(dropTargetRpm - dropMinRpm));
                while (recentDrops.size() > RECENT_DROPS) recentDrops.removeLast();
            }
        } else if (atSpeed && rpm < targetRpm - SHOT_DROP_RPM) {
            inDrop = true;
            shotsSeen++;
            dropStartNanos = now;
            dropTargetRpm = targetRpm;
            dropMinRpm = rpm;
        } else if (inTolerance) {
            atSpeed = true;
        }
    }

    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
    }

    /**
     * Call when a feed that shoots starts. The motor runs at SHOT_BOOST_POWER from SHOT_BOOST_DELAY_SEC to
     * SHOT_BOOST_DELAY_SEC + SHOT_BOOST_SEC later, so it is already pushing when the balls hit the wheel instead of
     * waiting for the speed reading to show the drop. Does nothing with SHOT_BOOST off.
     */
    public void startShotBoost() {
        if (!SHOT_BOOST || SHOT_BOOST_SEC <= 0) return;
        boostStartNanos = System.nanoTime() + (long) (SHOT_BOOST_DELAY_SEC * 1e9);
        boostEndNanos = boostStartNanos + (long) (SHOT_BOOST_SEC * 1e9);
    }

    /**
     * Drive the motor at a fixed power, ignoring the target (for the Flywheel Tuner's KS/KV sweep).
     * NaN = back to normal velocity control.
     */
    public void setOpenLoopPower(double power) {
        openLoopPower = Double.isNaN(power) ? Double.NaN : Range.clip(power, 0, 1);
    }

    /** Battery voltage read in the last {@link #update()}. */
    public double batteryVolts() {
        return batteryVolts;
    }

    /** Launch angle above level (deg), clipped to MIN/MAX_SHOT_DEG. */
    public void setShotAngle(double shotDeg) {
        hood.setShotAngle(shotDeg);
    }

    /** Balls loaded, 1-4 (TeleOp: set by hand; auto: counted). Changes the target through BALL_COUNT_RPM_OFFSET. */
    public void setBallCount(int balls) {
        ballCount = Math.max(1, Math.min(BALL_COUNT_RPM_OFFSET.length, balls));
    }

    /** One fewer ball, wrapping from 1 back to 4 (a single button can pick any count). */
    public void cycleBallCount() {
        setBallCount(ballCount <= 1 ? BALL_COUNT_RPM_OFFSET.length : ballCount - 1);
    }

    public void resetBallCount() {
        setBallCount(DEFAULT_BALL_COUNT);
    }

    public int ballCount() {
        return ballCount;
    }

    /** Speed added for the current ball count. */
    public double ballCountRpmOffset() {
        return BALL_COUNT_RPM_OFFSET[Math.max(0, Math.min(BALL_COUNT_RPM_OFFSET.length, ballCount) - 1)];
    }

    /**
     * Speed and hood angle for a shot from this horizontal distance (inches), from the shot table plus the
     * ball-count offset.
     */
    public void setTargetForDistance(double distanceInches) {
        setTargetRpm(rpmForDistance(distanceInches) + ballCountRpmOffset());
        setShotAngle(shotAngleForDistance(distanceInches));
    }

    public void idle() {
        setTargetRpm(IDLE_RPM);
    }

    public void stop() {
        setTargetRpm(0);
    }

    /** Wheel at speed for READY_TIME_SEC and the hood at its angle. */
    public boolean isReady() {
        return readySinceNanos >= 0 && (System.nanoTime() - readySinceNanos) / 1e9 >= READY_TIME_SEC
                && hood.isReady();
    }

    /** Degrees between the hood's commanded shot angle and its measured (or modelled) one. */
    public double hoodErrorDegrees() {
        return Math.abs(hood.shotAngle() - hood.commandedShotAngle());
    }

    public double targetRpm() {
        return targetRpm;
    }

    public double rpm() {
        return rpm;
    }

    public Hood hood() {
        return hood;
    }

    public static double rpmForDistance(double distance) {
        return interpolate(TABLE_RPM, distance);
    }

    public static double shotAngleForDistance(double distance) {
        return interpolate(TABLE_SHOT_DEG, distance);
    }

    /**
     * Seconds a shot from the table takes to reach a point {@code distance} in. away (horizontally) and
     * {@code aimHeight} in. up, from its launch angle alone: a shot that gets there at angle a crosses the field at
     * sqrt(g d^2 / (2 (d tan a - climb))). Capped at 1.5 s; for an angle that can't reach that high, the cap.
     */
    public static double flightSeconds(double distance, double aimHeight) {
        double a = Math.toRadians(shotAngleForDistance(distance));
        double rise = Math.max(distance, 1) * Math.tan(a) - (aimHeight - LAUNCH_HEIGHT_IN);
        if (!(rise > 0)) return 1.5;
        return Math.min(1.5, Math.sqrt(2 * rise / 386.09));
    }

    private static double interpolate(double[] values, double distance) {
        double[] d = TABLE_DISTANCE_IN;
        if (Double.isNaN(distance) || distance <= d[0]) return values[0];
        for (int i = 1; i < d.length; i++) {
            if (distance <= d[i]) {
                double t = (distance - d[i - 1]) / (d[i] - d[i - 1]);
                return values[i - 1] + t * (values[i] - values[i - 1]);
            }
        }
        return values[values.length - 1];
    }

    /** 1 or 2 motors on the shaft. */
    public int motorCount() {
        return motor2 == null ? 1 : 2;
    }

    /**
     * A wiring/direction problem, or "" if none. Two motors that fight each other (MOTOR2_REVERSED wrong) leave the
     * wheel nearly still at full power; with motor 2's encoder plugged in, a backwards motor 2 also reads the wheel
     * turning the other way.
     */
    public String motorWarning() {
        if (motor2 != null && rpm > 300 && rpm2 < -100) return "MOTOR 2 BACKWARDS: flip MOTOR2_REVERSED";
        if (stuckSinceNanos >= 0 && System.nanoTime() - stuckSinceNanos > STUCK_SEC * 1e9) {
            return motor2 != null
                    ? "WHEEL NOT TURNING at full power: motors fighting (MOTOR2_REVERSED), jam, or encoder unplugged"
                    : "WHEEL NOT TURNING at full power: jam, MOTOR_REVERSED or encoder unplugged";
        }
        return "";
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel target / actual (rpm)", "%.0f / %.0f", targetRpm, rpm);
        telemetry.addData("Flywheel motors", motor2 == null ? "1 (no " + MOTOR2_NAME + " in config)"
                : String.format(Locale.US, "2, motor 2 encoder %.0f rpm", rpm2));
        String warning = motorWarning();
        if (!warning.isEmpty()) telemetry.addData("FLYWHEEL", warning);
        telemetry.addData("Hood shot angle cmd / actual (deg), feedback V", "%.1f / %.1f, %.3f",
                hood.commandedShotAngle(), hood.shotAngle(), hood.feedbackVolts());
        telemetry.addData("Shooter ready (wheel / hood)", "%b (%b / %b)", isReady(),
                readySinceNanos >= 0, hood.isReady());
        telemetry.addData("Balls loaded", "%d  (%+.0f rpm)", ballCount, ballCountRpmOffset());
        telemetry.addData("Shot boost", SHOT_BOOST
                ? String.format(Locale.US, "%.2f s after feed for %.2f s, power %.2f%s", SHOT_BOOST_DELAY_SEC,
                        SHOT_BOOST_SEC, SHOT_BOOST_POWER, boostingNow ? "  BOOSTING" : "")
                : "off");
        StringBuilder drops = new StringBuilder();
        for (int drop : recentDrops) drops.append(drops.length() == 0 ? "" : ", ").append(drop);
        telemetry.addData("Shots seen / rpm drops, newest first / last recovery", "%d / %s / %s", shotsSeen,
                drops.length() == 0 ? "-" : drops.toString(),
                Double.isNaN(lastRecoverySec) ? "-" : String.format(Locale.US, "%.2f s", lastRecoverySec));
    }
}
