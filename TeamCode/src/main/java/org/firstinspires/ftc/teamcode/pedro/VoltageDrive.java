package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;
import java.util.function.DoubleSupplier;

/**
 * Pedro's drivetrain with battery compensation (2026-12-17). Pedro 3.0.2's Mecanum sends its powers straight to the
 * motors, so the same power pushes the robot less hard on a battery that has run 2-3 autos than on a full one (the
 * motors get power x battery voltage): path following, Pedro's hold, and every push the auto makes by hand (into a
 * FLOWER, the shimmy, back onto a tuned spot) were weaker, and the team saw the auto run worse on a used battery.
 *
 * Off, it is a plain pass-through: TeleOp, the non-modular auto and the tuners drive exactly as before. The modular
 * autos turn it on (AutoBlocks.plan, AutoBlocks.DRIVE_BATTERY_BOOST). On, every drive power (paths, holds, manual
 * pushes) is multiplied by NOMINAL_VOLTAGE / battery voltage, but only when the battery is below NOMINAL_VOLTAGE (at
 * most MAX_BOOST): a battery at or above it drives exactly as without this, and a lower one is brought back up to it.
 * {@link #maxScaling} works on the boosted powers, so Pedro still keeps every wheel at or under full power with its
 * own priorities (heading, then holding the path, then driving along it). Full power can't be boosted: on a used
 * battery the top speed is still lower.
 *
 * The voltage is read at most every READ_EVERY_SEC (each read is a hub transaction) and smoothed over FILTER_SEC, so
 * the dip while the robot speeds up doesn't make the boost jump about.
 */
public class VoltageDrive implements Drivetrain {
    /**
     * The battery voltage the boost brings a lower battery up to: what the Control Hub reads on a full battery while
     * the auto drives (telemetry "Drive battery boost" shows it). 13.0 = the flywheel's FlywheelConstants.NOMINAL_VOLTAGE.
     */
    public static double NOMINAL_VOLTAGE = 13.0;
    /** The most the powers are multiplied by (a nearly flat battery, or a bad voltage reading). */
    public static double MAX_BOOST = 1.3;
    public static double READ_EVERY_SEC = 0.1, FILTER_SEC = 0.5;

    private final Drivetrain inner;
    private final DoubleSupplier volts;
    private boolean enabled = false;
    private double filtered = Double.NaN;
    private long lastReadNanos = 0;

    /** {@code volts}: the battery voltage (NaN or under 1 V = no reading: no boost). */
    public VoltageDrive(Drivetrain inner, DoubleSupplier volts) {
        this.inner = inner;
        this.volts = volts;
    }

    /** The drivetrain this wraps (Pedro's Mecanum on the robot). */
    public Drivetrain inner() {
        return inner;
    }

    public void setEnabled(boolean on) {
        enabled = on;
        if (!on) filtered = Double.NaN;
    }

    public boolean enabled() {
        return enabled;
    }

    /** The smoothed battery voltage (NaN while off or before the first reading). */
    public double batteryVolts() {
        return filtered;
    }

    /** What the drive powers are multiplied by now: 1 while off or with a battery at or above NOMINAL_VOLTAGE. */
    public double boost() {
        if (!enabled) return 1;
        long now = System.nanoTime();
        if (lastReadNanos == 0 || now - lastReadNanos >= READ_EVERY_SEC * 1e9) {
            double dt = lastReadNanos == 0 ? 0 : (now - lastReadNanos) / 1e9;
            lastReadNanos = now;
            double v = volts.getAsDouble();
            if (v > 1 && !Double.isInfinite(v)) {
                if (Double.isNaN(filtered)) filtered = v;
                else filtered += (v - filtered) * Math.min(1, dt / FILTER_SEC);
            }
        }
        if (!(filtered > 1)) return 1;
        return Math.max(1, Math.min(MAX_BOOST, NOMINAL_VOLTAGE / filtered));
    }

    private static DrivePowers times(DrivePowers p, double k) {
        return k == 1 ? p : new DrivePowers(p.forward() * k, p.strafe() * k, p.turn() * k);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        inner.drive(times(powers, boost()), manual);
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double k = boost();
        return inner.maxScaling(times(current, k), times(delta, k));
    }

    @Override
    public void stop() {
        inner.stop();
    }

    @Override
    public void stop(boolean brake) {
        inner.stop(brake);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = inner.debug();
        if (enabled && map != null) {
            try {
                map.put("batteryBoost", boost());
                map.put("batteryVolts", filtered);
            } catch (UnsupportedOperationException e) {
                // an unmodifiable map: leave it as it is
            }
        }
        return map;
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return inner.interpolateAcceleration(xRadius, yRadius, theta);
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return inner.interpolateVelocity(xRadius, yRadius, theta);
    }
}
