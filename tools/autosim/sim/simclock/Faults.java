package simclock;

import java.util.HashMap;
import java.util.Map;

/**
 * Hardware faults for the stubs, from -Dfault=a,b@t:dur,...: a name on its own is on for the whole run; name@t:dur is
 * on from t to t + dur seconds after START (the start delay included).
 * <ul>
 *   <li>nospin: the flywheel never gets to speed (isReady false, rpm 0): motor unplugged, encoder dead;</li>
 *   <li>turretstuck: the turret is never on target (servo unplugged, or against its stop);</li>
 *   <li>zerocurrent: the intake motor's current always reads 0 A (bad sensor port, the wrong motor in the config);</li>
 *   <li>blindcam: the POLLEN camera sees nothing (not streaming, lens covered);</li>
 *   <li>nanpose@t:dur: the Pinpoint reports NaN for pose and velocity (I2C glitch) for dur seconds;</li>
 *   <li>pin@t:dur: another robot pins ours where it is for dur seconds (it can't move).</li>
 * </ul>
 */
public final class Faults {
    private static final Map<String, double[]> ON = new HashMap<>();
    /** Set by FastSim at START. */
    public static long startNanos = -1;

    static {
        String s = System.getProperty("fault", "");
        for (String f : s.split(",")) {
            if (f.isEmpty()) continue;
            int at = f.indexOf('@');
            if (at < 0) ON.put(f, new double[] {0, Double.POSITIVE_INFINITY});
            else {
                String[] w = f.substring(at + 1).split(":");
                ON.put(f.substring(0, at), new double[] {Double.parseDouble(w[0]), Double.parseDouble(w[1])});
            }
        }
    }

    public static boolean on(String name) {
        double[] w = ON.get(name);
        if (w == null) return false;
        if (w[0] == 0 && Double.isInfinite(w[1])) return true;
        if (startNanos < 0) return false;
        double t = (Clock.nanoTime() - startNanos) / 1e9;
        return t >= w[0] && t < w[0] + w[1];
    }

    public static boolean any() {
        return !ON.isEmpty();
    }

    private Faults() {}
}
