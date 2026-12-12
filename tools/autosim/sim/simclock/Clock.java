package simclock;
/** Simulated clock for the fast simulator: every simclock.Clock.nanoTime()/currentTimeMillis() in the sim build reads this. */
public final class Clock {
    private static long now = 1_000_000_000L;
    public static long nanoTime() { return now; }
    public static long millis() { return now / 1_000_000L; }
    public static void advanceMs(double ms) { now += (long) (ms * 1e6); }
}
