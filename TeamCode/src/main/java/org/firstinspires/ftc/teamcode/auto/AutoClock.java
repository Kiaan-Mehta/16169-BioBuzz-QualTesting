package org.firstinspires.ftc.teamcode.auto;

/** Match time for AUTO, so a routine can skip a cycle instead of missing PARK. */
public class AutoClock {
    public static double AUTO_SECONDS = 30.0;

    private long startNanos = 0;

    public void start() {
        startNanos = System.nanoTime();
    }

    public double secondsLeft() {
        return startNanos == 0 ? AUTO_SECONDS : AUTO_SECONDS - (System.nanoTime() - startNanos) / 1e9;
    }
}
