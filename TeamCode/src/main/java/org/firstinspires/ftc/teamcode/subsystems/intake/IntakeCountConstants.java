package org.firstinspires.ftc.teamcode.subsystems.intake;

/**
 * Tunables for {@link IntakeBallCounter}: the POLLEN count from the roller bed's (motor A) current. Kept apart from
 * {@link IntakeConstants} so tuning the intake and tuning the count never touch the same file.
 *
 * If you turn on jam detection ({@link IntakeConstants#JAM_CURRENT_AMPS}), keep it well above AMPS_WITH_BALLS[4]:
 * 4 POLLEN held against the stopped transfer is not a jam.
 */
public final class IntakeCountConstants {
    private IntakeCountConstants() {}

    /**
     * Motor A (roller bed) current, in amps, while intaking with 0, 1, 2, 3 and 4 POLLEN held against the stopped
     * transfer. Measure each with the "Intake Current Test" OpMode. All 0 = not measured: auto then counts with the
     * POLLEN camera (if on) or assumes every pickup gave 4.
     */
    public static double[] AMPS_WITH_BALLS = {0, 0, 0, 0, 0};
    /** Ignore the current this long after the intake starts (the start-up spike). */
    public static double COUNT_SETTLE_SEC = 0.3;
    /** Smooth the current over about this long before reading a count from it. */
    public static double COUNT_FILTER_SEC = 0.15;
    /** A new count must hold this long before it's believed (a ball rolling over the rollers is brief). */
    public static double COUNT_HOLD_SEC = 0.1;
    /** Self-zero: current averaged on an empty robot to re-measure the empty level. */
    public static double TARE_SEC = 0.2;
    /** Self-zero is only believed if the empty level moved less than this many balls' worth of current... */
    public static double TARE_MAX_STEPS = 0.75;
    /** ...and the reading stayed within this many balls' worth the whole time (no ball came in). */
    public static double TARE_STEADY_STEPS = 0.4;
    /**
     * Self-scale: the current with a known load (the preload, measured at the start of auto) and the next self-zero
     * give one ball's step for this battery and these rollers. Averaged over this long; needs at least SCALE_MIN_SEC.
     */
    public static double SCALE_SAMPLE_SEC = 0.3;
    public static double SCALE_MIN_SEC = 0.1;
    /** The measured step is only believed within this range of the calibrated one (else the calibration stands). */
    public static double SCALE_MIN = 0.6, SCALE_MAX = 1.6;
    /**
     * With the count at 0 and the intake running, a reading this many balls' worth above empty means a ball is
     * coming in that the count hasn't caught yet: don't call the robot empty.
     */
    public static double ARRIVING_STEPS = 0.25;
    /**
     * A running roller bed always draws current. Below this share of the calibrated empty level (AMPS_WITH_BALLS[0])
     * for FAULT_SEC while intaking, the reading is broken (a dead sensor port, the wrong motor in the config), not
     * "empty": the counter says so (IntakeBallCounter.faulty) and auto counts by the plan for the rest of AUTO.
     */
    public static double FAULT_BELOW_SHARE = 0.3;
    public static double FAULT_SEC = 0.2;
}
