package org.firstinspires.ftc.teamcode.subsystems.shooter;

/**
 * The shooter on the turret (final CAD, RobotV2 2026-12-06): one flywheel shaft (four 72 mm Swyft wheels and a
 * 72 mm Rhino wheel) driven 1:1 (20T:20T GT2) by one goBILDA bare motor, with a curved hood UNDER the wheel. Balls
 * come up through the turntable, get pinched between the front of the wheel and the hood, are carried up around
 * the wheel and leave where the hood ends. A servo turns the hood around the flywheel axle (48T on the servo,
 * 80T on the hood), so the hood sets the launch angle and the table below sets both speed and angle.
 *
 * Exit speed is roughly half the wheel's surface speed (the ball rolls on the hood), and the ball leaves with
 * backspin. CAD hood gap: 4.17 in. hood radius - 1.42 in. wheel radius = 2.75 in., vs a 2.83-2.90 in. ball.
 */
public final class FlywheelConstants {
    private FlywheelConstants() {}

    // ---------------- Flywheel motor ----------------
    public static String MOTOR_NAME = "flywheel";
    /** Set so a positive target spins the wheel's FRONT surface UP (the way that carries the ball over the hood). */
    public static boolean MOTOR_REVERSED = false;
    /** Encoder ticks per wheel revolution (goBILDA bare motor = 28, belt 1:1). */
    public static double TICKS_PER_REV = 28.0;

    // ---------------- Velocity control (power = kS + kV * target + kP * error, scaled to 12 V) ----------------
    // Tune kV first: with kP = 0, set kV so the measured RPM matches the target, then add kP for recovery
    // after each shot.
    public static double KS = 0.0950;
    public static double KV = 0.0001998;
    public static double KP = 0.00000;
    public static double NOMINAL_VOLTAGE = 12.0;
    /**
     * Below target by more than this, ignore the formula and apply full power (spin-up and recovery after a
     * shot). Inside this band the feedforward + P controller settles smoothly without overshoot.
     * Too small = chatter around the setpoint; too large = slower recovery.
     */
    public static double FULL_POWER_BELOW_RPM = 50.0;

    /** The wheel must be within this of its target... */
    public static double READY_TOLERANCE_RPM = 30.0;
    /** ...for this long (and the hood must have arrived) before {@code isReady()} says go. */
    public static double READY_TIME_SEC = 0.1;

    /**
     * Shot detector, for telemetry only: a drop of more than this below target while the wheel was at speed counts
     * as a ball going through. Telemetry then shows how far the wheel dropped and how long it took to recover,
     * which shows whether speed loss explains inconsistent shots (later balls in a burst landing short).
     */
    public static double SHOT_DROP_RPM = 50.0;

    // ---------------- Hood ----------------
    public static String HOOD_SERVO_NAME = "hood";
    /** Analog port with the hood servo's feedback wire. "" = not wired (falls back to a slew-rate model). */
    public static String HOOD_FEEDBACK_NAME = "hoodFeedback";
    /** Servo degrees per hood degree: 80T on the hood / 48T on the servo. */
    public static double HOOD_GEAR_RATIO = 80.0 / 48.0;
    /**
     * Shot angle = launch angle above level, about 90 deg minus how far the hood's top edge sits below the
     * flywheel axle. 90 = straight up. In the CAD pose the edge is 3 deg below the axle (87 deg).
     */
    public static double HOOD_STEEP_SHOT_DEG = 78.0;
    /** Hood servo position at the steepest shot (HOOD_STEEP_SHOT_DEG). Find it with ServoCalibration. */
    public static double HOOD_SERVO_STEEP = 0.4398;
    /** +1 if increasing servo position makes the shot FLATTER (lowers the hood's top edge), -1 if steeper. */
    public static double HOOD_DIRECTION = 1.0;
    /** Allowed shot angles. MAX is the steep end; find MIN (the flat end) with ServoCalibration. */
    public static double MIN_SHOT_DEG = 65.0;
    public static double MAX_SHOT_DEG = 78.0;
    public static double HOOD_FEEDBACK_VOLTS_AT_ZERO = 0.110;
    public static double HOOD_FEEDBACK_VOLTS_AT_ONE = 3.150;
    /** Hood slew rate in shot degrees per second (used only without feedback). */
    public static double HOOD_MAX_DEG_PER_SEC = 416;
    /** The hood is "there" when within this many degrees of its command. */
    public static double HOOD_READY_TOLERANCE_DEG = 1.0;

    // ---------------- Shot table (measure on the field; placeholders) ----------------
    // Distance = horizontal inches from turret pivot to the raised CELL opening (Turret.targetDistance()).
    // Must be sorted by distance; values in between are interpolated, outside the table the end values are used.
    // Steep shots close in, flatter and faster farther out. Tune with TurretTrackingTest, with FEED_RPM_B at its
    // final value (the transfer's launch speed is part of every shot).
    public static double[] TABLE_DISTANCE_IN = {24, 36, 48, 60, 72};
    public static double[] TABLE_RPM = {3200, 3400, 3700, 4100, 4500};
    public static double[] TABLE_SHOT_DEG = {85, 78, 70, 64, 60};

    /** Speed to idle at between shots so recovery is faster (0 = coast). */
    public static double IDLE_RPM = 1500.0;
    /**
     * Height (in. above the tiles) of the POLLEN's center as it leaves the hood. CAD estimate: the 72 mm flywheels' axle
     * is ~10.1 in. up, so the POLLEN leaves at about 11. MEASURE on the robot. Only used for the flight time
     * (shooting while driving), so a 1 in. error barely matters.
     */
    public static double LAUNCH_HEIGHT_IN = 11.0;
}
