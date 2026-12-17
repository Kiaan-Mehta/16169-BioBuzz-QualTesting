package org.firstinspires.ftc.teamcode.subsystems.shooter;

/**
 * The shooter on the turret (CAD "undershooter V3", 2026-12-12; RobotV2 2026-12-06 had one motor): one flywheel
 * shaft (four 72 mm Swyft wheels and a 72 mm Rhino wheel) driven 1:1 (20T:20T GT2) by two goBILDA bare motors
 * that sit back to back, one belt each, with a curved hood UNDER the wheel. Balls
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
    /**
     * Second flywheel motor, belted 1:1 to the same shaft from the other side. Both motors get the same power; the
     * speed loop reads MOTOR_NAME's encoder. Optional: if this name isn't in the robot configuration (or is ""),
     * the shooter runs on MOTOR_NAME alone, as before.
     */
    public static String MOTOR2_NAME = "flywheel2";
    /**
     * The motors face opposite ways, so motor 2 most likely needs the opposite of MOTOR_REVERSED. Check with Motor
     * Servo Test: A on each flywheel motor alone must spin the wheel's front up. Wrong = the two motors fight (hot,
     * slow wheel; with motor 2's encoder plugged in, telemetry says MOTOR 2 BACKWARDS).
     */
    public static boolean MOTOR2_REVERSED = true;
    /** Encoder ticks per wheel revolution (goBILDA bare motor = 28, belt 1:1). */
    public static double TICKS_PER_REV = 28.0;

    // ---------------- Velocity control (power = kS + kV * target + kP * error, scaled to 12 V) ----------------
    // Tune kV first: with kP = 0, set kV so the measured RPM matches the target, then add kP for recovery
    // after each shot.
    public static double KS = 0.0867;
    public static double KV = 0.0001668;
    public static double KP = 0.00200;
    public static double NOMINAL_VOLTAGE = 13.0;
    /**
     * Below target by more than this, ignore the formula and apply full power (spin-up and recovery after a
     * shot). Inside this band the feedforward + P controller settles smoothly without overshoot.
     * Too small = chatter around the setpoint; too large = slower recovery.
     */
    public static double FULL_POWER_BELOW_RPM = 50.0;
    /**
     * Lowest power the velocity loop may apply (before voltage scaling, so the same at any battery). Below 0, a wheel
     * that is too fast (the target dropped because the robot drove closer) is slowed by a little reverse power in
     * proportion to how far over it is, instead of coasting down; that is quicker to get back inside
     * READY_TOLERANCE_RPM, so the shoot button waits less. 0 = coast, as before 2026-12-15. Keep it small: a large
     * value brakes hard on the belts. Stopping (target 0) still coasts, and spin-up and shot recovery never reach it.
     */
    public static double MIN_POWER = -0.1;

    /** The wheel must be within this of its target... */
    public static double READY_TOLERANCE_RPM = 100;
    /** ...for this long (and the hood must have arrived) before {@code isReady()} says go. */
    public static double READY_TIME_SEC = 0.1;

    /**
     * Shot detector, for telemetry only: a drop of more than this below target while the wheel was at speed counts
     * as a ball going through. Telemetry then shows how far the wheel dropped and how long it took to recover,
     * which shows whether speed loss explains inconsistent shots (later balls in a burst landing short).
     */
    public static double SHOT_DROP_RPM = 50.0;

    // ---------------- Shot boost (anticipation) ----------------
    /**
     * Push the wheel at {@link #SHOT_BOOST_POWER} through a burst, started by the feed instead of by the speed
     * drop. In the 2026-12-11 slow-motion video the balls left 50-110 ms apart, and the second ball of each close
     * pair left steeper with about a third less forward speed: the velocity loop can't help it, because the speed
     * reading (28 counts per turn, read once per loop) hasn't shown the first ball's dip yet when the second one
     * arrives. The boost starts {@link #SHOT_BOOST_DELAY_SEC} after the feed starts and lasts
     * {@link #SHOT_BOOST_SEC}. It lets up while the wheel is more than {@link #SHOT_BOOST_MAX_OVER_RPM} above
     * target (before the first ball arrives, after the last, or with nothing loaded), so it can't run away.
     * Tune the shot table with the boost set the way it will be in matches: it changes how far every ball goes.
     */
    public static boolean SHOT_BOOST = false;
    /** From the feed starting to the boost starting. Raise it if ball 1 starts going long. */
    public static double SHOT_BOOST_DELAY_SEC = 0.0;
    /** How long the boost lasts; cover the whole burst (about 0.23 s from ball 1 to ball 4 in the video). */
    public static double SHOT_BOOST_SEC = 0.3;
    /** Motor power during the boost, scaled to the battery like the rest (1 = full power). */
    public static double SHOT_BOOST_POWER = 1.0;
    /** The boost pauses while the wheel is more than this above its target. */
    public static double SHOT_BOOST_MAX_OVER_RPM = 40.0;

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
    /**
     * Feedback further than this (servo position, 0..1; 0.1 = 21 shot degrees, more than the hood's whole range) from
     * where the slew model puts the hood is not believed: the wire is unplugged or reads nonsense, and the model is used
     * instead. Without this, a dead wire kept the hood (and so Flywheel.isReady) never ready, and every auto volley
     * waited for its timeout.
     */
    public static double HOOD_FEEDBACK_MAX_OFF = 0.1;
    /** Hood slew rate in shot degrees per second (used only without feedback). */
    public static double HOOD_MAX_DEG_PER_SEC = 416;
    /** The hood is "there" when within this many degrees of its command. */
    public static double HOOD_READY_TOLERANCE_DEG = 1.0;

    // ---------------- Shot table (measure on the field; placeholders) ----------------
    // Distance = horizontal inches from turret pivot to the raised CELL opening (Turret.targetDistance()).
    // Must be sorted by distance; values in between are interpolated, outside the table the end values are used.
    // Steep shots close in, flatter and faster farther out. Tune with TurretTrackingTest, with FEED_RPM_B at its
    // final value (the transfer's launch speed is part of every shot).
    public static double[] TABLE_DISTANCE_IN = {24, 36, 44, 60};
    public static double[] TABLE_RPM = {2950, 3050, 3100, 3450};
    public static double[] TABLE_SHOT_DEG = {71, 67, 66, 65};

    /**
     * Height (in. above the tiles) of the POLLEN's center as it leaves the hood. CAD estimate: the 72 mm flywheels' axle
     * is ~10.1 in. up, so the POLLEN leaves at about 11. MEASURE on the robot. Only used for the flight time
     * (shooting while driving), so a 1 in. error barely matters.
     */
    public static double LAUNCH_HEIGHT_IN = 11.0;
}
