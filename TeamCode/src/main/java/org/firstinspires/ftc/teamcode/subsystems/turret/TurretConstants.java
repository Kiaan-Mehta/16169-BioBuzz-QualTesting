package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.auto.FieldPoses;

/**
 * Every tunable number for the turret lives here. Units: inches, degrees, seconds unless noted.
 *
 * Frames:
 *  - Field: Pedro coordinates (inches, origin in a corner, heading CCW positive).
 *  - Robot frame: +X forward, +Y left (same as Pedro). Origin = center of the four mecanum wheels.
 *  - Turret angle: 0 = pointing straight forward, positive = CCW (turret turning to the robot's left).
 *  - Camera pitch: 0 = lens level, positive = tilted up.
 *
 * Geometry marked "CAD" comes from the final CAD export (RobotV2.step, 2026-12-06). Check it on the real robot.
 * Heights are from the tiles: CAD z = 0 is the bottom of the frame, about 0.31 in. above the floor.
 */
public final class TurretConstants {
    private TurretConstants() {}

    // ---------------- Hardware names ----------------
    public static String SERVO_A_NAME = "turretServoA";
    public static String SERVO_B_NAME = "turretServoB";
    /** Analog port with servo A's feedback wire. "" = not wired (falls back to the slew-rate model). */
    public static String FEEDBACK_NAME = "turretFeedback";
    public static String CAMERA_NAME = "TurretCam";

    // ---------------- Servo <-> turret angle mapping ----------------
    // Two Axon Minis drive the turret through a compound train (2026-12-02 redesign): a 60T gear on the servo
    // drives a 20T, a 29T on the same shaft as the 20T drives the 117T turret gear. That is 1.345:1 overall, and
    // with two gear meshes the turret turns the SAME way as the servo (the old single 64T:176T mesh reversed it).
    // The two servos MUST agree or they will fight and overheat. Calibrate each one on its own (other servo's gear
    // disengaged): find the servo position that points the turret straight forward.
    /** Servo degrees per turret degree: (20 / 60) * (117 / 29) = 1.345. */
    public static double TURRET_GEAR_RATIO = (20.0 / 60.0) * (117.0 / 29.0);
    /** Servo A position when the turret points straight forward. */
    public static double SERVO_A_ZERO = 0.493;
    /** Servo B position when the turret points straight forward. */
    public static double SERVO_B_ZERO = 0.493;
    /** +1 if increasing servo position turns the turret left (CCW seen from above), -1 if right. */
    public static double SERVO_A_DIRECTION = -1.0;
    public static double SERVO_B_DIRECTION = -1.0;

    // ---------------- Feedback (servo A's analog wire) ----------------
    // Calibrate with TurretTrackingTest: hold the turret at two angles, note "servo A cmd" and "feedback V" for
    // each, and extrapolate the voltage at positions 0 and 1. Equal values = feedback ignored.
    public static double FEEDBACK_VOLTS_AT_ZERO = 0.037;
    public static double FEEDBACK_VOLTS_AT_ONE = 3.2;

    // ---------------- Travel limits ----------------
    // With the 1.345:1 gearing the full 355 deg servo sweep is ~264 deg of turret, i.e. about +/-132 deg around
    // forward if SERVO_A_ZERO is 0.5. Find the real limits (wires, hard stops) with ServoCalibration, then PASTE
    // them here: ServoCalibration's saves only last until the app restarts. Every turret command in every OpMode
    // goes through clampAngleDeg (Turret.writeServos, Motor Servo Test, Servo Calibration), so the turret is never
    // sent past these. The only exceptions are the Servo Calibration steps that find the zeros and these limits.
    public static double MIN_ANGLE_DEG = -127.0;
    public static double MAX_ANGLE_DEG = 127.0;

    /**
     * With the CELL out of reach (behind the robot), the turret waits at the limit it is nearer to and only swings
     * across to the other limit once the CELL is this much (deg) nearer to that one. 0 = always the nearer limit (the
     * old behavior: it flipped end to end with the CELL right behind).
     */
    public static double OUT_OF_REACH_SWITCH_DEG = 30.0;

    /**
     * Permanent aim offset (deg, + = left) added to the turret's angle while it tracks the CELL, in every OpMode
     * (TeleOp, Auto, the tests); the driver's trim adds on top. Not while holding a fixed angle (turret forward).
     * To find it: in TeleOp, trim (gamepad 2 dpad left/right) until shots go in, read "Trim (deg)" in telemetry, and
     * add that number to this one.
     */
    public static double AIM_OFFSET_DEG = -3;

    /** {@code deg} kept inside MIN_ANGLE_DEG..MAX_ANGLE_DEG (either order). */
    public static double clampAngleDeg(double deg) {
        double lo = Math.min(MIN_ANGLE_DEG, MAX_ANGLE_DEG), hi = Math.max(MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        return Math.max(lo, Math.min(hi, deg));
    }

    // ---------------- Servo motion model (used only without feedback) ----------------
    /** Measured turret slew rate under load, with the flywheels mounted. Time a large move to find it. */
    public static double SERVO_MAX_DEG_PER_SEC = 383.0;
    /** How far ahead to predict robot motion when aiming, to cancel servo + loop lag. */
    public static double AIM_LOOKAHEAD_SEC = 0.08;
    /**
     * Shooting while driving: the POLLEN keeps the robot's velocity after it leaves the shooter, and these lofted
     * shots take 0.5-1 s to reach the CELL, so at 40 in/s it lands 20-40 in. downwind. With this on the turret aims
     * (and the flywheel / hood are set) for the point that cancels that: back along the turret's velocity by the
     * flight time ({@link org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel#flightSeconds}). Found in the
     * KilowattSim test (2026-12-08): without it moving volleys above ~20 in/s missed to the side.
     */
    public static boolean LEAD_MOVING_SHOTS = true;
    /** Never move the aim more than this for the robot's motion (in.); beyond it the shot isn't worth taking anyway. */
    public static double MAX_LEAD_IN = 40.0;

    // ---------------- Mounting geometry ----------------
    /** Turret pivot (turntable center) in the robot frame. CAD: 1.29 in. behind the wheel center. */
    public static double TURRET_OFFSET_X = -1.29;
    public static double TURRET_OFFSET_Y = 0.0;

    // ---------------- Turret camera (fixed on the turret, no tilt servo) ----------------
    // Final CAD (RobotV2, 2026-12-06): the camera is fixed to the turret, behind the pivot on the right side,
    // looking the same way the turret shoots and tilted 55 deg up. At 1280x800 (the full sensor: ~48 deg vertical,
    // ~70 deg horizontal view) it sees 31-79 deg above level, so the tags stay in frame from about 10 to 78 in.
    // (horizontal) from a raised CELL and 7 to 53 in. from a lowered one. Farther away the CELL drops out of the bottom of the image; the turret then
    // aims on odometry plus the last correction.
    /** Lens position in the turret frame: ahead of the pivot (negative = behind), left of it, above the floor. */
    public static double CAMERA_FORWARD = -2.97;
    public static double CAMERA_LEFT = -3.11;
    public static double CAMERA_HEIGHT = 11.35;
    /** Camera tilt, positive = lens pointing up. */
    public static double CAMERA_PITCH_DEG = 55.0;
    /** Camera yaw relative to the turret's pointing direction (positive = camera aimed left of the shooter). */
    public static double CAMERA_YAW_DEG = 0.0;
    /**
     * True if the camera is mounted upside down (turned 180 deg around its lens axis; it is on the robot as of
     * 2026-12-08). The image is then upside down, so the camera's "right" is the turret's left and its "up" is
     * down; {@link HiveTracker#measure} flips them back. The lens calibration doesn't change.
     */
    public static boolean CAMERA_UPSIDE_DOWN = true;

    // ---------------- Vision ----------------
    // Must be a calibrated size for the goBILDA global shutter camera (3122-0004-0001, calibration in
    // res/xml/teamwebcamcalibrations.xml): 1280x800, 1280x720, 800x600, 640x480 or 480x320.
    // Uncalibrated sizes give wrong distances.
    // 1280x800 is the whole sensor; the smaller sizes are cropped and scaled down (640x480 has 0.6x the detail and
    // a +/-30 deg instead of +/-35 deg horizontal view). Watch the fps in Camera Bench Test: raise decimation if it
    // drops below ~15.
    public static int CAMERA_WIDTH = 800;
    public static int CAMERA_HEIGHT_PX = 600;
    /** AprilTag decimation: higher = faster but shorter detection range. */
    public static float APRILTAG_DECIMATION = 2.0f;
    /**
     * Manual exposure (ms) so tags still detect while the robot moves. Find it with Camera Bench Test (Y =
     * auto-tune, or dpad up/down by hand). 0 = leave the camera on auto exposure.
     */
    public static int EXPOSURE_MS = 3;
    /** Manual gain to go with EXPOSURE_MS (Camera Bench Test auto-tune, or dpad left/right). -1 = leave as is. */
    public static int GAIN = 0;
    /** Frames per second sent to the Panels camera stream (Panels > Camera Stream). 0 = off. */
    public static int PANELS_STREAM_FPS = 10;
    /** Used if the frame timestamp looks wrong. */
    public static double DEFAULT_CAMERA_LATENCY_SEC = 0.05;
    /** Ignore detections farther than this (horizontal); pose noise grows quickly with range. */
    public static double MAX_TRUSTED_RANGE = 120.0;

    // ---------------- Field geometry (BIOBUZZ manual section 9.6, +/- 1 in.) ----------------
    // The HIVE frame is anchored at field center. Each alliance's HIVE is a seesaw with a CELL at each end;
    // exactly one CELL is raised. AprilTag cluster origins sit at the center of each CELL opening.
    // The positions below are estimates from the manual drawings; the camera correction absorbs the error.
    /**
     * The HIVE's center in the robot's own (Pedro) coordinates, written for RED; blue's is red's turned half a turn
     * around (72, 72) (Alliance.fromRed). Not (72, 72): the real field is 141.2 in., and the robot's coordinates
     * count from where it starts, so this is FieldPoses.HIVE_CENTER_X / Y = (71.5, 70.6), measured 2026-12-16. With
     * CAMERA_CORRECTION off the turret aims only by this, the CELL offsets below and the Pinpoint pose.
     */
    public static double HIVE_CENTER_X = FieldPoses.HIVE_CENTER_X;
    public static double HIVE_CENTER_Y = FieldPoses.HIVE_CENTER_Y;
    /**
     * Pedro-frame direction (deg) pointing from the audience toward the far wall (the "SCORING" CELL side).
     * 90 assumes the Pedro field picture is drawn with the audience at the bottom and red on the left.
     * VERIFY on the real field: drive toward the far wall and check that Pedro's heading reads this value.
     */
    public static double FAR_WALL_DIRECTION_DEG = 90.0;
    /** HIVE center-to-center is 25.5 in., so each HIVE is 12.75 in. toward its own alliance wall from center. */
    public static double HIVE_SIDE_OFFSET = 12.75;
    /**
     * Horizontal distance from field center (toward its own end) of a RAISED CELL's lip, which every shot distance is
     * measured to. Half the HIVE's 42.91 in. length (manual Fig 9-9) tilted 30 deg (Fig 9-10): 21.455 x cos 30 =
     * 18.58 (2026-12-18, the team). It was 8.8 until then, the middle of the CELL's depth, not its opening, so every
     * odometry distance read up to 9.8 in. too long and the hood sat about 3 deg too flat close in. The middle of the
     * opening is 15.8 by the same figures (the lip is its low edge): the camera measured to that one while it still
     * corrected the aim.
     */
    public static double RAISED_CELL_REACH = 18.58;
    /** Horizontal distance from field center (toward its own end) of a LOWERED CELL's opening center. */
    public static double LOWERED_CELL_REACH = 17.9;
    /** Raised opening spans 53.5-65.6 in. above the tiles. */
    public static double RAISED_CELL_HEIGHT = 59.5;
    public static double LOWERED_CELL_HEIGHT = 44.0;

    // ---------------- Raised-side detection ----------------
    /** A sighted CELL above this height is raised, below it is lowered (then the other CELL is the raised one). */
    public static double RAISED_HEIGHT_THRESHOLD = 52.0;
    /** Ignore sightings within this band around the threshold (ambiguous, probably mid-tip). */
    public static double RAISED_HEIGHT_DEADBAND = 3.0;
    /** Consecutive agreeing frames needed before we believe the HIVE tipped. */
    public static int FRAMES_TO_CONFIRM_TIP = 3;
    /**
     * Auto's TIP check (HiveTracker.expectTip): after a volley that should TIP our HIVE, frames that still show the
     * old CELL up are ignored for this long (s), while the last POLLEN is in the air and the HIVE swings. After it,
     * FRAMES_TO_CONFIRM_TIP frames of the old CELL up mean the HIVE didn't tip, and auto shoots that CELL again.
     * KilowattSim: about 1-1.3 s from the last launch to the HIVE at rest. MEASURE: film a TIP, time from the last
     * POLLEN leaving the shooter to the HIVE at rest, and use that plus 0.3 s.
     */
    public static double TIP_SETTLE_SEC = 1.5;
    /**
     * Auto waits for the camera's answer about a TIP up to TIP_SETTLE_SEC + this (s) after the volley, when it has
     * to decide where to go next sooner than that (a quick pickup like the GARDEN): enough for FRAMES_TO_CONFIRM_TIP
     * frames if the camera sees the HIVE. Never longer: from a pickup the camera mostly can't.
     */
    public static double TIP_ANSWER_SEC = 0.4;

    // ---------------- Camera correction filter ----------------
    /** Blend factor per camera frame for a fully visible cluster (0..1). Higher = trusts camera more, noisier. */
    public static double FILTER_GAIN = 0.3;
    /** A sighting whose implied correction differs from the current one by more than this is an outlier... */
    public static double OUTLIER_DISTANCE = 8.0;
    /** ...unless this many outliers in a row agree (e.g. odometry got bumped), then snap to it. */
    public static int OUTLIER_FRAMES_TO_RESET = 4;

    // ---------------- Camera correction -> aim and Pedro pose ----------------
    /**
     * false (the team's choice, 2026-12-16): the turret camera only says which CELL is raised. Nothing it sees moves
     * the turret's aim or the robot's pose, in every OpMode (auto, TeleOp, the tests): the turret aims from the
     * Pinpoint pose at HIVE_CENTER_X / Y. If the aim is off in TeleOp, driver 2 trims it or locks the turret
     * forward (TeleOpControls). true: each sighting also corrects the aim, and with CORRECT_POSE the pose.
     */
    public static boolean CAMERA_CORRECTION = false;
    // With CAMERA_CORRECTION on, the filtered correction is moved into the Pedro pose a little at a time, so paths
    // (not only the turret's aim) use it. Needs CorrectedLocalizer in Constants.create(); without it the correction
    // only moves the aim.
    /** false = use the correction for aiming only and never touch the Pedro pose. Only with CAMERA_CORRECTION on. */
    public static boolean CORRECT_POSE = true;
    /** Fastest the camera may move the Pedro pose, so a correction never makes a path jerk. */
    public static double POSE_CORRECTION_IN_PER_SEC = 6.0;
    /**
     * A correction bigger than this is used for aiming but never moved into the pose. Real drift or a bump is
     * smaller; a bigger one more likely means a wrong field constant (e.g. FAR_WALL_DIRECTION_DEG).
     */
    public static double MAX_POSE_CORRECTION_IN = 12.0;

    // ---------------- Aiming ----------------
    /** Turret is "on target" when the estimated angle is within this of the desired angle. */
    public static double ON_TARGET_TOLERANCE_DEG = 2.0;
    /**
     * Hold still while the robot is still (2026-12-13, the turret crept while parked): each camera frame and each
     * feedback reading nudges the aim a little, so a parked robot's turret wandered. While the robot moves under
     * STILL_SPEED_IN_PER_SEC and turns under STILL_TURN_DEG_PER_SEC, the tracking turret keeps its angle until
     * the aim has moved more than this. Trim, a new raised CELL and any real move still go through. 0 = off.
     */
    public static double STILL_HOLD_DEG = 0.75;
    public static double STILL_SPEED_IN_PER_SEC = 1.0;
    public static double STILL_TURN_DEG_PER_SEC = 2.0;
}
