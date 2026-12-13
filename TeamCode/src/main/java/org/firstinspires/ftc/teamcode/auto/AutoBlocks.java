package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoCommands.parallel;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.race;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.sequential;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.step;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelCommands;
import com.pedropathing.ivy.groups.Groups;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeBallCounter;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCountConstants;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenMap;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretCommands;

/**
 * The pieces every auto routine is made from. Each returns an Ivy command built from the subsystem commands
 * TeleOp already uses, so a fix to shooting or intaking reaches every auto (and TeleOp) at once.
 */
public class AutoBlocks {
    // ---- tuning (public static: editable from Panels / FTC Dashboard)
    /** Speed cap (in/s) driving into POLLEN on the floor. */
    public static double FLOOR_INTAKE_SPEED = 35;
    /** A floor pickup that ends at a wall (the GARDEN): its last this-many in. at FLOOR_END_SPEED. */
    public static double FLOOR_END_IN = 5, FLOOR_END_SPEED = 12;
    /** Speed cap (in/s) driving into a FLOWER with the dropdown down. */
    public static double FLOWER_INTAKE_SPEED = 25;
    /** The last this-many in. into a FLOWER go at FLOWER_END_SPEED, so the robot stops on the grab point, not past it. */
    public static double FLOWER_END_IN = 5, FLOWER_END_SPEED = 5;
    /**
     * Only lower or raise the dropdown with its swing (RobotShape.DROPDOWN_SWING_REACH ahead) at least this far (in.)
     * from the wall in front: a FLOWER hangs there. Raised automatically once the robot has backed out that far.
     */
    public static double DROPDOWN_WALL_CLEAR = 5;
    /** Let the last POLLEN reach the transfer before feeding starts. */
    public static double INTAKE_SETTLE_MS = 200;
    /**
     * How long auto runs both intake motors for a volley: TeleOp's {@link IntakeConstants#FEED_ALL_SEC}, so auto
     * feeds the same burst the shot table and the shot boost were tuned with (the 0.3 s auto had before cut it short
     * of the 4 balls' ~0.23 s plus margin). Read live, so a change on Panels applies to both.
     */
    private static double feedSec() {
        return IntakeConstants.FEED_ALL_SEC;
    }
    /** Give up on one volley after this long (aim + spin-up + feed) so the routine keeps going. */
    public static double SHOOT_TIMEOUT_MS = 3000;
    /**
     * A volley counts as fired once the intake has fed for this share of its feed time (feedSec()). One that timed
     * out sooner (flywheel never at speed, turret never on target) didn't empty the robot: it keeps the POLLEN that
     * can't have left, the HIVE count only gets what can have gone in, and the robot picks up nothing more until a
     * later volley fires (G407: never more than 4 on board).
     */
    public static double VOLLEY_DONE_SHARE = 0.8;
    /**
     * Keep the flywheel at the speed for the up CELL from the start of auto to the end, so no volley waits for it to
     * spin up (top teams never let it stop in auto). Costs some battery; turn off if the battery sags in TeleOp.
     */
    public static boolean KEEP_FLYWHEEL_SPINNING = true;
    /**
     * Init menu: use the front POLLEN camera. It counts what goes into the intake ({@link PollenMap}): every volley
     * empties the robot, so "on board" = what came in since the last volley ({@link #onBoard}). With that count:
     * <ul>
     *   <li>anywhere: the intake turns off once the count reaches 4 (G407: no more than 4 SCORING ELEMENTS at
     *       once), see {@link #update};</li>
     *   <li>the middle: it looks down the lane first and drives it at full speed if it sees no POLLEN;</li>
     *   <li>a FLOWER or the GARDEN: balls the camera sees left behind (or knocked onto the floor) come off the
     *       count, and it goes back for them until the robot holds 4, using only the auto's spare time
     *       ({@link #spareMs}), then returns to the planned path;</li>
     *   <li>the HIVE tip count uses the counted POLLEN in each volley, not the planned number.</li>
     * </ul>
     */
    // The POLLEN camera was taken off the robot (its code removed on main, Dec 2026): always off.
    public static final boolean USE_POLLEN_CAMERA = false;
    /** Longest one camera grab may take (it also stops at PollenConstants.PICKUP_TIMEOUT_MS). */
    public static double CAMERA_GRAB_MS = 2500;
    /** Kept back from the camera's time for the next leg, which starts from wherever the grabs end (longer). */
    public static double CAMERA_RETURN_MS = 1200;
    /** Only go after POLLEN this close. */
    public static double CAMERA_REACH_IN = 40;
    /** How long to look down the middle lane, or beside a pickup, before deciding it's empty. */
    public static double CAMERA_LOOK_MS = 300;
    /** Standing at the look point at least this long (fresh frames from there), even if the back-off took longer. */
    public static double CAMERA_LOOK_MIN_MS = 100;

    /**
     * Seconds the rest of the plan needs once pickup i is done (Routine's rest(...), measured in the simulator, plus
     * 1 s), in the current shooting mode; null = no extras. Camera looks and grabs, and taking a short pickup again,
     * only use what the match clock has beyond that ({@link #spareMs}), so a start delay, a shove or a slow leg
     * leaves less for them instead of costing PARK or the last pickup.
     */
    private double[] restAfter = null;
    /** Most SCORING ELEMENTS a ROBOT may CONTROL at once (G407). */
    public static final int MAX_HELD = 4;
    /**
     * Camera on: once the count reaches MAX_HELD the intake runs this much longer (so the 4th POLLEN goes all the
     * way in), then stops, whatever command started it. Tune on the robot: balls closer together than drive speed
     * times this could let a 5th in.
     */
    public static double FULL_STOP_MS = 150;
    private long fullSinceNanos = 0;

    // ---- POLLEN on board: intake current first (IntakeBallCounter, once calibrated), then the POLLEN camera ----
    private final IntakeBallCounter ballCounter = new IntakeBallCounter();
    /**
     * Taking a FLOWER or the GARDEN again when the count says it came up short needs this much spare time to start (a
     * retry that finds the missing POLLEN takes 2.0-2.4 s in the sim). One that finds nothing waits out the whole
     * FLOWER_HOLD_SEC (~5.3 s at a FLOWER), so a retry also gives up when the spare time runs out
     * ({@link #retryIfShort}): the rest of the plan and PARK keep the time they need.
     */
    public static double RETRY_NEEDS_MS = 2500;

    /**
     * Waiting for more POLLEN (a retry, the hold at a FLOWER) gives up while this much spare time is still left: the
     * time checks after it (the last pickup, PARK) want at least the same seconds, so giving up at exactly 0 spare
     * fails them by a loop and the robot shoots instead of parking.
     */
    public static double RETRY_GIVE_UP_MS = 250;

    /** The pickup the plan is at (its index in the order), for the spare-time checks inside a pickup. -1 = none. */
    private int pickupIndex = -1;

    /** True when the rest of the plan needs the time from here on (see {@link #spareMs}): stop waiting for POLLEN. */
    private boolean outOfSpare() {
        return restAfter != null && pickupIndex >= 0 && pickupIndex < restAfter.length && spareMs(pickupIndex) < RETRY_GIVE_UP_MS;
    }
    /**
     * Intake current counting on: start the roller bed right after each volley. The robot is empty then, so the
     * counter re-measures "empty" for this battery and these rollers (see IntakeBallCounter), and the rollers are
     * already up to speed at the next pickup.
     */
    public static boolean INTAKE_ON_AFTER_VOLLEY = true;
    /**
     * Intake current counting on: run the roller bed for a moment at the start with the preload in (while the
     * flywheel spins up), so the counter learns what one ball's step is today (IntakeBallCounter self-scale; the
     * self-zero after the preload volley gives the empty level). Stops by itself after SCALE_SAMPLE_SEC, when the
     * preload is fed, or once the robot is PRELOAD_MEASURE_MAX_IN from where it started (G407: with 4 on board,
     * don't intake where a 5th could be on the floor).
     */
    public static boolean MEASURE_PRELOAD_CURRENT = true;
    public static double PRELOAD_MEASURE_MAX_IN = 24;
    private Pose preloadMeasuredFrom = null;
    /** A retry that brought nothing in means the count can't be trusted today: no more retries this auto. */
    private boolean retriesOff = false;
    /** After a pickup that reads short, wait up to this long for the last ball to roll in before calling it short. */
    public static double COUNT_DECIDE_MS = 250;
    private final PollenMap pollenMap = new PollenMap();
    /** Camera on: when the camera saw each POLLEN go in since the last volley, and the current count right then. */
    private final List<long[]> cameraIns = new ArrayList<>();
    private int cameraSeenIn = 0;
    /** Seconds the intake has fed since the current volley started ({@link #update}). */
    private double volleyFedSec = 0;
    private boolean wasFeeding = false;
    private long lastUpdateNanos = 0;
    /**
     * POLLEN still on board (planned count) from a volley that didn't fire or was held (up CELL out of reach),
     * -1 = none. Until a volley fires, a pickup that could take the robot past 4 is skipped ({@link #mustSkipPickup}).
     */
    private int kept = -1;
    /** On board from pickups since the last volley, beyond what the camera itself saw go in. */
    private int fromPickups = HiveSide.PRELOAD;
    /** pollenMap.collected() at the last volley. */
    private int collectedAtShot = 0;
    /** During a pickup: collected() at its start, and the balls already in its area then. */
    private int collectedAtPickup = 0;
    private java.util.Set<Integer> areaBefore = new java.util.TreeSet<>();

    /** Longest a turn in place may take (to face the HIVE, or to line up with a pickup). */
    public static double TURN_TIMEOUT_MS = 1000;
    /** Close enough to a heading to start a pickup or call a turn done. */
    public static double ALIGN_DEG = 8;
    /**
     * true  = shoot while driving the next leg, as soon as the robot is on the raised CELL's side; fastest.
     * false = stop to shoot: before the leg if the raised CELL can be reached from here, else at the end of it.
     * Switch this in the init menu. Off by default: in the KilowattSim test (2026-12-08) moving volleys missed about
     * a third of their shots (the table's steep shots cross the field at only 35-55 in/s, so the robot's own speed
     * pushes them sideways and every inch/s of error in the lead counts), and a miss the HIVE camera doesn't catch
     * makes the auto think the HIVE tipped when it didn't. Stopped: 36.6 points average vs 28.7. Turn it on once
     * moving shots go in on the field (tune the shot table and TurretConstants.LEAD_MOVING_SHOTS first).
     */
    public static boolean SHOOT_WHILE_DRIVING = false;
    /**
     * false = TEST MODE (init menu SHOOTING OFF): the auto drives and picks up exactly as it would, but never spins the
     * flywheel, turns the turret or feeds. Each volley is skipped (it waits feedSec(), so the timing stays close) and
     * the robot carries on as if it had fired; the intake current isn't used for counting (planned counts), so a robot
     * run with no POLLEN in it doesn't take every pickup for a miss. Run it with no POLLEN loaded.
     */
    public static boolean SHOOTING = true;

    /**
     * true = PATHS ONLY (init menu): drive the routine's paths, turns and waits and nothing else. No intake, dropdown,
     * flywheel, turret or feeding; no FLOWER hold, count checks, retries or camera grabs, and volleys are skipped
     * without waiting. The robot makes the same decisions as the full routine (the HIVE plan still assumes each volley
     * went in), so it drives exactly the legs a match would, all of them: the time checks that would skip the last
     * pickup or park early are off. Load no POLLEN. For checking the paths on the field; with "Pause at each point"
     * (AutoCommands.PAUSE_AT_END_SEC) it stops at the end of every path.
     */
    public static boolean PATHS_ONLY = false;

    /** Shooting for real: SHOOTING on and not PATHS ONLY. */
    private static boolean shooting() {
        return SHOOTING && !PATHS_ONLY;
    }

    /** Intake on, unless PATHS ONLY. */
    private Command intakeOn() {
        return PATHS_ONLY ? Commands.instant(() -> {}) : IntakeCommands.intake(robot.intake);
    }

    /** Counting POLLEN by the intake current: calibrated, and not in TEST MODE (SHOOTING off). */
    private static boolean currentCounts() {
        return shooting() && IntakeBallCounter.calibrated();
    }
    public static double PARK_NEEDS_SEC = 2.0;

    private final Follower follower;
    private final Robot robot;
    private final AutoPaths paths;
    private final AutoClock clock;
    private final HiveSide hive;

    public AutoBlocks(Follower follower, Robot robot, AutoPaths paths, AutoClock clock) {
        this.follower = follower;
        this.robot = robot;
        this.paths = paths;
        this.clock = clock;
        this.hive = new HiveSide(robot.tracker);
        Aim.reset();
        ballCounter.set(HiveSide.PRELOAD);
    }

    /** Which CELL is up and what auto has put in it (for telemetry). */
    public HiveSide hive() {
        return hive;
    }

    // ------------------------------------------------------------------ driving

    /** Drive one leg, or several joined into one smooth path, at full speed. */
    public Command drive(Leg... legs) {
        return drive(0, false, legs);
    }

    /** maxSpeed in/s (0 = no cap); settle = wait until the robot is still at the end. */
    public Command drive(double maxSpeed, boolean settle, Leg... legs) {
        Path p = paths.get(maxSpeed, legs);
        return step(label(legs), AutoCommands.follow(follower, () -> p, settle));
    }

    /** Straight line from wherever the robot is when this step starts. */
    public Command driveTo(String label, Pose redTarget, Heading heading) {
        return step(label, AutoCommands.follow(follower, () -> paths.fromHere(redTarget, heading), false));
    }

    public Command park() {
        return driveTo("park", FieldPoses.PARK, Heading.tangent());
    }

    // ------------------------------------------------------------------ intake

    /** Intake POLLEN off the floor: roller bed on, line up, creep along the legs. The intake keeps running afterwards. */
    public Command floorIntake(Leg... legs) {
        Path in = paths.get(legs);
        // into a wall (the GARDEN): the last FLOOR_END_IN slowly, so the front plates stop at the wall, not on it
        if (RobotShape.wallGap(in.endPose().x(), in.endPose().y()) < RobotShape.FRONT + 3)
            in = paths.slowEnd(in, FLOOR_INTAKE_SPEED, FLOOR_END_IN, FLOOR_END_SPEED, legs[0].heading);
        else if (FLOOR_INTAKE_SPEED > 0) in = paths.get(FLOOR_INTAKE_SPEED, legs);
        Path drive = in;
        return sequential(intakeOn(), lineUp(legs),
                step(label(legs), AutoCommands.follow(follower, () -> drive, false)), driven());
    }

    /**
     * Loose balls (the middle): like {@link #floorIntake}, but with the POLLEN camera on it looks down the legs first
     * and drives them at full speed (intake still running) if it sees no POLLEN in {@code area}.
     */
    public Command looseIntake(double[] area, Leg... legs) {
        if (!USE_POLLEN_CAMERA || PATHS_ONLY) return floorIntake(legs);
        return sequential(
                IntakeCommands.intake(robot.intake),
                // it looks down the lane while it lines up, and for fresh frames once it's lined up
                parallel(sequential(lineUp(legs), Commands.waitMs(CAMERA_LOOK_MIN_MS)), Commands.waitMs(CAMERA_LOOK_MS)),
                Commands.conditional(() -> seenIn(area, 72) != null,
                        step("camera: POLLEN seen", drive(FLOOR_INTAKE_SPEED, false, legs)),
                        step("camera: lane empty", drive(0, false, legs))));
    }

    /** Call every loop, after Robot.update(): keeps the POLLEN counts (intake current, camera) current. */
    public void update() {
        long now = System.nanoTime();
        if (wasFeeding && lastUpdateNanos != 0) volleyFedSec += (now - lastUpdateNanos) / 1e9;
        wasFeeding = robot.intake.mode() == Intake.Mode.FEED;
        lastUpdateNanos = now;
        Aim.setCell(robot.tracker.aimPoint());
        if (stowWhenClear && dropdownCanSwing()) {
            robot.dropdown.stow();
            stowWhenClear = false;
        }
        preAimTurret();
        boolean intaking = robot.intake.mode() == Intake.Mode.INTAKE && !robot.intake.unjamming();
        if (currentCounts())
            ballCounter.update(intaking, intaking ? robot.intake.readCurrentA() : Double.NaN, System.nanoTime());
        if (preloadMeasuredFrom != null) {
            if (ballCounter.measuringFull() && follower.pose().distance(preloadMeasuredFrom) > PRELOAD_MEASURE_MAX_IN)
                ballCounter.endFull();
            if (!ballCounter.measuringFull()) { // done: the roller bed was only on for this
                preloadMeasuredFrom = null;
                if (robot.intake.mode() == Intake.Mode.INTAKE) robot.intake.stop();
            }
        }
        if (USE_POLLEN_CAMERA) {
            pollenMap.update(follower.pose(), java.util.Collections.<double[]>emptyList(), robot.intake.mode() == Intake.Mode.INTAKE);
            for (; cameraSeenIn < pollenMap.collected(); cameraSeenIn++)
                cameraIns.add(new long[] {System.nanoTime(), ballCounter.count()});
        }
        // G407 guard: never keep intaking with 4 on board (needs a count: the intake current or the camera). With
        // both, onBoard() adds balls the camera saw go in that the current hasn't caught up with yet.
        if (onBoard() < MAX_HELD || ballCounter.measuringFull()) {
            fullSinceNanos = 0;
        } else {
            if (fullSinceNanos == 0) fullSinceNanos = System.nanoTime();
            if (elapsedMs(fullSinceNanos) >= FULL_STOP_MS && robot.intake.mode() == Intake.Mode.INTAKE) robot.intake.stop();
        }
    }

    /**
     * POLLEN on board, best estimate, -1 if unknown. First choice: the intake current ({@link IntakeBallCounter},
     * once IntakeCountConstants.AMPS_WITH_BALLS is calibrated), when it has measured since the last volley. Second: the
     * POLLEN camera's count ({@link #cameraCount}), which can miss a ball it never saw. Last: what the current count
     * knows without measuring (4 preloaded, 0 after a volley).
     */
    public int onBoard() {
        boolean current = currentCounts();
        if (current && ballCounter.measured()) return ballCounter.count() + notYetIn(ballCounter.count());
        if (USE_POLLEN_CAMERA) return cameraCount();
        return current ? ballCounter.count() : -1;
    }

    /**
     * The camera's count: since the last volley, every ball it saw go into the intake, plus what pickups gave that
     * it can't see go in (FLOWER POLLEN sits off the floor). -1 with the camera off.
     */
    public int cameraCount() {
        return USE_POLLEN_CAMERA ? fromPickups + pollenMap.collected() - collectedAtShot : -1;
    }

    /**
     * POLLEN the camera saw go in that the current count can't include yet (the intake stopped, by the G407 guard
     * say, before the current reading caught up with them). A ball the current did catch isn't counted twice: what
     * the current has added since the first of them comes off.
     */
    private int notYetIn(int currentCount) {
        if (!USE_POLLEN_CAMERA || cameraIns.isEmpty()) return 0;
        long lag = (long) ((IntakeCountConstants.COUNT_FILTER_SEC + IntakeCountConstants.COUNT_HOLD_SEC) * 1e9);
        long confirmed = ballCounter.confirmedAtNanos();
        int n = 0;
        long base = -1;
        for (long[] in : cameraIns)
            if (in[0] > confirmed - lag) {
                if (n++ == 0) base = in[1];
            }
        return n == 0 ? 0 : Math.max(0, (int) base + n - currentCount);
    }

    /** onBoard(), or the current's live reading if that's already higher (a ball the hold hasn't confirmed yet). */
    private int liveCount() {
        int r = ballCounter.reading();
        return Math.max(onBoard(), r + notYetIn(r));
    }

    /** True if the intake current has measured the robot empty: a volley would shoot nothing. */
    private boolean knownEmpty() {
        // (not while a ball is on its way in: the last ball of the middle sweep, say, that the count hasn't caught)
        return currentCounts() && ballCounter.measured() && onBoard() == 0 && !ballCounter.ballArriving();
    }

    /** For telemetry, e.g. "3 (intake current), camera says 3". */
    public String countText() {
        boolean current = currentCounts();
        String zero = current ? String.format(java.util.Locale.US, " [zero %+.2f A, step x%.2f%s]", ballCounter.offsetAmps(), ballCounter.scale(), retriesOff ? ", retries off" : "") : "";
        String main = onBoard() < 0 ? "unknown (calibrate AMPS_WITH_BALLS or turn the camera on)"
                : onBoard() + (current && ballCounter.measured() ? " (intake current)" : USE_POLLEN_CAMERA ? " (camera)" : " (not measured yet)");
        if (USE_POLLEN_CAMERA && current && ballCounter.measured()) {
            int cam = cameraCount();
            main += ", camera says " + cam + (Math.abs(cam - ballCounter.count()) >= 2 ? "  << DISAGREE" : "");
        }
        return main + zero;
    }

    /** Before a pickup: remember the count and which balls were already in its area. */
    public Command pickupStarts(Pickup p) {
        if (!USE_POLLEN_CAMERA) return Commands.instant(() -> {});
        return Commands.instant(() -> {
            collectedAtPickup = pollenMap.collected();
            areaBefore = p.cameraArea == null ? new java.util.TreeSet<>() : pollenMap.idsIn(fieldRect(p.cameraArea));
        });
    }

    /**
     * After a pickup: it should have given {@code p.load}, less the balls the camera now sees in its area that it
     * left behind (GARDEN: any ball still there; FLOWER: any new ball on the floor, knocked off). If the camera saw
     * more than that go in, trust the camera.
     */
    public Command pickupEnds(Pickup p) {
        if (!USE_POLLEN_CAMERA || PATHS_ONLY) return fullByPlan(p);
        return Commands.instant(() -> {
            int seen = pollenMap.collected() - collectedAtPickup;
            int leftBehind = 0;
            if (p.cameraArea != null) {
                java.util.Set<Integer> now = pollenMap.idsIn(fieldRect(p.cameraArea));
                if (p == Pickup.AF || p == Pickup.SF) now.removeAll(areaBefore); // FLOWER balls sit off the floor: only new floor balls fell out
                leftBehind = now.size();
            }
            int gave = Math.max(Math.max(0, p.load - leftBehind), seen);
            fromPickups += gave - seen;
        });
    }

    /**
     * Camera on, at a FLOWER: POLLEN the camera now sees on the floor in front of it ({@code p.cameraArea}) that
     * weren't there when the pickup started, i.e. knocked off, and still there (not grabbed since). Taking the FLOWER
     * again can't bring them back. 0 with the camera off and for the GARDEN (a ball left there is still on the
     * GARDEN, where taking it again finds it).
     */
    private int knockedOff(Pickup p) {
        if (!USE_POLLEN_CAMERA || PATHS_ONLY || p.cameraArea == null || (p != Pickup.AF && p != Pickup.SF)) return 0;
        java.util.Set<Integer> now = pollenMap.idsIn(fieldRect(p.cameraArea));
        now.removeAll(areaBefore);
        return now.size();
    }

    /**
     * G407 fallback when nothing counts the POLLEN (intake current not calibrated, camera off): after a pickup that
     * should have filled the robot (a FLOWER or the GARDEN), stop the intake until the next volley, so it doesn't sweep
     * up a missed POLLEN on the way and hold 5. KilowattSim test (2026-12-08): without it the robot picked up a missed
     * preload ball driving away from the alliance FLOWER and was called for G407.
     */
    private Command fullByPlan(Pickup p) {
        return Commands.instant(() -> {
            if (onBoard() < 0 && p.load >= MAX_HELD && robot.intake.mode() == Intake.Mode.INTAKE) robot.intake.stop();
        });
    }

    /** A red-side rectangle {x0, y0, x1, y1} as field coordinates for our alliance. */
    private double[] fieldRect(double[] red) {
        if (robot.tracker.alliance() == Alliance.RED) return red;
        return new double[] {144 - red[2], 144 - red[3], 144 - red[0], 144 - red[1]};
    }

    /** Milliseconds extras may use right now after pickup i: AUTO time left less what the rest of the plan needs. */
    private double spareMs(int i) {
        if (restAfter == null || i >= restAfter.length) return 0;
        return (clock.secondsLeft() - restAfter[i]) * 1000;
    }

    /**
     * After a FLOWER or the GARDEN: if the intake current (calibrated) says it gave fewer than 4 and there is spare
     * time, go back to where the pickup starts and take it again, once. Top teams don't leave POLLEN on a FLOWER.
     * Not for POLLEN the camera saw fall off the FLOWER onto the floor ({@link #knockedOff}): it isn't on the FLOWER
     * any more, and one the camera grab left there is too close to a wall or the FLOWER to reach.
     */
    public Command retryIfShort(Pickup p, int i) {
        if (p.load <= 0) return Commands.instant(() -> {});
        int[] before = {0};
        int full = Math.min(MAX_HELD, p.load);
        // what taking it again could still bring: not the POLLEN the camera saw land on the floor (knockedOff)
        java.util.function.IntSupplier want = () -> full - knockedOff(p);
        return Commands.conditional(() -> currentCounts() && spareMs(i) >= RETRY_NEEDS_MS && !retriesOff,
                sequential(
                        // a full pickup reads 4 by now and costs nothing; give a short one a moment for the last ball
                        step("count check", countDecides(() -> ballCounter.measured() && liveCount() >= want.getAsInt())),
                        Commands.conditional(() -> ballCounter.measured() && liveCount() < want.getAsInt(),
                                sequential(
                                        race(step("short: take it again", sequential(
                                                Commands.instant(() -> before[0] = onBoard()),
                                                AutoCommands.follow(follower, () -> paths.fromHere(p.entry, Heading.constant(p.entryDeg)), false),
                                                p.take(this),
                                                // nothing more came in: the pickup was full and the count reads low (recalibrate)
                                                step("count check", countDecides(() -> onBoard() > before[0])),
                                                Commands.instant(() -> { if (onBoard() <= before[0]) retriesOff = true; }))),
                                                // the time the rest of the plan needs isn't the retry's: give up before the spare runs out
                                                sequential(Commands.waitUntil(() -> spareMs(i) < RETRY_GIVE_UP_MS),
                                                        step("retry: out of time", Commands.instant(() -> {})))),
                                        // cut off at a FLOWER: the dropdown goes up once the robot has backed out (update)
                                        Commands.instant(() -> stowWhenClear = true)),
                                Commands.instant(() -> {}))),
                Commands.instant(() -> {}));
    }

    /**
     * Known spot, POLLEN camera on: while the robot holds fewer than MAX_HELD and the camera sees a POLLEN left in
     * front of where pickup {@code p} was (inside {@code p.cameraArea}), go get it. The next leg then starts from
     * wherever the robot ended up ({@link AutoPaths#travel}). Only with spare time left. It tries at most
     * MAX_HELD - onBoard() balls, so even a ball the camera misses going in can't take it past 4.
     */
    public Command cameraCleanup(Pickup p, int i) {
        if (!USE_POLLEN_CAMERA || PATHS_ONLY || p.cameraArea == null) return pickupEnds(p);
        // back off a little first (the way the next leg leaves anyway), so the camera sees the floor beside the spot
        Pose look = new Pose(p.exit.x() + CAMERA_LOOK_BACK_IN * Math.cos(Math.toRadians(p.exitDeg)),
                p.exit.y() + CAMERA_LOOK_BACK_IN * Math.sin(Math.toRadians(p.exitDeg)), 0);
        double entryHeading = p.entryDeg;
        int[] tries = {0};
        long[] lookFrom = {0, 0}; // started backing off, got to the look point
        Command grabOne = Commands.lazy(() -> sequential(
                race(Commands.instant(() -> {}),
                        Commands.waitMs(Math.max(0, Math.min(CAMERA_GRAB_MS, spareMs(i) - CAMERA_RETURN_MS)))),
                Commands.instant(() -> tries[0]++)));
        int[] room = {0};
        Command grabs = Commands.conditional(
                () -> spareMs(i) >= CAMERA_RETURN_MS + 500 && onBoard() < MAX_HELD && seenIn(p.cameraArea, CAMERA_REACH_IN) != null,
                step("camera grab", sequential(
                        Commands.instant(() -> { tries[0] = 0; room[0] = MAX_HELD - onBoard(); }),
                        Groups.loop(grabOne).until(() -> tries[0] >= room[0] || onBoard() >= MAX_HELD
                                || spareMs(i) < CAMERA_RETURN_MS + 500
                                || seenIn(p.cameraArea, CAMERA_REACH_IN) == null),
                        brakeNearWall())),
                Commands.instant(() -> {}));
        // Intake current calibrated and it reads 4: the robot is full, so there's nothing to look for (it can't take
        // more). Otherwise look, even if the camera's own count says 4: a ball knocked off where the camera couldn't
        // see it only shows up now. Give the current a moment to catch up with the last ball first.
        return sequential(
                step("count check", countDecides(() -> !currentCounts() || (ballCounter.measured() && liveCount() >= MAX_HELD))),
                Commands.conditional(() -> spareMs(i) >= CAMERA_RETURN_MS + 500
                        && !(currentCounts() && ballCounter.measured() && liveCount() >= MAX_HELD),
                sequential(
                        Commands.instant(() -> lookFrom[0] = System.nanoTime()),
                        step("camera look", AutoCommands.follow(follower, () -> paths.fromHere(look, Heading.constant(entryHeading)), false)),
                        Commands.instant(() -> lookFrom[1] = System.nanoTime()),
                        // the camera watches the floor while backing off: only the rest of CAMERA_LOOK_MS (at least
                        // CAMERA_LOOK_MIN_MS of frames from the look point) is spent standing
                        Commands.waitUntil(() -> elapsedMs(lookFrom[0]) >= CAMERA_LOOK_MS && elapsedMs(lookFrom[1]) >= CAMERA_LOOK_MIN_MS),
                        pickupEnds(p),
                        grabs),
                pickupEnds(p)));
    }

    /** Camera grabs leave POLLEN closer than this (in.) to a wall alone. */
    public static double CAMERA_WALL_MARGIN_IN = 7;
    /**
     * ... and POLLEN closer than this (in.) to a FLOWER (one knocked off it, say): the robot is 13.7 in. wide, so
     * driving up to it the robot's side or corner would hit the FLOWER (RobotShape, FLOWER size assumed).
     */
    public static double CAMERA_FLOWER_MARGIN_IN = 10;

    /** Camera on, after a FLOWER or the GARDEN: back off this far (in.) before looking for POLLEN left behind. */
    public static double CAMERA_LOOK_BACK_IN = 16; // the PollenCam sees +/-30 deg: from here it covers the floor beside the spot

    private static double elapsedMs(long since) {
        return (System.nanoTime() - since) / 1e6;
    }

    /** The POLLEN the camera reports nearest, if it's inside {@code area} (red side: x0, y0, x1, y1) and close. */
    private double[] seenIn(double[] area, double reach) {
        return null; // no POLLEN camera
    }


    /**
     * Take POLLEN off a FLOWER: intake on; line up with the dropdown going down (only once its swing has room, see
     * DROPDOWN_WALL_CLEAR); creep in, the last FLOWER_END_IN slowly so it stops on the grab point. The dropdown stays
     * down: it can't swing up at the FLOWER, so {@link #update} raises it once the robot has backed out far enough,
     * and nothing turns the robot until then (Heading keeps legs square to the FLOWER, {@link #turnTo} backs out).
     */
    public Command flowerIntake(Leg... legs) {
        Path in = paths.slowEnd(paths.get(legs), FLOWER_INTAKE_SPEED, FLOWER_END_IN, FLOWER_END_SPEED, legs[0].heading);
        // The same legs, dropdown up, no intake, no hold. It still waits at the line-up as long as a match would for
        // the dropdown to go down (at most TURN_TIMEOUT_MS for the swing to have room: nothing to hang on): without
        // that the creep started while the robot was still sliding sideways off the leg before, and its corner
        // passed 0.1 in. from the FLOWER.
        if (PATHS_ONLY) return sequential(
                parallel(lineUp(legs), sequential(
                        race(Commands.waitUntil(this::dropdownCanSwing), Commands.waitMs(TURN_TIMEOUT_MS)),
                        Commands.waitMs(IntakeConstants.DROPDOWN_MOVE_SEC * 1000))),
                backOnLine(legs), step(label(legs), AutoCommands.follow(follower, () -> in, false)), driven());
        return sequential(
                IntakeCommands.intake(robot.intake),
                Commands.instant(() -> stowWhenClear = false),
                parallel(lineUp(legs), sequential( // dropdown goes down while it lines up
                        Commands.waitUntil(this::dropdownCanSwing),
                        IntakeCommands.deployDropdown(robot.dropdown))),
                backOnLine(legs), // pushed meanwhile
                step(label(legs), AutoCommands.follow(follower, () -> in, false)),
                flowerHold(),
                driven(),
                Commands.instant(() -> stowWhenClear = true));
    }

    /**
     * Seconds to stay at a FLOWER, pushing in with the intake running, after the drive in ends: the POLLEN come out
     * of the bottom one at a time. KilowattSim's estimate is 0.75 s each; the first usually comes out while driving
     * in, so 3 more = ~2.3 s. MEASURE: time how long the robot takes to pull all 4 from a FLOWER once it is in
     * place, and set this to that. Ends early when the intake current (calibrated) reads 4. 0 = don't wait.
     */
    public static double FLOWER_HOLD_SEC = 2.3;
    /**
     * While holding at a FLOWER, keep aiming this far (in.) past where the robot is, straight ahead on the line it
     * came in on: it creeps in until the FLOWER stops it and then keeps pushing gently (about 20% power).
     */
    public static double FLOWER_PUSH_IN = 2.0;

    /**
     * Stay at the FLOWER, pushing in, until the intake reads full or FLOWER_HOLD_SEC is up, or the rest of the plan
     * needs the time ({@link #outOfSpare}). The plan's times assume a full FLOWER, whose hold ends as soon as the
     * current reads 4; a short one (or no calibrated current) holds the whole FLOWER_HOLD_SEC.
     */
    private Command flowerHold() {
        if (FLOWER_HOLD_SEC <= 0) return Commands.instant(() -> {});
        long[] from = {0};
        Pose[] start = {null};
        return step("hold at the FLOWER", sequential(
                Commands.instant(() -> {
                    from[0] = System.nanoTime();
                    start[0] = follower.pose();
                }),
                race(Commands.infinite(() -> {
                            Pose p0 = start[0], p = follower.pose();
                            double h = p0.heading(), ux = Math.cos(h), uy = Math.sin(h);
                            double along = (p.x() - p0.x()) * ux + (p.y() - p0.y()) * uy + FLOWER_PUSH_IN;
                            follower.hold(new Pose(p0.x() + along * ux, p0.y() + along * uy, h));
                        }),
                        Commands.waitUntil(() -> elapsedMs(from[0]) >= FLOWER_HOLD_SEC * 1000
                                || (currentCounts() && ballCounter.measured() && liveCount() >= MAX_HELD)
                                || outOfSpare()))));
    }

    /** Raise the dropdown as soon as its swing has room ({@link #update}). */
    private boolean stowWhenClear = false;

    /**
     * True if the dropdown can go up or down without its swing coming within DROPDOWN_WALL_CLEAR of a wall (or the
     * FLOWER on it): both where the robot is and where it will be when the move ends, at its current speed (a robot
     * still rolling in toward the FLOWER waits until it has stopped short of it).
     */
    public boolean dropdownCanSwing() {
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        double t = IntakeConstants.DROPDOWN_MOVE_SEC;
        Pose then = new Pose(p.x() + v.vx * t, p.y() + v.vy * t, p.heading() + v.omega * t);
        return Math.min(RobotShape.swingWallGap(p), RobotShape.swingWallGap(then)) >= DROPDOWN_WALL_CLEAR;
    }

    /** When the last pickup drive ended: the last ball's current shows up from then on. */
    private long pickupDrivenNanos = 0;

    private Command driven() {
        return Commands.instant(() -> pickupDrivenNanos = System.nanoTime());
    }

    /**
     * Until {@code settled}, or COUNT_DECIDE_MS after the pickup drive ended (the dropdown going up already used
     * most of that, so a FLOWER rarely waits at all).
     */
    private Command countDecides(java.util.function.BooleanSupplier settled) {
        return Commands.waitUntil(() -> settled.getAsBoolean() || elapsedMs(pickupDrivenNanos) >= COUNT_DECIDE_MS);
    }

    // ------------------------------------------------------------------ turning in place

    /** Turn in place to a field heading (rad), until within ALIGN_DEG or TURN_TIMEOUT_MS. */
    public Command turnTo(String label, java.util.function.DoubleSupplier fieldHeading) {
        return turnTo(label, fieldHeading, follower::pose);
    }

    /**
     * Same, holding the robot at {@code at} (field) while it turns, e.g. the point a pickup starts from. At a FLOWER
     * it first backs straight out of the FLOWER's zone (RobotShape): a corner swung round there would hit it.
     */
    public Command turnTo(String label, java.util.function.DoubleSupplier fieldHeading, java.util.function.Supplier<Pose> at) {
        java.util.function.Supplier<Pose> hold = () -> {
            Pose p = at.get();
            return RobotShape.inFlowerZone(p) ? follower.pose() : p;
        };
        return sequential(settleNearFlower(fieldHeading, hold), leaveFlower(), turnInPlace(label, fieldHeading, hold));
    }

    /**
     * A turn in place (more than ALIGN_DEG) that starts while the robot still rolls toward a FLOWER at over
     * FLOWER_SETTLE_SPEED (in/s), within RobotShape.FLOWER_HOLD_IN + FLOWER_SETTLE_MARGIN_IN of it or coasting to
     * there, first holds the turn's point until the robot has stopped closing in and is that far out again (or as far
     * as that point; at most FLOWER_SETTLE_MS). A leg that ends at the far FLOWER's line-up point still doing 15-18
     * in/s would otherwise slide on while turning (a turn in place also drifts 1-2 in.), close enough for a corner
     * to sweep into the FLOWER. Elsewhere it turns at once.
     */
    public static double FLOWER_SETTLE_SPEED = 4, FLOWER_SETTLE_MARGIN_IN = 3, FLOWER_SETTLE_MS = 600;

    private Command settleNearFlower(java.util.function.DoubleSupplier fieldHeading, java.util.function.Supplier<Pose> at) {
        return Commands.lazy(() -> {
            Pose p = follower.pose();
            com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
            double speed = v.magnitude(), coast = speed * speed / (2 * Router.ACCEL); // where it would coast to
            double x = p.x() + coast * Math.cos(v.theta()), y = p.y() + coast * Math.sin(v.theta());
            double clear = RobotShape.FLOWER_HOLD_IN + FLOWER_SETTLE_MARGIN_IN;
            if (closingOnFlower() < FLOWER_SETTLE_SPEED
                    || Math.abs(angleError(p.heading(), fieldHeading.getAsDouble())) < Math.toRadians(ALIGN_DEG)
                    || Math.min(RobotShape.flowerGap(p.x(), p.y()), RobotShape.flowerGap(x, y)) >= clear)
                return Commands.instant(() -> {});
            Pose a = at.get();
            double out = Math.min(clear, RobotShape.flowerGap(a.x(), a.y()) - 0.5);
            follower.hold(new Pose(a.x(), a.y(), p.heading()));
            return step("hold still, then turn", race(Commands.waitUntil(() -> closingOnFlower() < FLOWER_SETTLE_SPEED
                            && RobotShape.flowerGap(follower.pose().x(), follower.pose().y()) >= out),
                    Commands.waitMs(FLOWER_SETTLE_MS)));
        });
    }

    /** How fast (in/s) the robot is closing in on the nearest FLOWER (negative: moving away). */
    private double closingOnFlower() {
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        double dt = 0.05;
        return (RobotShape.flowerGap(p.x(), p.y()) - RobotShape.flowerGap(p.x() + v.vx * dt, p.y() + v.vy * dt)) / dt;
    }

    /** At a FLOWER: back straight away from its wall until out of its zone, still square to it. Else nothing. */
    public Command leaveFlower() {
        return Commands.conditional(() -> RobotShape.inFlowerZone(follower.pose()),
                step("back out of the FLOWER", Commands.lazy(() -> {
                    Pose out = RobotShape.outOfFlowerZone(follower.pose());
                    return AutoCommands.follow(follower, () -> out == null ? null
                            : com.pedropathing.api.Paths.line(follower.pose(), out).constant(follower.pose().heading()), false);
                })),
                Commands.instant(() -> {}));
    }

    /**
     * G402: a turn in place plans its way round the middle from the turn's point (Heading.fitMiddle / middleTurnVia),
     * but a leg hands over a few inches early, still moving: started from where the robot is, the turn would swing
     * a corner within this (in.) of the middle (or over it). Then it first holds the point, heading kept, until a
     * turn from where it is would keep this clear (at most TURN_TIMEOUT_MS).
     */
    public static double MIDDLE_TURN_START_CLEAR_IN = 1.0;

    private Command turnInPlace(String label, java.util.function.DoubleSupplier fieldHeading, java.util.function.Supplier<Pose> at) {
        return step(label, Commands.lazy(() -> {
            Pose p = at.get();
            // G402: near the middle, no part of the robot swings over it (Heading.fitMiddle / middleTurnVia)
            double h = Heading.fitMiddle(p.x(), fieldHeading.getAsDouble(), Heading.MIDDLE_TURN_MARGIN_IN);
            Pose now = follower.pose();
            if (!Heading.turnClearOfMiddle(now.x(), now.heading(), h, MIDDLE_TURN_START_CLEAR_IN)
                    && Heading.turnClearOfMiddle(p.x(), now.heading(), h, MIDDLE_TURN_START_CLEAR_IN)) {
                follower.hold(new Pose(p.x(), p.y(), now.heading()));
                return sequential(race(Commands.waitUntil(() -> Heading.turnClearOfMiddle(follower.pose().x(),
                                        follower.pose().heading(), h, MIDDLE_TURN_START_CLEAR_IN)),
                                Commands.waitMs(TURN_TIMEOUT_MS)),
                        Commands.lazy(() -> turnAt(p, h)));
            }
            return turnAt(p, h);
        }));
    }

    /** Turn in place at {@code p} to {@code h}, the long way round if the short way would swing over the middle. */
    private Command turnAt(Pose p, double h) {
        double via = Heading.middleTurnVia(p.x(), follower.pose().heading(), h);
        turnGoal = h; // for the turret's pre-aim
        Command first = Double.isNaN(via) ? Commands.instant(() -> {}) : sequential(
                Commands.instant(() -> follower.hold(new Pose(p.x(), p.y(), via))),
                race(Commands.waitUntil(() -> Math.abs(angleError(follower.pose().heading(), via)) < Math.toRadians(30)),
                        Commands.waitMs(TURN_TIMEOUT_MS)));
        if (Double.isNaN(via)) follower.hold(new Pose(p.x(), p.y(), h));
        return sequential(first, Commands.instant(() -> follower.hold(new Pose(p.x(), p.y(), h))),
                race(Commands.waitUntil(() -> Math.abs(angleError(follower.pose().heading(), h)) < Math.toRadians(ALIGN_DEG)),
                        Commands.waitMs(TURN_TIMEOUT_MS)), Commands.instant(() -> turnGoal = Double.NaN));
    }

    /**
     * Pushed this far (in.) off a FLOWER's line while the dropdown goes down: line up again. (Coming in, a robot
     * slides up to ~6 in. sideways while it lines up and the creep pulls it back on; more than that is a push.)
     */
    public static double LINE_UP_IN = 8;

    /**
     * Pushed off the line: hold where {@link #lineUp} would (the nearest point, at most halfway along) until back
     * within LINE_UP_IN / 2 of it and facing along the line (or TURN_TIMEOUT_MS).
     */
    public Command backOnLine(Leg... legs) {
        Path p = paths.get(legs);
        return Commands.conditional(() -> offLine(p) > LINE_UP_IN, step("pushed: back on the line", Commands.lazy(() -> {
            Pose at = p.get(Math.min(0.5, AutoPaths.closestT(p, follower.pose().toVector2D())));
            double h = p.get(0).heading();
            follower.hold(new Pose(at.x(), at.y(), h));
            return race(Commands.waitUntil(() -> follower.pose().distance(at) < LINE_UP_IN / 2
                            && Math.abs(angleError(follower.pose().heading(), h)) < Math.toRadians(ALIGN_DEG)),
                    Commands.waitMs(TURN_TIMEOUT_MS));
        })), Commands.instant(() -> {}));
    }

    /** How far (in.) the robot is from a path. */
    private double offLine(Path p) {
        return p.curve.get(AutoPaths.closestT(p, follower.pose().toVector2D())).distance(follower.pose().toVector2D());
    }

    /** Face the heading the legs start with, so a pickup doesn't begin mid-turn (travel legs end facing the HIVE). */
    public Command lineUp(Leg... legs) {
        Path p = paths.get(legs);
        // Hold on the pickup's line, at the point nearest the robot (but not past its first half): a travel leg can
        // hand over a few inches early, still moving. Already a bit along the line is fine (no backing up); off to
        // the side gets pulled onto it rather than coasting on (into the wall at the GARDEN).
        return turnTo("line up", () -> p.get(0).heading(),
                () -> p.get(Math.min(0.5, AutoPaths.closestT(p, follower.pose().toVector2D()))));
    }

    /**
     * Standing shot: if the robot is on the up CELL's half but the turret can't swing to it, turn the robot toward
     * the CELL first. Does nothing otherwise.
     */
    public Command faceHive() {
        return faceHive(follower::pose);
    }

    /** Same, holding the robot at {@code at} (field) while it turns, e.g. the end of the leg it just drove. */
    public Command faceHive(java.util.function.Supplier<Pose> at) {
        return Commands.conditional(() -> hive.onRaisedSide(follower.pose()) && !canShootHere(),
                turnTo("face HIVE", () -> hive.headingToCell(follower.pose()), at),
                Commands.instant(() -> {}));
    }

    private static double angleError(double a, double b) {
        double d = b - a;
        return Math.atan2(Math.sin(d), Math.cos(d));
    }

    /** Robot would coast to within this of a wall (center, in.) at over BRAKE_SPEED (in/s): stop before the next leg. */
    public static double BRAKE_NEAR_WALL_IN = 14, BRAKE_SPEED = 12;
    /** Longest that stop may take (ms). */
    public static double BRAKE_MS = 500;

    /**
     * A camera grab ends the moment the ball is in, at 35-45 in/s; heading at a wall the robot would coast on into
     * it while the next leg turns it around. Hold where it is until it has nearly stopped (only then).
     */
    public Command brakeNearWall() {
        return Commands.lazy(() -> {
            Pose p = follower.pose();
            com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
            double speed = v.magnitude(), stop = speed * speed / (2 * Router.ACCEL); // where it would coast to
            double x = p.x() + stop * Math.cos(v.theta()), y = p.y() + stop * Math.sin(v.theta());
            double gap = Math.min(Math.min(x, 144 - x), Math.min(y, 144 - y));
            if (speed < BRAKE_SPEED || gap >= BRAKE_NEAR_WALL_IN) return Commands.instant(() -> {});
            follower.hold(p);
            return step("brake", race(Commands.waitUntil(() -> follower.velocity().toVector2D().magnitude() < BRAKE_SPEED),
                    Commands.waitMs(BRAKE_MS)));
        });
    }

    /** Drive at the nearest POLLEN the front camera sees (does nothing if it sees none). */
    public Command grabVisiblePollen() {
        return step("pollen camera", Commands.instant(() -> {})); // no POLLEN camera
    }

    // ------------------------------------------------------------------ shooting

    /** Start tracking the raised CELL; the turret keeps tracking for the rest of auto. */
    public Command trackHive() {
        if (!shooting()) return Commands.instant(() -> {}); // TEST MODE / PATHS ONLY: the turret stays where it is
        return sequential(TurretCommands.track(robot.turret), Commands.instant(() -> turretTracks = true));
    }

    /**
     * While the robot is still turning (more than PRE_AIM_TURN_DEG from the heading its path wants here), point the
     * turret where the up CELL will be once it has turned, instead of chasing it (the robot turns faster than the
     * turret swings) or leaving it against its stop: a volley after a big turn (backing out of the far FLOWER) then
     * doesn't wait for the turret to swing across (0.5 s in the sim at 180 deg/s). Tracks normally otherwise.
     */
    public static boolean PRE_AIM_TURRET = true;
    public static double PRE_AIM_TURN_DEG = 20;
    private boolean turretTracks = false, preAiming = false;
    /** The heading a turn in place ({@link #turnTo}) is turning to, NaN if none. */
    private double turnGoal = Double.NaN;

    private void preAimTurret() {
        if (!PRE_AIM_TURRET || !turretTracks) return;
        Double want = null;
        if (follower.following()) turnGoal = Double.NaN; // a turn in place cut short: a leg has taken over
        Pose closest = follower.following() ? follower.closestPose() : null; // (null before a leg has a point)
        if (closest != null || !Double.isNaN(turnGoal)) {
            Pose now = follower.pose();
            double goal = closest != null ? closest.heading() : turnGoal;
            boolean turning = Math.abs(angleError(now.heading(), goal)) > Math.toRadians(PRE_AIM_TURN_DEG);
            Pose then = new Pose(now.x(), now.y(), goal);
            // (tracking mid-turn chases a CELL that swings past faster than the turret can: hold where it'll be)
            if (turning && hive.turretReaches(then)) want = hive.turretAngleFrom(then);
        }
        if (want != null) {
            robot.turret.holdAngle(want);
            preAiming = true;
        } else if (preAiming) {
            robot.turret.track();
            preAiming = false;
        }
    }

    /**
     * One volley at whatever CELL the turret is tracking: aim, spin up for the distance, feed everything. Times out
     * so it can't hang. Routines use {@link #shootHere} / {@link #shootDuring}, which check the HIVE side first.
     */
    public Command shoot() {
        return step("shoot", shootVolley());
    }

    private Command shootVolley() {
        if (PATHS_ONLY) return Commands.instant(() -> {}); // PATHS ONLY: no volley at all
        if (!SHOOTING) return Commands.waitMs(feedSec() * 1000); // TEST MODE: no flywheel, turret or feeding
        if (KEEP_FLYWHEEL_SPINNING) // already at speed (see plan): aim, check, feed
            return race(
                    sequential(TurretCommands.track(robot.turret),
                            Commands.waitUntil(() -> robot.turret.isOnTarget() && robot.flywheel.isReady()),
                            gatedFeed()),
                    Commands.waitMs(SHOOT_TIMEOUT_MS));
        return race(
                FlywheelCommands.shoot(robot.flywheel, robot.turret, IntakeCommands.feedAll(robot.intake)),
                Commands.waitMs(SHOOT_TIMEOUT_MS));
    }

    /**
     * Feed for feedSec() in all, but only while a shot can go in: the turret is on target, the
     * flywheel at speed, and the robot where it can reach the up CELL. A shove mid-volley pauses the feed instead of
     * sending POLLEN wide; it carries on when the aim is back (SHOOT_TIMEOUT_MS still caps the volley). Every time
     * the feed starts it starts the flywheel's shot boost too, as FlywheelCommands.boostedFeed does for TeleOp.
     */
    private Command gatedFeed() {
        double[] fed = {0};
        long[] last = {0};
        return new com.pedropathing.ivy.CommandBuilder()
                .setStart(() -> { fed[0] = 0; last[0] = System.nanoTime(); })
                .setExecute(() -> {
                    long now = System.nanoTime();
                    boolean ok = robot.turret.isOnTarget() && robot.flywheel.isReady() && canShootHere();
                    if (ok) {
                        if (robot.intake.mode() == Intake.Mode.FEED) fed[0] += (now - last[0]) / 1e9;
                        else {
                            robot.flywheel.startShotBoost();
                            robot.intake.feed();
                        }
                    } else if (robot.intake.mode() == Intake.Mode.FEED) {
                        robot.intake.stop();
                    }
                    last[0] = now;
                })
                .setDone(() -> fed[0] >= feedSec())
                .setEnd(end -> robot.intake.stop())
                .requiring(robot.intake);
    }

    /** True if a volley from where the robot is now can go into the raised CELL ({@link HiveSide}). */
    public boolean canShootHere() {
        return hive.canShootFrom(follower.pose());
    }

    /**
     * One volley into the raised CELL if it can be reached from here; otherwise keep the POLLEN, because shooting the
     * lowered CELL scores nothing and can stop the TIP. {@code balls} = how many auto expects on board (for the tip
     * count: 4 for a FLOWER, the GARDEN or the preload, 0 for loose balls).
     */
    public Command shootHere(int balls) {
        Command shoot = Commands.conditional(this::canShootHere,
                Commands.lazy(() -> {
                    HiveTracker.Cell target = hive.volleyStarts();
                    int n = onBoard() >= 0 ? onBoard() : planned(balls); // counted (intake current, camera) if we can, else the plan
                    return sequential(
                            Commands.instant(() -> volleyFedSec = 0),
                            step((PATHS_ONLY ? "PATHS ONLY: skip " : SHOOTING ? "shoot " : "SHOOTING OFF: skip ") + n + " into the "
                                    + (target == hive.nearCell() ? "near" : "far") + " CELL", shootVolley()),
                            Commands.instant(() -> volleyEnded(target, n)));
                }),
                step("hold: up CELL out of reach", sequential(
                        Commands.instant(() -> kept = onBoard() >= 0 ? onBoard() : planned(balls)),
                        KEEP_FLYWHEEL_SPINNING ? Commands.instant(() -> {}) : Commands.instant(robot.flywheel::idle))));
        // The intake current measured the robot empty (a pickup missed): don't spend a volley on nothing.
        return Commands.conditional(this::knownEmpty, step("skip volley: intake current says empty", Commands.instant(() -> {})), shoot);
    }

    /**
     * After a volley of {@code n}: if it fed for long enough, the robot is empty (as planned). If it timed out
     * first, only the share it fed can have gone in: the rest stays on board ({@link #kept}), and the counts aren't
     * reset (balls only leave in a volley that fires). TEST MODE / PATHS ONLY carry on as if it had fired.
     */
    private void volleyEnded(HiveTracker.Cell target, int n) {
        double full = feedSec();
        double share = !shooting() || full <= 0 ? 1 : Math.min(1, volleyFedSec / full);
        if (share >= VOLLEY_DONE_SHARE) {
            hive.scored(target, n);
            ballCounter.shot();
            cameraIns.clear();
            if (INTAKE_ON_AFTER_VOLLEY && currentCounts()) robot.intake.intake();
            fromPickups = 0;
            collectedAtShot = pollenMap.collected();
            kept = -1;
            return;
        }
        int out = (int) Math.floor(n * share);
        hive.scored(target, out);
        kept = n - out;
        AutoCommands.setStep(String.format(java.util.Locale.US, "volley didn't fire (fed %.2f s): keeping %d", volleyFedSec, kept));
    }

    /** The planned POLLEN on board for a volley planned with {@code balls}: what a volley that didn't fire kept. */
    private int planned(int balls) {
        return kept >= 0 ? kept : balls;
    }

    /**
     * True if the robot still holds POLLEN a volley didn't fire (or held) and pickup {@code p} could take it past 4
     * (G407): nothing counts them, the count says it's full, or what it holds plus what {@code p} brings is more than
     * 4 (holding 1, the GARDEN's 4 would offer the intake a 5th faster than the guard in {@link #update} can stop it).
     */
    private boolean mustSkipPickup(Pickup p) {
        if (kept <= 0) return false;
        int n = onBoard();
        return n < 0 || n >= MAX_HELD || n + Math.min(MAX_HELD, p.load) > MAX_HELD;
    }

    /**
     * Score what's on board while driving a travel leg, into the raised CELL, never from the wrong half of the
     * field and only once the turret can reach it ({@link Heading#aim} keeps the CELL in reach until the volley):
     * <ul>
     *   <li>stopped (SHOOT_WHILE_DRIVING off): shoot before the leg if we're on the CELL's half (turning to face it
     *       if needed), else after it, then turn back to where the leg ends;</li>
     *   <li>on the move: fire as soon as the CELL can be reached and the robot will stay on its half long enough for
     *       the whole volley ({@link #secondsLeftOnSide}). If the leg starts on the CELL's half but leaves it too
     *       soon for that, it drives that first part slower, just slow enough to finish the volley before it
     *       crosses ({@link AutoPaths#capUntil}); if even that won't work, it shoots standing first, then drives.</li>
     * </ul>
     * The path is picked when the leg starts ({@link AutoPaths#travel}): from where the robot really is if it's off
     * the planned leg. If the robot never gets a chance to shoot, it keeps the POLLEN.
     */
    public Command shootDuring(int balls, Leg leg) {
        // Leaving a FLOWER: back straight out of its zone first (square to it, dropdown up at the edge), so the
        // volley's timing and aim start from where the robot can turn.
        return sequential(leaveFlower(), shootDuringFromHere(balls, leg));
    }

    private Command shootDuringFromHere(int balls, Leg leg) {
        Path[] active = {null};
        double[] cap = {0};
        Command pick = Commands.instant(() -> { active[0] = paths.travel(leg); cap[0] = 0; });
        Command go = step(leg.name(), AutoCommands.followLeg(follower, () -> active[0], () -> {
            Path p = paths.travel(leg);
            if (!Aim.aiming) Aim.startLeg(follower.pose().heading()); // turn along the new path from here
            return p;
        }, p -> active[0] = p, AutoPaths.REROUTE_IN + 4));
        // No volley on the leg itself: turn smoothly to where the next pickup starts while driving (Heading.aim).
        Command plainLeg = sequential(Commands.instant(() -> Aim.startLeg(follower.pose().heading())), go);
        Command first = sequential(Commands.waitMs(INTAKE_SETTLE_MS), faceHive(), shootHere(balls), plainLeg);
        // The intake current says the robot is empty (a pickup found nothing): no aiming, no volley, just drive.
        Command empty = sequential(step("empty: no volley", Commands.instant(() -> {})), plainLeg);
        if (!SHOOT_WHILE_DRIVING) {
            return sequential(pick, Commands.conditional(this::knownEmpty, empty, Commands.conditional(() -> hive.onRaisedSide(follower.pose()), first,
                    // A leg is done at its parametric end, a few inches short while it slows down: turn while
                    // holding the leg's end, not where the robot is, or it never gets there (PARK).
                    sequential(plainLeg, Commands.waitMs(INTAKE_SETTLE_MS), faceHive(() -> legEndOrHere(active[0])), shootHere(balls),
                            turnTo("turn back", () -> active[0].get(1).heading(), () -> legEndOrHere(active[0]))))));
        }
        boolean[] arrived = {false};
        Command onTheMove = sequential(
                Commands.instant(() -> { arrived[0] = false; Aim.startAiming(); }),
                parallel(
                        sequential(go, Commands.instant(() -> arrived[0] = true)),
                        sequential(
                                Commands.waitMs(INTAKE_SETTLE_MS),
                                Commands.waitUntil(() -> arrived[0]
                                        || (canShootHere() && secondsLeftOnSide(active[0], cap[0], false) >= volleySeconds())),
                                // got there without a chance (pushed, say): if it's on the CELL's half, turn and shoot
                                Commands.conditional(() -> arrived[0] && !canShootHere(), faceHive(), Commands.instant(() -> {})),
                                shootHere(balls),
                                Commands.instant(() -> Aim.release(follower.pose(), active[0])))));
        // Leaves the CELL's half too soon to shoot at full speed: slow down until it crosses, if that's enough.
        boolean[] capOk = {false};
        Command slowThenMove = sequential(Commands.instant(() -> {
            double[] cross = crossing(active[0], true);
            cap[0] = Math.min(SIDE_VMAX, cross[1] / (volleySeconds() + MOVING_VOLLEY_MARGIN_SEC));
            Path capped = paths.capUntil(active[0], cross[0], cap[0], leg.heading);
            capOk[0] = capped != active[0];
            if (!capOk[0]) cap[0] = 0;
            active[0] = capped;
        }), Commands.conditional(() -> capOk[0], onTheMove, first)); // couldn't slow it: shoot standing first
        return sequential(pick, Commands.conditional(this::knownEmpty, empty, Commands.conditional(
                () -> !hive.onRaisedSide(follower.pose()) || secondsLeftOnSide(active[0], 0, true) >= volleySeconds(),
                onTheMove,
                Commands.conditional(() -> crossing(active[0], true)[1] / (volleySeconds() + MOVING_VOLLEY_MARGIN_SEC) >= MIN_VOLLEY_SPEED,
                        slowThenMove, first))));
    }

    /**
     * A stop-to-shoot after a leg turns while holding the leg's end if the robot is within this of it (in.): a leg is
     * done a few inches short while it slows down, and holding where it is would leave it short of PARK. Further
     * away, it was pinned short (the stall guard ended the leg): hold where it is, not push back into what stopped it.
     */
    public static double LEG_END_HOLD_IN = 6;

    private Pose legEndOrHere(Path leg) {
        Pose end = leg.get(1), now = follower.pose();
        return now.distance(end) <= LEG_END_HOLD_IN ? end : now;
    }

    /** Slowest a leg may be capped to so a volley finishes before the robot crosses (in/s); else it shoots standing. */
    public static double MIN_VOLLEY_SPEED = 15;

    /** Extra time a moving volley must have on the CELL's half beyond settle + feed (seconds). */
    public static double MOVING_VOLLEY_MARGIN_SEC = 0.35;
    /** Rough drive model for {@link #secondsLeftOnSide}: speeding up at ACCEL to VMAX (in/s), on the fast side. */
    public static double SIDE_VMAX = 70, SIDE_ACCEL = 110;

    /**
     * Seconds the flywheel takes from rest to ready (Flywheel.isReady) at a mid-field shot's speed. Only the preload
     * volley starts from rest (it can't spin before START); later ones find it spinning (KEEP_FLYWHEEL_SPINNING).
     * KilowattSim test (2026-12-08): ~1.1 s, and without counting it the preload volley in the far-FLOWER routines
     * started after the robot had crossed the middle. MEASURE: time from START to "Shooter ready" in telemetry.
     */
    public static double SPIN_UP_SEC = 1.1;

    private double volleySeconds() {
        return INTAKE_SETTLE_MS / 1000 + feedSec()
                + MOVING_VOLLEY_MARGIN_SEC + spinUpSeconds();
    }

    /** Time still needed to get the flywheel up to speed from where it is now (0 once it's close). */
    private double spinUpSeconds() {
        if (!shooting()) return 0;
        double target = Math.max(robot.flywheel.targetRpm(), Flywheel.rpmForDistance(60));
        double want = Math.max(0, Math.min(1, 1 - robot.flywheel.rpm() / target));
        return want < 0.05 ? 0 : SPIN_UP_SEC * want;
    }

    /**
     * Seconds until the robot, driving {@code path} from where it is now, leaves the half of the field the up CELL
     * faces (or goes under the HIVE frame), or with {@code flowerToo} reaches the FLOWER deadline in
     * {@link #crossing}; infinite if neither. Assumes it speeds up flat out, so it errs short.
     */
    private double secondsLeftOnSide(Path path, double cap, boolean flowerToo) {
        double[] cross = crossing(path, flowerToo);
        if (Double.isInfinite(cross[1])) return Double.POSITIVE_INFINITY;
        double d = cross[1], vmax = cap > 0 ? cap : SIDE_VMAX;
        double v0 = Math.min(vmax, follower.velocity().toVector2D().magnitude());
        double d1 = (vmax * vmax - v0 * v0) / (2 * SIDE_ACCEL);
        if (d <= d1) return (-v0 + Math.sqrt(v0 * v0 + 2 * SIDE_ACCEL * d)) / SIDE_ACCEL;
        return (vmax - v0) / SIDE_ACCEL + (d - d1) / vmax;
    }

    /**
     * On a leg that ends at a FLOWER's line-up point (the end within VOLLEY_FLOWER_END_IN of the FLOWER, center to
     * footprint), a moving volley planned when the leg starts must be over VOLLEY_FLOWER_ROOM_IN before the leg's
     * end: if it can't be at full speed, the leg is slowed (or the robot shoots standing first), as for leaving the
     * up CELL's half. The robot holds its aim heading until the volley ends and only then turns to the line-up
     * heading; that turn has to happen on the move, not beside the FLOWER. With the 1.0 s feed the preload volley on
     * the way to the alliance FLOWER ran past the line-up point, and the robot turned 111 deg in place 13.6 in. from
     * the FLOWER (inside RobotShape.FLOWER_HOLD_IN). A leg that starts on the wrong half (the volley waits for the
     * crossing) isn't held to it: there it would only turn a late volley into a standing one at the line-up point.
     */
    public static double VOLLEY_FLOWER_END_IN = RobotShape.FLOWER_HOLD_IN + 8, VOLLEY_FLOWER_ROOM_IN = 12;

    /**
     * Where, driving {@code path} from the robot's spot, a moving volley must be over: where it first leaves the up
     * CELL's half, or with {@code flowerToo} VOLLEY_FLOWER_ROOM_IN before the end of a leg to a FLOWER's line-up
     * point. {curve parameter, inches from here}; {1, infinity} if neither.
     */
    private double[] crossing(Path path, boolean flowerToo) {
        if (path == null) return new double[] {1, Double.POSITIVE_INFINITY};
        double t0 = AutoPaths.closestT(path, follower.pose().toVector2D());
        int n = 60;
        double[] ts = new double[n + 1], ds = new double[n + 1];
        com.pedropathing.math.Vector2D[] qs = new com.pedropathing.math.Vector2D[n + 1];
        ts[0] = t0;
        qs[0] = path.curve.get(t0);
        for (int i = 1; i <= n; i++) {
            ts[i] = t0 + (1 - t0) * i / (double) n;
            qs[i] = path.curve.get(ts[i]);
            ds[i] = ds[i - 1] + qs[i].distance(qs[i - 1]);
        }
        boolean toFlower = flowerToo && RobotShape.flowerGap(qs[n].x(), qs[n].y()) < VOLLEY_FLOWER_END_IN;
        for (int i = 1; i <= n; i++) {
            if (!hive.onRaisedSide(new Pose(qs[i].x(), qs[i].y(), 0))
                    || (toFlower && ds[n] - ds[i] < VOLLEY_FLOWER_ROOM_IN))
                return new double[] {ts[i], ds[i]};
        }
        return new double[] {1, Double.POSITIVE_INFINITY};
    }

    // ------------------------------------------------------------------ whole routines

    /**
     * Builds a whole auto from pickups in order, with one rule: the preload is shot while driving to the first
     * pickup, each load while driving to the next one, and the last load while driving to PARK. Every volley goes
     * into the raised CELL from the side it faces ({@link #shootDuring}); tools/autosim only keeps orders where that
     * works out.
     * lastNeeds / parkNeeds are {moving shots, stop-then-shoot[, stop-then-shoot when empty]} seconds for the time checks: the last pickup is
     * skipped (the robot then parks from the pickup before it), and the robot shoots instead of parking, when AUTO
     * is too short (null = no check). restAfter = {moving, stop-then-shoot} seconds the plan still needs once each
     * pickup is done: extras (camera, retries) after pickup i only use AUTO time beyond that (null = no extras).
     */
    public Command plan(double[] lastNeeds, double[] parkNeeds, double[][] restAfter, Pickup... order) {
        this.restAfter = restAfter == null ? null : SHOOT_WHILE_DRIVING ? restAfter[0] : restAfter[1];
        List<Command> steps = new ArrayList<>();
        steps.add(trackHive());
        steps.add(measurePreloadCurrent());
        Pose at = FieldPoses.START;
        int onBoard = HiveSide.PRELOAD;
        for (int i = 0; i < order.length; i++) {
            Pickup p = order[i];
            int index = i;
            Command pickup = sequential(Commands.instant(() -> { kept = -1; pickupIndex = index; }),
                    pickupStarts(p), p.take(this), cameraCleanup(p, i), retryIfShort(p, i)); // camera grabs floor balls; retry what it can't see
            Command piece = sequential(shootDuring(onBoard, travel(at, p.entry)), Commands.conditional(() -> mustSkipPickup(p),
                    step("skip " + p.label + ": still holding POLLEN a volley didn't shoot", Commands.instant(() -> {})), pickup));
            if (i == order.length - 1 && order.length > 1 && lastNeeds != null) {
                steps.add(Commands.conditional(() -> PATHS_ONLY || clock.secondsLeft() >= lastNeeds(lastNeeds),
                        sequential(piece, toPark(p.exit, p.load, parkNeeds)),
                        toPark(at, onBoard, parkNeeds)));
                return wrap(steps);
            }
            steps.add(piece);
            at = p.exit;
            onBoard = p.load;
        }
        steps.add(toPark(at, onBoard, parkNeeds));
        return wrap(steps);
    }

    /** See {@link #MEASURE_PRELOAD_CURRENT}. */
    private Command measurePreloadCurrent() {
        return Commands.instant(() -> {
            if (!MEASURE_PRELOAD_CURRENT || !currentCounts()) return;
            ballCounter.measureFull(HiveSide.PRELOAD);
            preloadMeasuredFrom = follower.pose();
            robot.intake.intake();
        });
    }

    /** The routine's steps, with the flywheel kept at speed the whole time (KEEP_FLYWHEEL_SPINNING), then finish. */
    private Command wrap(List<Command> steps) {
        Command main = sequential(steps.toArray(new Command[0]));
        if (KEEP_FLYWHEEL_SPINNING && shooting()) main = Groups.deadline(main, FlywheelCommands.spinForTarget(robot.flywheel, robot.turret));
        return sequential(main, finish());
    }

    /**
     * Shoot what's on board while driving to PARK; if AUTO is nearly over, shoot from here instead, if the robot is on
     * the raised CELL's half with something to shoot. If it isn't, there's no volley to save time for: head for PARK
     * anyway (it may still get there, and it shoots on the way if it can).
     */
    private Command toPark(Pose from, int balls, double[] parkNeeds) {
        Command go = shootDuring(balls, travel(from, FieldPoses.PARK));
        if (parkNeeds == null) return go;
        Command shootHereInstead = Commands.conditional(() -> !knownEmpty() && hive.onRaisedSide(follower.pose()),
                sequential(faceHive(), shootHere(balls)), step("no volley from here: park anyway", go));
        return ifTimeLeft(needs(parkNeeds), go, shootHereInstead);
    }

    /**
     * The last pickup's time check: {moving, stopped[, stopped and empty]}. Stop-then-shoot shoots what's on board
     * standing before the leg; if the intake current says there's nothing (the middle was empty), that volley
     * doesn't happen, so the check needs less.
     */
    private double lastNeeds(double[] n) {
        if (SHOOT_WHILE_DRIVING) return n[0];
        return n.length > 2 && knownEmpty() ? n[2] : n[1];
    }

    /** Seconds for a time check in the current shooting mode. */
    public double needs(double moving, double stopped) {
        return SHOOT_WHILE_DRIVING ? moving : stopped;
    }

    public double needs(double[] movingStopped) {
        return needs(movingStopped[0], movingStopped[1]);
    }

    private static Leg travel(Pose from, Pose to) {
        Leg leg = Leg.between(from, to);
        if (leg == null) throw new IllegalStateException("No leg in Leg.java from " + from + " to " + to);
        return leg;
    }

    // ------------------------------------------------------------------ flow

    public Command pause(double ms) {
        return step("pause", Commands.waitMs(ms));
    }

    /** Run {@code then} only if at least {@code seconds} of AUTO remain when this step is reached. */
    public Command ifTimeLeft(double seconds, Command then) {
        // Not Command.NOOP: in Ivy 1.1.1 it never finishes, which would freeze the routine.
        return ifTimeLeft(seconds, then, Commands.instant(() -> {}));
    }

    public Command ifTimeLeft(double seconds, Command then, Command otherwise) {
        // PATHS ONLY drives every path, however long its pauses take
        return Commands.conditional(() -> PATHS_ONLY || clock.secondsLeft() >= seconds, then, otherwise);
    }

    /** Leave everything safe for the AUTO -> TELEOP transition. */
    public Command finish() {
        return step("done", sequential(
                IntakeCommands.stop(robot.intake),
                Commands.instant(robot.dropdown::stow).requiring(robot.dropdown),
                FlywheelCommands.stop(robot.flywheel)));
    }

    private static String label(Leg... legs) {
        StringBuilder sb = new StringBuilder();
        for (Leg l : legs) sb.append(sb.length() == 0 ? "" : " + ").append(l.name());
        return sb.toString();
    }
}
