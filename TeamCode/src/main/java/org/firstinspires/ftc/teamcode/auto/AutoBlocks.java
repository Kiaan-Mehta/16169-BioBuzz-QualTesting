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
import org.firstinspires.ftc.teamcode.pedro.VoltageDrive;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelCommands;
import com.pedropathing.ivy.groups.Groups;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenMap;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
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
    public static double FLOWER_END_IN = 5, FLOWER_END_SPEED = 10; // 5 in/s until 2026-12-14: stopped short
    /**
     * Only lower or raise the dropdown with its swing (RobotShape.DROPDOWN_SWING_REACH ahead) at least this far (in.)
     * from the wall in front: a FLOWER hangs there. Raised automatically once the robot has backed out that far.
     */
    public static double DROPDOWN_WALL_CLEAR = 5;
    /**
     * On the way to a FLOWER, lower the dropdown once the robot is this close (in.) to the line-up and the swing has
     * room, so it is already down when the robot gets there. Lowered only at the line-up, it came down after the robot
     * had rolled up to the FLOWER (video, 2026-12-13) and landed on the FLOWER's post instead of under its POLLEN.
     * 0 = only at the line-up, as before.
     */
    public static double DROPDOWN_EARLY_IN = 30;
    /**
     * Leaving a FLOWER, the dropdown goes back up only once its swing is this far (in.) from the wall and the FLOWER
     * (more than DROPDOWN_WALL_CLEAR, which lowering uses) and at least DROPDOWN_STOW_DELAY_MS after the pickup ended:
     * raised as soon as it had 5 in. of room, it came up too close to the FLOWER (2026-12-14). EST.
     */
    public static double DROPDOWN_STOW_CLEAR = 10;
    public static long DROPDOWN_STOW_DELAY_MS = 400;
    /**
     * On: when the last load is for the near CELL and the routine has the time (its time checks include it), drive
     * to FieldPoses.TUNED_SHOT, in front of our HIVE on the start's line, a shot-table row from the CELL, and shoot
     * from there, instead of from wherever the last pickup left the robot (the GARDEN's corner: 43 deg to the side,
     * 72 in. away). Off: as before.
     */
    public static boolean TUNED_LAST_SHOT = true;
    /** Let the last POLLEN reach the transfer before feeding starts. */
    public static double INTAKE_SETTLE_MS = 200;
    /**
     * How long auto runs both intake motors for a volley: TeleOp's {@link IntakeConstants#FEED_ALL_SEC}, so auto
     * feeds the same burst the shot table and the shot boost were tuned with (auto had its own 0.3 s until
     * 2026-12-12, short of the 4 balls' ~0.23 s plus margin). Read live, so a change applies to both.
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


    // ---- POLLEN on board: by the plan (every pickup gives its load, a volley shoots what it holds), or the POLLEN
    //      camera when that is on. The intake-current count (IntakeBallCounter) was removed on 2026-12-16 (the team).
    /**
     * Waiting for more POLLEN (the hold at a FLOWER) gives up while this much spare time is still left: the
     * time checks after it (the last pickup, PARK) want at least the same seconds, so giving up at exactly 0 spare
     * fails them by a loop and the robot shoots instead of parking.
     */
    public static double RETRY_GIVE_UP_MS = 250;

    /** The pickup the plan is at (its index in the order), for the spare-time checks inside a pickup. -1 = none. */
    private int pickupIndex = -1;
    /** Pickups taken (or set off to) this run: a refill never goes back to one (a FLOWER taken again gives nothing). */
    private final java.util.EnumSet<Pickup> taken = java.util.EnumSet.noneOf(Pickup.class);
    /** Refill trips after a TIP that didn't happen (telemetry). */
    private int refills = 0;
    /** A pickup planned to bring POLLEN (or the preload) has happened and no volley has fired since. */
    private boolean unshotLoad = true;
    /** The routine's PARK time check {moving, stopped}, for the refill time checks; null = none. */
    private double[] parkNeedsPlan = null;

    /** True when the rest of the plan needs the time from here on (see {@link #spareMs}): stop waiting for POLLEN. */
    private boolean outOfSpare() {
        return restAfter != null && pickupIndex >= 0 && pickupIndex < restAfter.length && spareMs(pickupIndex) < RETRY_GIVE_UP_MS;
    }
    private final PollenMap pollenMap = new PollenMap();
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
     * Init menu "HIVE tip check". After a volley that should TIP our HIVE (HiveSide counts 8), the turret camera checks
     * that it did (HiveTracker.expectTip). If it didn't (misses), the robot doesn't carry its next load to a CELL that
     * is still down: it shoots the same CELL again, refilling from the nearest pickup it hasn't used on that CELL's
     * half (start side: alliance FLOWER or GARDEN; far side: far FLOWER; else the middle), and keeps doing that while
     * AUTO time allows; once the HIVE tips it carries on with the plan's pickups it hasn't taken, then PARK.
     * Off (the default) = trust the count, as before. Only when shooting (not TEST MODE or PATHS ONLY).
     */
    public static boolean CHECK_TIPS = false;
    /**
     * Off (2026-12-17): in auto the turret camera decides nothing. Which CELL is up follows the plan's count alone
     * (HiveSide: a volley that should TIP the HIVE switches the CELL), as the aim and the pose already follow odometry
     * alone (TurretConstants.CAMERA_CORRECTION). With it on, the camera seeing the old CELL still up (a missed TIP,
     * or a misread) made HogRider skip the far FLOWER's volley, then drive SCORING_FLOWER_TO_TUNED_SHOT down the middle
     * under the HIVE to shoot it again and back (sim: whenever the answer came 3-8 s after the preload, i.e. once the
     * robot had turned from the alliance FLOWER to face the HIVE; 8 s late it also cut the far volley off mid-feed and
     * missed PARK). On: the camera sets the raised CELL as before, and CHECK_TIPS can work.
     */
    public static boolean CAMERA_SETS_RAISED = false;
    /**
     * Refill time checks (seconds): taking each pickup from where it starts (sim: a FLOWER 1.5-2 s when the intake
     * current reads 4, up to ~3 s holding the whole FLOWER_HOLD_SEC; the GARDEN 0.6-1.4 s; the middle ~2 s; rounded
     * up), and what a refill keeps in hand on top of the drive estimate (Router's rough model), the volley on the way
     * and PARK (the routine's PARK check).
     */
    public static double TAKE_FLOWER_SEC = 3.6, TAKE_GARDEN_SEC = 2.0, TAKE_MIDDLE_SEC = 2.8, REFILL_MARGIN_SEC = 1.0;
    /**
     * A standing volley (stop-then-shoot: face the HIVE, settle) besides the feed itself (feedSec()), for the refill
     * time checks. Was 1.2 s in all with the 0.3 s feed.
     */
    public static double STANDING_VOLLEY_SEC = 0.9;
    /** Refill time checks: Router's drive estimate times this, plus this (s). */
    public static double DRIVE_ESTIMATE_SCALE = 1.5, DRIVE_ESTIMATE_ADD_SEC = 0.5;
    /** Leaving PARK to shoot a CELL that didn't tip needs this much more time in hand (s): PARK is 5 points for sure. */
    public static double PARK_LEAVE_MARGIN_SEC = 2.0;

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
    static boolean shooting() {
        return SHOOTING && !PATHS_ONLY;
    }

    /**
     * Modular autos (2026-12-17, the team: "keep intake on as you move"): the intake runs from the first step to the
     * end, so it is on on every drive. It used to stop after each volley (on until the next pickup turned it on) and
     * 1 s after leaving a full FLOWER (fullByPlan, a guard against sweeping up a 5th POLLEN, G407), and PARK_IN_TIME
     * stopped it too. A volley still feeds (FEED) and then goes back to intaking; the G409 guard still stops it under
     * our HIVE just after a volley; the end of the auto still stops it. Not in PATHS ONLY. Off: as before.
     */
    public static boolean KEEP_INTAKE_ON = true;

    /** KEEP_INTAKE_ON applies: a modular auto, not PATHS ONLY. */
    private boolean keepIntakeOn() {
        return modular && KEEP_INTAKE_ON && !PATHS_ONLY;
    }

    /** Intake on, unless PATHS ONLY. */
    private Command intakeOn() {
        return PATHS_ONLY ? Commands.instant(() -> {}) : IntakeCommands.intake(robot.intake);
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
        Heading.robotHeading = Double.NaN;
        Heading.robotX = Double.NaN;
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
        boolean underFrame = underOurFrame(in);
        return sequential(intakeOn(), lineUp(legs), backOnLine(legs),
                // G409: under our HIVE with the intake on, not until what a TIP drops has landed
                Commands.conditional(() -> underFrame && elapsedMs(lastVolleyNanos) < G409_CLEAR_SEC * 1000,
                        step("wait: what the TIP drops lands first (G409)",
                                Commands.waitUntil(() -> elapsedMs(lastVolleyNanos) >= G409_CLEAR_SEC * 1000)),
                        Commands.instant(() -> {})),
                ifLinedUp(legs, step(label(legs), AutoCommands.follow(follower, () -> drive, false))));
    }

    /**
     * A floor pickup that goes under our HIVE frame (the middle) starts at least this long (s) after the last volley
     * (G409: a TIPPED HIVE's POLLEN may not be caught before it lands). With the far FLOWER 1.7 in. nearer the middle
     * (2026-12-15) a volley on the way there left 0.8 s (sim, shooting on the move).
     */
    public static double G409_CLEAR_SEC = 1.0;
    /**
     * KEEP_INTAKE_ON: the G409 guard keeps the intake off under our half of the HIVE frame this long after a volley (s).
     * With the intake kept on, SF_ONLY passed under the frame's edge with it on 1.0 s after its TIP (sim, 12.2 V battery),
     * while the TIP's POLLEN may still be falling; before, the intake was off on that leg. HogRider never passes there.
     */
    public static double G409_KEEP_ON_SEC = 3.0;
    /** When the last volley ended (System.nanoTime; 0 = none yet). */
    private long lastVolleyNanos = 0;
    /** The intake was stopped by {@link #g409} and goes back on once that is over. */
    private boolean g409Paused = false;

    /**
     * G409 on any leg: within G409_CLEAR_SEC of a volley, the intake is stopped while the robot (with the dropdown's
     * reach) is under our half of the HIVE frame, and goes back on after. (The intake ran after every volley for the
     * current count until 2026-12-16, and a leg from the tuned spot to the middle passed under the HIVE 0.7 s after
     * the preload's TIP, sim 2026-12-15; kept as a guard for any leg with the intake on.)
     */
    private void g409() {
        // (KEEP_INTAKE_ON: longer, G409_KEEP_ON_SEC; before it the intake was off on those legs anyway)
        double clear = keepIntakeOn() ? Math.max(G409_CLEAR_SEC, G409_KEEP_ON_SEC) : G409_CLEAR_SEC;
        boolean near = lastVolleyNanos != 0 && elapsedMs(lastVolleyNanos) < clear * 1000;
        Pose r = paths.alliance.fromRed(follower.pose());
        boolean under = r.x() > 72 - HiveSide.FRAME_HALF_X - RobotShape.DROPDOWN_DOWN_REACH && r.x() < 72
                && Math.abs(r.y() - 72) < HiveSide.FRAME_HALF_Y + RobotShape.DROPDOWN_DOWN_REACH;
        if (near && under) {
            if (robot.intake.mode() == Intake.Mode.INTAKE) { robot.intake.stop(); g409Paused = true; }
        } else if (g409Paused) {
            g409Paused = false;
            if (robot.intake.mode() == Intake.Mode.STOP) robot.intake.intake();
        }
    }

    /** True if {@code path} (with the lowered dropdown's reach) passes under our half of the HIVE frame. */
    private boolean underOurFrame(Path path) {
        for (int k = 0; k <= 40; k++) {
            com.pedropathing.math.Vector2D v = path.curve.get(k / 40.0);
            Pose r = paths.alliance.fromRed(new Pose(v.x(), v.y(), 0)); // red side
            if (r.x() > 72 - HiveSide.FRAME_HALF_X - RobotShape.DROPDOWN_DOWN_REACH && r.x() < 72
                    && Math.abs(r.y() - 72) < HiveSide.FRAME_HALF_Y + RobotShape.DROPDOWN_DOWN_REACH) return true;
        }
        return false;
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
        g409();
        Heading.robotHeading = follower.pose().heading();
        Heading.robotX = follower.pose().x();
        if (stowWhenClear && elapsedMs(stowAskedNanos) >= DROPDOWN_STOW_DELAY_MS && dropdownCanSwing(DROPDOWN_STOW_CLEAR)) {
            robot.dropdown.stow();
            stowWhenClear = false;
        }
        if (dropEarlyAt != null && !stowWhenClear && !robot.dropdown.isDeployed()
                && follower.pose().distance(dropEarlyAt) <= DROPDOWN_EARLY_IN && dropdownCanSwing()
                && !dropWouldBeUndone()) {
            robot.dropdown.deploy();
            dropEarlyAt = null;
        }
        if (Aim.waitDropdown && exitShotPath != null && robot.dropdown.isStowed() && !RobotShape.inFlowerZone(follower.pose()))
            Aim.releaseAt(completionOn(exitShotPath), follower.pose().heading());
        preAimTurret();
        if (USE_POLLEN_CAMERA)
            pollenMap.update(follower.pose(), java.util.Collections.<double[]>emptyList(), robot.intake.mode() == Intake.Mode.INTAKE);
        if (keepIntakeSince != 0) { // FLOWER_INTAKE_AFTER_SEC
            if (robot.intake.mode() != Intake.Mode.INTAKE) keepIntakeSince = 0; // a volley took the intake
            else if (elapsedMs(keepIntakeSince) >= FLOWER_INTAKE_AFTER_SEC * 1000
                    && !RobotShape.inFlowerZone(follower.pose()) && robot.dropdown.isStowed()) {
                if (onBoard() < 0) robot.intake.stop();
                keepIntakeSince = 0;
            }
        }
        // G407 guard: never keep intaking with 4 on board (needs a count: the POLLEN camera; else fullByPlan)
        if (onBoard() < MAX_HELD) {
            fullSinceNanos = 0;
        } else {
            if (fullSinceNanos == 0) fullSinceNanos = System.nanoTime();
            if (elapsedMs(fullSinceNanos) >= FULL_STOP_MS && robot.intake.mode() == Intake.Mode.INTAKE) robot.intake.stop();
        }
    }

    /**
     * POLLEN on board, -1 if unknown: the POLLEN camera's count ({@link #cameraCount}, which can miss a ball it never
     * saw) when that is on, else unknown (the auto goes by the plan).
     */
    public int onBoard() {
        return USE_POLLEN_CAMERA ? cameraCount() : -1;
    }

    /**
     * The camera's count: since the last volley, every ball it saw go into the intake, plus what pickups gave that
     * it can't see go in (FLOWER POLLEN sits off the floor). -1 with the camera off.
     */
    public int cameraCount() {
        return USE_POLLEN_CAMERA ? fromPickups + pollenMap.collected() - collectedAtShot : -1;
    }

    /** For telemetry. */
    public String countText() {
        return USE_POLLEN_CAMERA ? onBoard() + " (camera)" : "by the plan";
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
            if (keepIntakeOn()) return; // (KEEP_INTAKE_ON: it stays on)
            if (onBoard() >= 0 || p.load < MAX_HELD || robot.intake.mode() != Intake.Mode.INTAKE) return;
            if (p == Pickup.AF || p == Pickup.SF) { // not yet: see FLOWER_INTAKE_AFTER_SEC
                keepIntakeSince = System.nanoTime();
                return;
            }
            robot.intake.stop();
        });
    }

    /**
     * After a FLOWER pickup with nothing counting the POLLEN, the intake used to stop the moment the hold ended, with
     * the POLLEN the dropdown had pulled out still at the intake's mouth: they were left on the floor (video,
     * 2026-12-14). Now it runs on, backing out included, until at least this long after the hold, the robot out of
     * the FLOWER's zone and the dropdown back up; then it stops (the G407 fallback above). A volley takes it over
     * meanwhile as usual.
     */
    public static double FLOWER_INTAKE_AFTER_SEC = 1.0;
    private long keepIntakeSince = 0;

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
        // Look, even if the camera's own count says 4: a ball knocked off where the camera couldn't see it only shows
        // up now.
        return sequential(
                Commands.conditional(() -> spareMs(i) >= CAMERA_RETURN_MS + 500,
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
        Path in = paths.slowEnd(toStop(paths.get(legs), legs[0].heading), FLOWER_INTAKE_SPEED, FLOWER_END_IN, FLOWER_END_SPEED, legs[0].heading);
        // The same legs, dropdown up, no intake, no hold. It still waits at the line-up as long as a match would for
        // the dropdown to go down (at most TURN_TIMEOUT_MS for the swing to have room: nothing to hang on): without
        // that the creep started while the robot was still sliding sideways off the leg before, and its corner
        // passed 0.1 in. from the FLOWER.
        if (PATHS_ONLY) return sequential(
                parallel(lineUp(legs), sequential(
                        race(Commands.waitUntil(this::dropdownCanSwing), Commands.waitMs(TURN_TIMEOUT_MS)),
                        Commands.waitMs(IntakeConstants.DROPDOWN_MOVE_SEC * 1000))),
                backOnLine(legs), ifLinedUp(legs, step(label(legs), AutoCommands.follow(follower, () -> in, false))));
        Pose grab = in.get(1); // (the grab point and the line's heading: driveAlong keeps the robot on it)
        return sequential(
                IntakeCommands.intake(robot.intake),
                Commands.instant(() -> { stowWhenClear = false; dropEarlyAt = null; flowerLine = new Pose(grab.x(), grab.y(), in.get(0).heading()); }),
                // Arriving lined up with the dropdown already down (lowered on the way in): straight in, no stop at the
                // line-up (FLOWER_STRAIGHT_IN; on the robot the stop, then the creep, looked like going in twice and
                // it stopped short, 2026-12-14). Else line up first, as before.
                Commands.conditional(() -> straightIn(legs),
                        Commands.instant(() -> AutoCommands.setStep("in straight: " + entryState(legs))),
                parallel(Commands.instant(() -> AutoCommands.setStep("line up first: " + entryState(legs))), lineUp(legs), sequential( // dropdown goes down while it lines up (already down: lowered early)
                        // (at most until the line-up is given up on: pinned, it may never have room)
                        race(Commands.waitUntil(() -> robot.dropdown.isDeployed() || dropdownCanSwing() && facingLine(legs)),
                                Commands.waitMs(LINE_UP_PIN_MS)),
                        // already down: still settle as long as lowering it would take (the creep started while
                        // the robot was still sliding off the leg and passed 0.8 in. from blue's alliance FLOWER)
                        Commands.conditional(() -> !robot.dropdown.isDeployed() && dropdownCanSwing() && facingLine(legs),
                                IntakeCommands.deployDropdown(robot.dropdown),
                                Commands.waitMs(IntakeConstants.DROPDOWN_MOVE_SEC * 1000))))),
                backOnLine(legs), // pushed meanwhile
                // (pinned where its swing had no room: down now, if it has room here)
                Commands.conditional(() -> !robot.dropdown.isDeployed() && dropdownCanSwing(),
                        IntakeCommands.deployDropdown(robot.dropdown), Commands.instant(() -> {})),
                ifLinedUp(legs, sequential(
                        // (stops where the press would: never deeper than FLOWER_WEDGE_GAP_IN, see wedgeGap)
                        step(label(legs), race(AutoCommands.follow(follower, () -> in, false),
                                Commands.waitUntil(() -> wedgeToWall(follower.pose()) <= wedgeGap(follower.pose().heading())))),
                        flowerHold(in),
                        flowerShimmy(),
                        flowerEaseOff()), () -> robot.dropdown.isDeployed()),
                Commands.instant(() -> { flowerLine = null; askStow(); }));
    }

    /**
     * The way into a FLOWER, ending where the lowered dropdown's front edge is wedgeGap from the wall when the drawn
     * grab point is deeper than that (it slows to a stop there; stopping the drive at that depth instead, the robot
     * coasted 1.7 in. past it in the sim). A grab point short of it is kept: the press goes the rest of the way.
     */
    /** ... FLOWER_STOP_SHORT_IN before it: it still coasted 0.5 in. past at the end (sim); the hold eases in the rest. */
    public static double FLOWER_STOP_SHORT_IN = 0.75;

    private Path toStop(Path path, Heading heading) {
        try {
            for (int k = 1; k <= 100; k++) {
                double t = k / 100.0;
                com.pedropathing.math.Vector2D v = path.curve.get(t);
                Pose p = new Pose(v.x(), v.y(), path.get(1).heading());
                if (wedgeToWall(p) <= wedgeGap(p.heading()) + FLOWER_STOP_SHORT_IN) return t >= 0.99 ? path : paths.cut(path, t, heading);
            }
        } catch (RuntimeException e) {
            // never lose a pickup over this: the drive in also stops at that depth (flowerIntake's race)
        }
        return path;
    }

    /**
     * Only go into a pickup lined up with it: within LINE_UP_IN of its line and ENTRY_MAX_DEG of its heading. A
     * robot pinned while it lined up, or one that got there from a leg it gave up on, started the creep from 20 in.
     * away and 20 deg off in the sim, drove in diagonally and ended up beside the FLOWER, against the wall, its
     * corner on the FLOWER. Not lined up: skip the pickup ({@link #pickupSkipped}).
     */
    private Command ifLinedUp(Leg[] legs, Command take) {
        return ifLinedUp(legs, take, () -> true);
    }

    /** Same, and only if {@code ready} too (a FLOWER: the dropdown is down). */
    private Command ifLinedUp(Leg[] legs, Command take, java.util.function.BooleanSupplier ready) {
        Path p = paths.get(legs);
        return Commands.conditional(() -> linedUp(p) && ready.getAsBoolean(), take,
                step("not lined up (pinned?): skip this pickup", Commands.instant(() -> pickupSkipped = true)));
    }

    /** Facing more than this (deg) off a pickup's heading, the robot isn't lined up with it ({@link #ifLinedUp}). */
    public static double ENTRY_MAX_DEG = 15;

    private boolean linedUp(Path p) {
        return offLine(p) <= LINE_UP_IN && Math.abs(angleError(follower.pose().heading(), p.get(0).heading())) <= Math.toRadians(ENTRY_MAX_DEG);
    }

    /** The pickup just done was skipped (not lined up): it brought nothing, and no retry goes back for it. */
    private boolean pickupSkipped = false;

    /**
     * Seconds to stay at a FLOWER, pushing in with the intake running, after the drive in ends: the POLLEN come out
     * of the bottom one at a time. KilowattSim's estimate is 0.75 s each; the first usually comes out while driving
     * in, so 3 more = ~2.3 s. MEASURE: time how long the robot takes to pull all 4 from a FLOWER once it is in
     * place, and set this to that. Ends early when the intake current (calibrated) reads 4. 0 = don't wait.
     */
    public static double FLOWER_HOLD_SEC = 1.0; // then the shimmy and the ease-off; was 2.3, 3.0, 2.5, 2.0 (2026-12-14/15)
    /**
     * While holding at a FLOWER, keep aiming this far (in.) past where the robot is, straight ahead on the line it
     * came in on: it creeps in until the FLOWER stops it and then keeps pushing gently (about 20% power).
     */
    public static double FLOWER_PUSH_IN = 2.0; // only with FLOWER_PUSH_POWER 0 (the old hold, see flowerHold)
    /**
     * The push at a FLOWER (flowerHold): forward power (EST: enough to drive in at a walk and keep pressing, well
     * short of a full-power shove), the heading kept square with this gain per radian (capped). It stops driving
     * (holds where it got to) once it is FLOWER_PUSH_MAX_IN past the grab point or the lowered dropdown's front edge
     * is FLOWER_WEDGE_GAP_IN from the wall by odometry, so it never shoves the dropdown into the wall.
     */
    public static double FLOWER_PUSH_POWER = 0.25, FLOWER_PUSH_MAX_IN = 5, FLOWER_WEDGE_GAP_IN = 1.5;
    // (2026-12-16 "a tiny bit farther in": both 0.5 in. deeper, far 1.5, alliance 2.5.)
    // (far FLOWER 2.0 from the real far wall, FieldPoses.FIELD_IN: as deep as the alliance FLOWER really goes, whose
    // 3.0 is from where the robot thinks the red wall is, about 1 in. behind the real one: the start's seam is 47.1
    // in. out, not 48. Was 3.0 from a wall at 144 = 0.2 in. from the real one, 2026-12-15.)
    /**
     * The same stop for the alliance FLOWER (on an alliance wall). 2026-12-15: at 1.0 it went a little too far in,
     * at 2.0 (far FLOWER 1.0, press 0.35) still too far, the POLLEN jammed: both 3.0 now (the FLOWERs are the same),
     * the press 0.25, and the drive in stops there too (it only stopped the press before).
     */
    public static double ALLIANCE_FLOWER_WEDGE_GAP_IN = 2.5;
    /**
     * The modular autos ({@link #plan}) stop this much (in.) deeper than the stops above: at the far FLOWER 1.0, so
     * 0.5 in. from the real far wall (2026-12-17, the modular HogRider: "when intaking from the second FLOWER go in a bit
     * more", it came out of it empty), at the alliance FLOWER 0 (its intake was good). The non-modular HogRider
     * (HogRiderFixed) uses the stops above as they are, so the two can be compared. 0 = the same stops.
     */
    public static double MODULAR_FAR_FLOWER_DEEPER_IN = 1.0, MODULAR_ALLIANCE_FLOWER_DEEPER_IN = 0;
    /**
     * Set by {@link #plan}: a modular routine (deeper at the FLOWERs, FAR_TUNED_SHOTS, the stop after backing out of a
     * FLOWER). HogRiderFixed never calls plan, so none of that touches it.
     */
    private boolean modular = false;
    /** SimpleHogRider: the modular autos' FLOWER depths, without the rest of what {@link #modular} turns on. */
    private boolean modularFlowerStops = false;

    /** For SimpleHogRider: the modular autos' FLOWER depths and drive battery boost, nothing else of theirs. */
    void useModularDriving() {
        modularFlowerStops = true;
        if (follower.drivetrain instanceof VoltageDrive) ((VoltageDrive) follower.drivetrain).setEnabled(DRIVE_BATTERY_BOOST);
    }

    public static double FLOWER_PUSH_TURN_K = 1.5, FLOWER_PUSH_TURN_MAX = 0.2;
    /**
     * Into a FLOWER in one go when the robot arrives on its line (within STRAIGHT_IN_OFF_IN and STRAIGHT_IN_DEG, sliding
     * under STRAIGHT_IN_SIDE_SPEED) with the dropdown already down (see flowerIntake). Off (2026-12-16): always line up
     * first, then straight in, so every FLOWER is taken the same way. Whether it went in straight hung on how it
     * arrived (in the sim it never did: it arrives sliding sideways ~12 in/s), so on the robot the same auto could go in
     * one way one run and the other the next. The match log says which and why ("in straight: ..." / "line up first:
     * ..."). On: as on 2026-12-14.
     */
    public static boolean FLOWER_STRAIGHT_IN = false;
    /**
     * ... and only when the robot is no longer sliding sideways off the leg before (under STRAIGHT_IN_SIDE_SPEED
     * in/s across the line): in the sim it arrived at the alliance FLOWER still sliding, went in 3 in. off the line
     * and its corner passed 0.1 in. from the FLOWER. Sliding: the line-up's stop settles it first, as before.
     */
    public static double STRAIGHT_IN_OFF_IN = 1.0, STRAIGHT_IN_DEG = 5, STRAIGHT_IN_SIDE_SPEED = 3; // (2.0 until 2026-12-15: 2 in. off the far FLOWER's line put a dropdown bar on it)

    /**
     * The dropdown only goes down facing within DROP_ALIGN_DEG of the pickup's heading and turning slower than
     * DROP_MAX_TURN_DEG_PER_SEC: never mid-turn (sim: it started down at the end of a 220 deg/s turn).
     */
    public static double DROP_ALIGN_DEG = 15, DROP_MAX_TURN_DEG_PER_SEC = 30;

    private boolean facingLine(Leg... legs) {
        return Math.abs(angleError(follower.pose().heading(), paths.get(legs).get(0).heading())) <= Math.toRadians(DROP_ALIGN_DEG)
                && notTurning();
    }

    private boolean notTurning() {
        return Math.abs(follower.velocity().omega) <= Math.toRadians(DROP_MAX_TURN_DEG_PER_SEC);
    }

    /** For the match log: why a FLOWER went in straight or lined up first (the same auto should do the same each run). */
    private String entryState(Leg... legs) {
        Path p = paths.get(legs);
        double h = p.get(0).heading();
        com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
        return String.format(java.util.Locale.US, "%.1f in. off its line, %.0f deg off, sliding %.0f in/s, dropdown %s",
                offLine(p), Math.toDegrees(Math.abs(angleError(follower.pose().heading(), h))),
                Math.abs(v.magnitude() * Math.sin(v.theta() - h)), robot.dropdown.isDeployed() ? "down" : "not down");
    }

    private boolean straightIn(Leg... legs) {
        Path p = paths.get(legs);
        double h = p.get(0).heading();
        com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
        double side = Math.abs(v.magnitude() * Math.sin(v.theta() - h));
        return FLOWER_STRAIGHT_IN && robot.dropdown.isDeployed() && offLine(p) <= STRAIGHT_IN_OFF_IN
                && side <= STRAIGHT_IN_SIDE_SPEED
                && Math.abs(angleError(follower.pose().heading(), h)) <= Math.toRadians(STRAIGHT_IN_DEG);
    }

    /**
     * Stay at the FLOWER, pushing in, until the intake reads full or FLOWER_HOLD_SEC is up, or the rest of the plan
     * needs the time ({@link #outOfSpare}). The plan's times assume a full FLOWER, whose hold ends as soon as the
     * current reads 4; a short one (or no calibrated current) holds the whole FLOWER_HOLD_SEC.
     * <p>
     * The push is a set forward power (FLOWER_PUSH_POWER, heading kept square), so the robot drives in until the
     * FLOWER stops it and keeps pressing there, at most as deep as FLOWER_PUSH_MAX_IN / FLOWER_WEDGE_GAP_IN allow. Until 2026-12-14 it
     * held a point FLOWER_PUSH_IN ahead instead: Pedro's hold gives about 0.11 power per inch of that under 2.5 in.,
     * so 2 in. was a ~0.23 push, the robot stopped short of the POLLEN and crept in (IMG_4086); 2.5 in. or more
     * jumps to its 0.31 per inch gain, a near full-power shove. FLOWER_PUSH_POWER 0 = that old hold.
     */
    private Command flowerHold(Path in) {
        if (FLOWER_HOLD_SEC <= 0) return Commands.instant(() -> {});
        long[] from = {0};
        Pose[] start = {null};
        double[] stop = {0}; // along the line from where the hold starts: the stop (wedgeGap / FLOWER_PUSH_MAX_IN)
        Pose grab = in.get(1);
        return step("hold at the FLOWER", sequential(
                Commands.instant(() -> {
                    from[0] = System.nanoTime();
                    Pose p0 = follower.pose();
                    start[0] = new Pose(p0.x(), p0.y(), in.get(0).heading()); // (the line's heading, square)
                    double h = start[0].heading();
                    double pastGrab = (p0.x() - grab.x()) * Math.cos(h) + (p0.y() - grab.y()) * Math.sin(h);
                    stop[0] = Math.min(wedgeToWall(start[0]) - wedgeGap(h), FLOWER_PUSH_MAX_IN - pastGrab);
                }),
                race(Commands.infinite(() -> {
                            Pose p0 = start[0], p = follower.pose();
                            double h = p0.heading(), ux = Math.cos(h), uy = Math.sin(h);
                            if (FLOWER_PUSH_POWER > 0) {
                                // in to the stop, pressing at most FLOWER_PUSH_POWER if the FLOWER holds it short;
                                // backing up if it coasted past (0 at the stop: no pressing on the POLLEN there)
                                driveAlong(p0, stop[0], FLOWER_PUSH_POWER, FLOWER_PUSH_POWER);
                            } else {
                                double along = (p.x() - p0.x()) * ux + (p.y() - p0.y()) * uy + FLOWER_PUSH_IN;
                                follower.hold(new Pose(p0.x() + along * ux, p0.y() + along * uy, h));
                            }
                        }),
                        Commands.waitUntil(() -> elapsedMs(from[0]) >= FLOWER_HOLD_SEC * 1000 || outOfSpare())),
                // stop pushing (a manual drive stays on until the next command takes the follower)
                Commands.instant(() -> follower.hold(follower.pose()))));
    }

    /**
     * In and out at a FLOWER (the hold, the shimmy, the ease-off): drive along the line through {@code origin} (its
     * heading) to {@code target} in. (+ = deeper), at FLOWER_POS_K power per inch off it (damped), at most {@code maxIn} power
     * going in and {@code maxOut} coming out, the heading kept square. Pedro's own hold gives ~0.11 power per inch, too
     * little to stop the robot where it should: it coasted 1-1.5 in. past the stop (sim, 2026-12-15). Returns how far
     * along it is.
     */
    public static double FLOWER_POS_K = 0.35;
    /** ... less FLOWER_POS_D power per in/s of speed along the line (damping: without it, it rocked 1 in. each way). */
    public static double FLOWER_POS_D = 0.05;

    private double driveAlong(Pose origin, double target, double maxIn, double maxOut) {
        Pose p = follower.pose();
        double h = origin.heading(), ux = Math.cos(h), uy = Math.sin(h);
        double along = (p.x() - origin.x()) * ux + (p.y() - origin.y()) * uy;
        com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
        double speed = v.x() * ux + v.y() * uy; // + = going in
        double power = Math.max(-maxOut, Math.min(maxIn, FLOWER_POS_K * (target - along) - FLOWER_POS_D * speed));
        double turn = Math.max(-FLOWER_PUSH_TURN_MAX, Math.min(FLOWER_PUSH_TURN_MAX,
                FLOWER_PUSH_TURN_K * angleError(p.heading(), h))); // + = CCW, as Pedro's
        // sideways onto the FLOWER's line (+ = left, as Pedro's): the dropdown's bars are 4.93 in. out and the FLOWER's
        // pipes 3.34, so 1.6 in. to a side and a bar is on the FLOWER
        double side = 0;
        if (flowerLine != null) {
            double off = -(p.x() - flowerLine.x()) * uy + (p.y() - flowerLine.y()) * ux; // + = left of the line
            double sideSpeed = -v.x() * uy + v.y() * ux;
            side = Math.max(-FLOWER_SIDE_MAX, Math.min(FLOWER_SIDE_MAX, -FLOWER_SIDE_K * off - FLOWER_POS_D * sideSpeed));
        }
        follower.manual(power, side, turn);
        return along;
    }

    /**
     * At a FLOWER (the hold, the shimmy, the ease-off) the robot is also pulled sideways onto the FLOWER's line, at
     * FLOWER_SIDE_K power per inch off it, at most FLOWER_SIDE_MAX (EST). Until 2026-12-15 only Pedro's drive in did
     * that, and a robot that came in off the line stayed there. 0 = off.
     */
    public static double FLOWER_SIDE_K = 0.12, FLOWER_SIDE_MAX = 0.18;
    /** The FLOWER being taken: a point on its line and the line's heading (field), for {@link #driveAlong}. */
    private Pose flowerLine = null;

    /**
     * After the press at a FLOWER: back off a little (FLOWER_EASE_OFF_IN at FLOWER_EASE_OFF_POWER), dropdown still down
     * and the intake still on, and wait there until FLOWER_EASE_OFF_SEC is up, so the last POLLEN, held in the FLOWER's
     * bottom by the robot pressing in (video 2026-12-14: the last one stayed there), can roll down into the intake
     * before the robot leaves. Not when the count already reads 4. 0 s = off.
     */
    public static double FLOWER_EASE_OFF_SEC = 0.4, FLOWER_EASE_OFF_IN = 1.5, FLOWER_EASE_OFF_POWER = 0.25;

    /**
     * After the hold at a FLOWER, before the ease-off: a tiny shimmy, the intake on, so the POLLEN shakes loose and
     * rolls into the intake (2026-12-15: they jammed). FLOWER_SHIMMY_CYCLES times: back FLOWER_SHIMMY_BACK_IN, then
     * forward to where it started (each within FLOWER_SHIMMY_REACHED_IN, at most FLOWER_SHIMMY_POWER, driveAlong),
     * each move at most FLOWER_SHIMMY_MOVE_SEC; all of it at most FLOWER_SHIMMY_SEC. By distance, not time: by time
     * the robot answers ~0.1 s late and just drifted back (sim).
     * Never deeper than where it started or than the stop (wedgeGap). Not when the count already reads 4. 0 = off.
     */
    public static int FLOWER_SHIMMY_CYCLES = 2;
    /**
     * The simple auto (SimpleHogRider), the far FLOWER only (2026-12-18, the team: "on the second flower intaking shimmy
     * about half an inch deeper"): each forward stroke of the shimmy goes this much (in.) deeper than where the hold
     * ended, and never nearer the wall than the stop less this much. Every other shimmy is unchanged. 0 = off.
     */
    public static double SIMPLE_FAR_SHIMMY_DEEPER_IN = 0.5;

    /** {@link #SIMPLE_FAR_SHIMMY_DEEPER_IN} where it applies (the simple auto, heading along y: the far FLOWER), else 0. */
    private double simpleFarShimmyDeeper(double heading) {
        return modularFlowerStops && !modular && Math.abs(Math.sin(heading)) > Math.abs(Math.cos(heading))
                ? SIMPLE_FAR_SHIMMY_DEEPER_IN : 0;
    }
    public static double FLOWER_SHIMMY_BACK_IN = 1.0, FLOWER_SHIMMY_POWER = 0.22, FLOWER_SHIMMY_MOVE_SEC = 0.3,
            FLOWER_SHIMMY_SEC = 0.8, FLOWER_SHIMMY_REACHED_IN = 0.3;

    private Command flowerShimmy() {
        if (FLOWER_SHIMMY_CYCLES <= 0 || FLOWER_SHIMMY_SEC <= 0) return Commands.instant(() -> {});
        long[] from = {0}, moveFrom = {0};
        int[] moves = {0}; // even: going back, odd: coming forward
        Pose[] start = {null};
        double[] home = {0}; // where it comes forward to: where it started, never past the stop
        return step("shimmy: shake the POLLEN into the intake", sequential(
                        Commands.instant(() -> {
                            from[0] = moveFrom[0] = System.nanoTime();
                            moves[0] = 0;
                            Pose p = follower.pose();
                            start[0] = new Pose(p.x(), p.y(), squareHeading(p.heading()));
                            // (the simple auto's far FLOWER: SIMPLE_FAR_SHIMMY_DEEPER_IN past where the hold ended,
                            // never nearer the wall than the stop less that much)
                            double h0 = start[0].heading(), deeper = simpleFarShimmyDeeper(h0);
                            home[0] = Math.min(deeper, wedgeToWall(start[0]) - Math.max(0, wedgeGap(h0) - deeper));
                            robot.intake.intake();
                        }),
                        race(Commands.infinite(() -> {
                                    double target = moves[0] % 2 == 0 ? home[0] - FLOWER_SHIMMY_BACK_IN : home[0];
                                    double along = driveAlong(start[0], target, FLOWER_SHIMMY_POWER, FLOWER_SHIMMY_POWER);
                                    if (Math.abs(target - along) <= FLOWER_SHIMMY_REACHED_IN
                                            || elapsedMs(moveFrom[0]) >= FLOWER_SHIMMY_MOVE_SEC * 1000) {
                                        moves[0]++;
                                        moveFrom[0] = System.nanoTime();
                                    }
                                }),
                                Commands.waitUntil(() -> moves[0] >= 2 * FLOWER_SHIMMY_CYCLES
                                        || elapsedMs(from[0]) >= FLOWER_SHIMMY_SEC * 1000)),
                        Commands.instant(() -> follower.hold(follower.pose()))));
    }

    private Command flowerEaseOff() {
        if (FLOWER_EASE_OFF_SEC <= 0) return Commands.instant(() -> {});
        Pose[] from = {null};
        return step("ease off: let the last POLLEN roll in", sequential(
                        Commands.instant(() -> {
                            Pose p = follower.pose();
                            from[0] = new Pose(p.x(), p.y(), squareHeading(p.heading()));
                            robot.intake.intake();
                        }),
                        race(Commands.infinite(() -> driveAlong(from[0], -FLOWER_EASE_OFF_IN, FLOWER_EASE_OFF_POWER, FLOWER_EASE_OFF_POWER)),
                                Commands.waitMs(FLOWER_EASE_OFF_SEC * 1000)),
                        Commands.instant(() -> follower.hold(follower.pose()))));
    }

    /** {@code heading} rounded to the nearest wall-square heading (at a FLOWER the robot faces its wall). */
    private static double squareHeading(double heading) {
        return Math.round(heading / (Math.PI / 2)) * (Math.PI / 2);
    }

    /**
     * How far (in.) the lowered dropdown's front edge is from the wall the robot faces (odometry; the far wall where
     * it really is, FieldPoses.FIELD_IN). At the grab points: alliance FLOWER 0.8 in., far FLOWER 1.7 in.
     */
    /** The press's stop for the FLOWER ahead: driving along x it is an alliance FLOWER (alliance wall), along y the far one. */
    private double wedgeGap(double heading) {
        boolean alliance = Math.abs(Math.cos(heading)) >= Math.abs(Math.sin(heading));
        double gap = alliance ? ALLIANCE_FLOWER_WEDGE_GAP_IN : FLOWER_WEDGE_GAP_IN;
        return modular || modularFlowerStops ? Math.max(0, gap - (alliance ? MODULAR_ALLIANCE_FLOWER_DEEPER_IN : MODULAR_FAR_FLOWER_DEEPER_IN)) : gap;
    }
    private double wedgeToWall(Pose field) {
        // red side (the alliance turn is its own inverse): the robot's y is true from the wall it started against, and
        // the far wall is FieldPoses.FIELD_IN from it, not 144 (FIRST's CAD: 141.2). With 144 the far FLOWER's stop
        // (3.0) put the wedge 0.2 in. from the real wall, 2 in. deeper than at the alliance FLOWER (2026-12-15).
        Pose p = paths.alliance.fromRed(field);
        double ux = Math.cos(p.heading()), uy = Math.sin(p.heading());
        double fx = p.x() + RobotShape.DROPDOWN_DOWN_REACH * ux, fy = p.y() + RobotShape.DROPDOWN_DOWN_REACH * uy;
        return Math.abs(ux) >= Math.abs(uy) ? (ux > 0 ? 144 - fx : fx) : (uy > 0 ? FieldPoses.FIELD_IN - fy : fy);
    }

    /** Raise the dropdown as soon as its swing has room ({@link #update}). */
    private boolean stowWhenClear = false;
    private long stowAskedNanos = 0;

    /** Raise the dropdown once it has room (DROPDOWN_STOW_CLEAR) and DROPDOWN_STOW_DELAY_MS have passed. */
    private void askStow() {
        stowWhenClear = true;
        stowAskedNanos = System.nanoTime();
    }

    /** The line-up of the FLOWER the robot is driving to: {@link #update} lowers the dropdown near it (DROPDOWN_EARLY_IN). */
    private Pose dropEarlyAt = null;

    /** Before the drive to a pickup: arm the early drop if it's a FLOWER. */
    Command dropEarlyFor(Pickup p) {
        return Commands.instant(() -> dropEarlyAt = !PATHS_ONLY && DROPDOWN_EARLY_IN > 0
                && (p == Pickup.AF || p == Pickup.SF) ? paths.pose(p.entry) : null);
    }

    /**
     * True if the dropdown should stay up for now on the way to a FLOWER: the robot isn't facing it yet, or it still
     * holds POLLEN to shoot first (at the line-up, facing the HIVE; or not at all from there: the up CELL on the other
     * half, so the pickup will be skipped or put off, retryTip). Before 2026-12-14 it went down early, then the robot
     * spun round to shoot and back (snapped it), or skipped the pickup.
     */
    private boolean dropWouldBeUndone() {
        if (Math.abs(angleError(follower.pose().heading(), dropEarlyAt.heading())) > Math.toRadians(EARLY_DROP_MAX_DEG)
                || !notTurning())
            return true; // not until nearly facing the FLOWER and done turning: never mid-turn
        return shooting() && (unshotLoad || kept > 0) // a volley is still due before this FLOWER
                && (FACE_HIVE_BEFORE_FLOWER || !hive.onRaisedSide(dropEarlyAt));
    }

    /**
     * The early drop waits until the robot faces within this of the FLOWER (deg), and, with FACE_HIVE_BEFORE_FLOWER,
     * until the volley due before the FLOWER has fired: that volley is shot facing the HIVE, dropdown up.
     */
    public static double EARLY_DROP_MAX_DEG = 15;
    public static boolean FACE_HIVE_BEFORE_FLOWER = true;

    /** A FLOWER pickup that won't be taken: no early drop, and raise the dropdown if it already went down. */
    private void dropEarlyOff() {
        dropEarlyAt = null;
        if (!robot.dropdown.isStowed()) askStow();
    }

    /**
     * True if the dropdown can go up or down without its swing coming within DROPDOWN_WALL_CLEAR of a wall (or the
     * FLOWER on it): both where the robot is and where it will be when the move ends, at its current speed (a robot
     * still rolling in toward the FLOWER waits until it has stopped short of it).
     */
    public boolean dropdownCanSwing() {
        return dropdownCanSwing(DROPDOWN_WALL_CLEAR);
    }

    /** {@link #dropdownCanSwing()} with its own clearance (in.). */
    public boolean dropdownCanSwing(double clear) {
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        double t = IntakeConstants.DROPDOWN_MOVE_SEC;
        Pose then = new Pose(p.x() + v.vx * t, p.y() + v.vy * t, p.heading() + v.omega * t);
        return Math.min(RobotShape.swingWallGap(p), RobotShape.swingWallGap(then)) >= clear;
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
        return sequential(settleNearFlower(fieldHeading, hold), leaveFlower(), dropdownUpToTurn(fieldHeading),
                turnInPlace(label, fieldHeading, hold));
    }

    /**
     * Out of a FLOWER's zone with the dropdown not up yet: raise it now (if its swing has room) and wait until it is,
     * before the next leg turns the robot (sim: the leg after the alliance FLOWER turned at 100 deg/s while it was
     * still coming up).
     */
    Command dropdownUpToLeave() {
        return Commands.conditional(() -> !PATHS_ONLY && !robot.dropdown.isStowed() && !RobotShape.inFlowerZone(follower.pose()),
                step("dropdown up before the next leg", dropdownUpNow()), Commands.instant(() -> {}));
    }

    /**
     * Raise the dropdown and wait until it is up. If its swing has no room where the robot is (a wall or FLOWER ahead),
     * back straight away from that wall until it has, first: it never stays down for a turn because of that.
     */
    private Command dropdownUpNow() {
        return sequential(
                Commands.conditional(() -> !dropdownCanSwing(), Commands.lazy(() -> {
                    Pose p = follower.pose();
                    double need = RobotShape.DROPDOWN_SWING_REACH + DROPDOWN_WALL_CLEAR + 1 - wallAhead(p.x(), p.y(), p.heading());
                    if (need <= 0) return Commands.instant(() -> {});
                    Pose back = new Pose(p.x() - need * Math.cos(p.heading()), p.y() - need * Math.sin(p.heading()), p.heading());
                    return step("back out: room to raise the dropdown", AutoCommands.follow(follower,
                            () -> com.pedropathing.api.Paths.line(follower.pose(), back).constant(p.heading()), false));
                }), Commands.instant(() -> {})),
                Commands.instant(() -> {
                    stowWhenClear = false;
                    robot.dropdown.stow();
                }),
                race(Commands.waitUntil(robot.dropdown::isStowed), Commands.waitMs(IntakeConstants.DROPDOWN_MOVE_SEC * 1000 + 100)));
    }

    /**
     * Never turn in place with the dropdown down: before a turn of more than TURN_DROPDOWN_DOWN_DEG it goes up first,
     * where its swing has room (2026-12-14: down, a quick turn to shoot and back at the far FLOWER snapped it). The
     * pickup lowers it again once lined up.
     */
    public static double TURN_DROPDOWN_DOWN_DEG = 15;

    private Command dropdownUpToTurn(java.util.function.DoubleSupplier fieldHeading) {
        return Commands.conditional(() -> !PATHS_ONLY && !robot.dropdown.isStowed()
                        && Math.abs(angleError(follower.pose().heading(), fieldHeading.getAsDouble())) > Math.toRadians(TURN_DROPDOWN_DOWN_DEG),
                step("dropdown up before turning", dropdownUpNow()), Commands.instant(() -> {}));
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

    /**
     * At a FLOWER: back straight away from its wall until out of its zone, still square to it. Else nothing. Pinned
     * there (the stall guard ends the back-out short), it waits AutoCommands.PIN_RETRY_MS and backs out again, up to
     * LEAVE_FLOWER_TRIES times in all; nothing turns the robot while it is still in the zone ({@link #turnInPlace}).
     */
    public Command leaveFlower() {
        Command[] tries = new Command[LEAVE_FLOWER_TRIES];
        for (int k = 0; k < tries.length; k++) {
            Command once = step(k == 0 ? "back out of the FLOWER" : "pinned: back out of the FLOWER again", Commands.lazy(() -> {
                Pose out = RobotShape.outOfFlowerZone(follower.pose());
                return AutoCommands.follow(follower, () -> out == null ? null
                        : com.pedropathing.api.Paths.line(follower.pose(), out).constant(follower.pose().heading()), false);
            }));
            // (modular: then brake to a stop and hold there, see LEAVE_FLOWER_BRAKE_MS)
            once = sequential(once, Commands.conditional(() -> modular, brakeToStop(LEAVE_FLOWER_BRAKE_MS), Commands.instant(() -> {})));
            tries[k] = Commands.conditional(() -> RobotShape.inFlowerZone(follower.pose()),
                    k == 0 ? once : sequential(Commands.waitMs(AutoCommands.PIN_RETRY_MS), once), Commands.instant(() -> {}));
        }
        return sequential(tries);
    }

    /**
     * Modular autos: the back-out of a FLOWER ends still doing ~25 in/s, and Pedro then holds the point it was driving
     * to, so the robot rolled 2-3 in. past it while the dropdown came up and was pulled back toward the FLOWER, harder
     * the farther it had rolled (sim: 3.6 in. back toward the far FLOWER; 2026-12-17 on the robot: "after the second
     * FLOWER it raised the dropdown and then went straight into the FLOWER for about a second, then went to park").
     * Now it brakes (no drive power) until under TUNED_STOP_SPEED, at most this long (ms), and holds where it stopped:
     * nothing pulls it back toward the FLOWER. The non-modular HogRider keeps Pedro's hold. 0 = off.
     */
    public static double LEAVE_FLOWER_BRAKE_MS = 400;

    private Command brakeToStop(double maxMs) {
        if (maxMs <= 0) return Commands.instant(() -> {});
        return sequential(Commands.instant(() -> follower.manual(0, 0, 0)),
                race(Commands.waitUntil(() -> follower.velocity().toVector2D().magnitude() <= TUNED_STOP_SPEED), Commands.waitMs(maxMs)),
                Commands.instant(() -> follower.hold(follower.pose())));
    }

    /**
     * G402, the tip check's detours: a late answer can find the robot at the top of the middle, a few inches from the
     * middle line, and the re-planned leg back turns as it leaves (sim: a corner 5.5 in. over). First slide straight
     * back, heading kept, until no corner can reach within MIDDLE_MARGIN_IN of the middle (at most TURN_TIMEOUT_MS).
     */
    private Command offMiddle() {
        return Commands.lazy(() -> {
            Pose now = follower.pose();
            double need = RobotShape.CORNER_RADIUS + Heading.MIDDLE_MARGIN_IN;
            if (Math.abs(Heading.MIDDLE_X - now.x()) >= need) return Commands.instant(() -> {});
            double x = now.x() < Heading.MIDDLE_X ? Heading.MIDDLE_X - need : Heading.MIDDLE_X + need;
            follower.hold(new Pose(x, now.y(), now.heading()));
            return step("step back from the middle", race(
                    Commands.waitUntil(() -> Math.abs(Heading.MIDDLE_X - follower.pose().x()) >= need - 0.5),
                    Commands.waitMs(TURN_TIMEOUT_MS)));
        });
    }

    /** {@link #leaveFlower}: tries at backing out of a FLOWER's zone (the first one included). */
    public static int LEAVE_FLOWER_TRIES = 4;

    /**
     * G402: a turn in place plans its way round the middle from the turn's point (Heading.fitMiddle / middleTurnVia),
     * but a leg hands over a few inches early, still moving: started from where the robot is, the turn would swing
     * a corner within this (in.) of the middle (or over it). Then it first holds the point, heading kept, until a
     * turn from where it is would keep this clear (at most TURN_TIMEOUT_MS).
     */
    public static double MIDDLE_TURN_START_CLEAR_IN = 1.0;

    private Command turnInPlace(String label, java.util.function.DoubleSupplier fieldHeading, java.util.function.Supplier<Pose> at) {
        return step(label, Commands.lazy(() -> {
            // Still in a FLOWER's zone (pinned there, leaveFlower couldn't get it out): a turn would sweep a corner
            // into the FLOWER (sim: 172 deg turned against the far FLOWER to face the HIVE). No turn: a volley that
            // needed it is held for the next leg, and the next leg keeps square to the FLOWER while it leaves.
            if (RobotShape.inFlowerZone(follower.pose()))
                return step("pinned at the FLOWER: no turn", Commands.instant(() -> follower.hold(follower.pose())));
            Pose p = at.get();
            // G402: near the middle, no part of the robot swings over it (Heading.fitMiddle / middleTurnVia)
            double h = Heading.fitMiddle(p.x(), fieldHeading.getAsDouble(), Heading.MIDDLE_TURN_MARGIN_IN);
            Pose now = follower.pose();
            // ...and when neither way round fits there (a big turn at the top of the middle: sim, 174 deg, a corner
            // 0.7 in. over), turn where it does: straight back from the middle, held there before turning (below).
            if (!Heading.anyTurnClear(p.x(), now.heading(), h, Heading.MIDDLE_TURN_MARGIN_IN)) {
                double need = RobotShape.CORNER_RADIUS + Heading.MIDDLE_TURN_MARGIN_IN + 0.5;
                p = new Pose(p.x() < Heading.MIDDLE_X ? Heading.MIDDLE_X - need : Heading.MIDDLE_X + need, p.y(), p.heading());
            }
            Pose to = p;
            if (!Heading.turnClearOfMiddle(now.x(), now.heading(), h, MIDDLE_TURN_START_CLEAR_IN)
                    && Heading.turnClearOfMiddle(p.x(), now.heading(), h, MIDDLE_TURN_START_CLEAR_IN)) {
                follower.hold(new Pose(p.x(), p.y(), now.heading()));
                return sequential(race(Commands.waitUntil(() -> Heading.turnClearOfMiddle(follower.pose().x(),
                                        follower.pose().heading(), h, MIDDLE_TURN_START_CLEAR_IN)),
                                Commands.waitMs(TURN_TIMEOUT_MS)),
                        Commands.lazy(() -> turnAt(to, h)));
            }
            return turnAt(to, h);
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
     * Pushed off the line (more than LINE_UP_IN), or not facing along it (more than ENTRY_MAX_DEG off: pinned while it
     * turned): hold where {@link #lineUp} would (the nearest point, at most halfway along) until back within
     * LINE_UP_IN / 2 of it and facing along it, or TURN_TIMEOUT_MS + the time to drive there at BACK_ON_LINE_SPEED +
     * LINE_UP_PIN_MS (room for a robot pinned there to come free). That hold drives straight at the point, so only
     * from within LINE_UP_FAR_IN of it: farther off (a leg it gave up on), the pickup is skipped ({@link #ifLinedUp}).
     */
    public Command backOnLine(Leg... legs) {
        Path p = paths.get(legs);
        return Commands.conditional(() -> !linedUp(p) && holdPointGap(p) <= LINE_UP_FAR_IN, step("pushed: back on the line", Commands.lazy(() -> {
            Pose at = p.get(Math.min(0.5, AutoPaths.closestT(p, follower.pose().toVector2D())));
            double h = p.get(0).heading();
            double ms = TURN_TIMEOUT_MS + 1000 * follower.pose().distance(at) / BACK_ON_LINE_SPEED + LINE_UP_PIN_MS;
            follower.hold(new Pose(at.x(), at.y(), h));
            return race(Commands.waitUntil(() -> follower.pose().distance(at) < LINE_UP_IN / 2
                            && Math.abs(angleError(follower.pose().heading(), h)) < Math.toRadians(ALIGN_DEG)),
                    Commands.waitMs(ms));
        })), Commands.instant(() -> {}));
    }

    /** {@link #backOnLine}: driving back to the line (in/s, on the slow side), extra wait for a pin (ms), farthest (in.). */
    public static double BACK_ON_LINE_SPEED = 20, LINE_UP_PIN_MS = 2000, LINE_UP_FAR_IN = 24;

    /** How far (in.) the robot is from where {@link #lineUp} / {@link #backOnLine} hold it on a pickup's line. */
    private double holdPointGap(Path p) {
        return follower.pose().distance(p.get(Math.min(0.5, AutoPaths.closestT(p, follower.pose().toVector2D()))));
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
        // the side gets pulled onto it rather than coasting on (into the wall at the GARDEN). Not from more than
        // LINE_UP_FAR_IN away (a leg it gave up on, pinned): the hold drives straight there, past whatever is in the
        // way; the pickup is skipped instead (ifLinedUp).
        return Commands.conditional(() -> holdPointGap(p) <= LINE_UP_FAR_IN,
                turnTo("line up", () -> p.get(0).heading(),
                        () -> p.get(Math.min(0.5, AutoPaths.closestT(p, follower.pose().toVector2D())))),
                Commands.instant(() -> {}));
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
     * doesn't wait for the turret to swing across (TurretConstants.SERVO_MAX_DEG_PER_SEC). Tracks normally otherwise.
     */
    public static boolean PRE_AIM_TURRET = true;
    public static double PRE_AIM_TURN_DEG = 20;
    private boolean turretTracks = false, preAiming = false;
    /** While a volley runs (nanoTime), pre-aim stays off; it lapses by itself if the volley is cut off. */
    private long volleyAimUntil = 0;
    /** The heading a turn in place ({@link #turnTo}) is turning to, NaN if none. */
    private double turnGoal = Double.NaN;

    private void preAimTurret() {
        if (!PRE_AIM_TURRET || !turretTracks) return;
        if (System.nanoTime() < volleyAimUntil) { // a volley aims and feeds by tracking only (Ethan's isOnTarget)
            if (preAiming) {
                robot.turret.track();
                preAiming = false;
            }
            return;
        }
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
        // The flywheel is already at speed (it holds the up CELL's speed all auto, see wrap): aim, check, feed.
        long[] from = {0};
        return sequential(race(
                sequential(Commands.instant(() -> {
                            from[0] = System.nanoTime();
                            volleyAimUntil = from[0] + (long) ((SHOOT_TIMEOUT_MS + 200) * 1e6);
                            preAiming = false; // (the turret is told to track just below)
                        }), TurretCommands.track(robot.turret),
                        Commands.waitUntil(() -> shooterReady(from[0]) || feedAnyway(from[0])),
                        Commands.instant(() -> {
                            if (strictlyReady()) return;
                            boolean close = shooterReady(from[0]);
                            forcedWaitMs = Math.max(forcedWaitMs, close ? FORCE_FIRE_AFTER_MS : FEED_ANYWAY_AFTER_MS);
                            AutoCommands.setStep(AutoCommands.currentStep + (close ? " (close enough: " : " (fed anyway: ")
                                    + notReadyWhy() + ")");
                        }),
                        gatedFeed(from)),
                Commands.waitMs(SHOOT_TIMEOUT_MS)),
                Commands.instant(() -> volleyAimUntil = 0));
    }

    /**
     * Feed for feedSec() in all, but only while a shot can go in: the turret is on target, the
     * flywheel at speed, and the robot where it can reach the up CELL. A shove mid-volley pauses the feed instead of
     * sending POLLEN wide; it carries on when the aim is back (SHOOT_TIMEOUT_MS still caps the volley).
     */
    private Command gatedFeed(long[] volleyFrom) {
        double[] fed = {0};
        long[] last = {0};
        boolean[] began = {false};
        return new com.pedropathing.ivy.CommandBuilder()
                .setStart(() -> { fed[0] = 0; last[0] = System.nanoTime(); began[0] = false; })
                .setExecute(() -> {
                    long now = System.nanoTime();
                    // Once POLLEN is going, the wheel's dip after each one doesn't stop the feed (FEED_THROUGH_DIP)
                    // (fed anyway: the turret's word doesn't stop it either, only the CELL out of reach from here)
                    boolean ok = began[0] && FEED_THROUGH_DIP ? canShootHere() && (stillAimed() || feedAnyway(volleyFrom[0]))
                            : (shooterReady(volleyFrom[0]) || feedAnyway(volleyFrom[0])) && canShootHere();
                    ok = ok && spotOk(robot.intake.mode() == Intake.Mode.FEED); // a tuned-spot volley: only from 36 in. (SPOT_EXACT)
                    if (ok && !began[0]) saySpotDistance();
                    if (ok) { began[0] = true; feeding = true; }
                    if (ok) {
                        if (robot.intake.mode() == Intake.Mode.FEED) fed[0] += (now - last[0]) / 1e9;
                        else {
                            robot.intake.feed();
                            robot.flywheel.startShotBoost(); // as every feed that shoots does (FlywheelCommands.boostedFeed)
                        }
                    } else if (robot.intake.mode() == Intake.Mode.FEED) {
                        if (keepIntakeOn()) robot.intake.intake(); else robot.intake.stop(); // (KEEP_INTAKE_ON)
                    }
                    last[0] = now;
                })
                .setDone(() -> fed[0] >= feedSec())
                .setEnd(end -> { if (keepIntakeOn()) robot.intake.intake(); else robot.intake.stop(); feeding = false; })
                .requiring(robot.intake);
    }

    /**
     * A volley that has waited FORCE_FIRE_AFTER_MS without the shooter reading ready fires anyway once it is close:
     * the flywheel within FORCE_RPM_SHARE of its target, the hood within FORCE_HOOD_DEG, and the turret tracking the
     * up CELL inside Ethan's MIN/MAX_ANGLE_DEG travel (Turret.reachable) within FORCE_TURRET_DEG of it. Ready by his
     * rule (Turret.isOnTarget, ON_TARGET_TOLERANCE_DEG 2 deg) it fires at once. 2026-12-15: requiring that 2 deg here
     * too, the volley after the first FLOWER never fed on the robot (3 s, then 3 s again), so auto still "held" 4 and
     * skipped the far FLOWER (G407) for the GARDEN; before that, the turret was let off to 6 deg of whatever it was
     * told, which while auto's pre-aim held a fixed angle mid-turn wasn't the CELL at all (pre-aim is now off during a
     * volley, and this needs TRACK mode). Before this, a shooter that settled just outside its ready tolerance
     * (READY_TOLERANCE_RPM 50, an untuned KV / KP, a hood feedback reading off) never fired: each volley timed out
     * (SHOOT_TIMEOUT_MS), the robot kept the preload, and so it skipped every pickup (G407: never more than 4 on
     * board). That is what the field test of 2026-12-12 with shooting on looked like: no dropdown, no intake. A
     * shooter that isn't close (a dead flywheel) still doesn't feed. Telemetry's step says what wasn't ready.
     */
    public static double FORCE_FIRE_AFTER_MS = 1200, FORCE_RPM_SHARE = 0.06, FORCE_HOOD_DEG = 4, FORCE_TURRET_DEG = 5;

    /**
     * Once a volley has started feeding, keep feeding while the flywheel dips after each POLLEN, as TeleOp's one
     * boosted burst does (FlywheelCommands.boostedFeed): only a lost aim (the turret no longer tracking,
     * the CELL outside its MIN/MAX_ANGLE_DEG travel, or the robot pushed out of reach) pauses it (stillAimed). Until 2026-12-14 every dip past the ready
     * tolerance paused the feed until the wheel was back, so on the robot a volley stuttered (4-5 s at the start in
     * IMG_4085 / IMG_4086), could run out of SHOOT_TIMEOUT_MS before it had fed VOLLEY_DONE_SHARE of its time, and
     * then counted as not fired: auto believed it still held POLLEN and skipped the next FLOWER (G407 guard).
     */
    public static boolean FEED_THROUGH_DIP = true;

    /**
     * Once feeding: the turret still tracking the up CELL and it still inside the turret's travel (Ethan's
     * MIN/MAX_ANGLE_DEG). Like TeleOp, which doesn't re-check the aim once it feeds; but a robot shoved so the CELL
     * leaves the travel (the turret against its stop) or a turret no longer tracking stops the feed. Until
     * 2026-12-15 this was "reachable and within FORCE_TURRET_DEG", which a turret held at a fixed angle passed.
     */
    private boolean stillAimed() {
        return robot.turret.mode() == Turret.Mode.TRACK && robot.turret.reachable();
    }

    /**
     * A volley that still hasn't fed FEED_ANYWAY_AFTER_MS after it started feeds anyway, whatever the turret, the
     * flywheel and the hood say, as long as the up CELL can be shot from where the robot is ({@link #canShootHere}:
     * on its half, inside the turret's travel), and keeps feeding while that holds. The non-modular HogRider does the
     * same (HogRiderFixed.AIM_MAX_MS). 2026-12-17: the volley after the alliance FLOWER never fed on the robot (the
     * intake never came on); the robot then kept its POLLEN, so it skipped the far FLOWER and the GARDEN, turned back
     * and forth between the far FLOWER and the HIVE trying again, and didn't park. (In the sim a turret that never reads
     * on target, or a flywheel that never reads ready, does exactly that without this.) 0 = off: never without ready /
     * close enough.
     */
    public static double FEED_ANYWAY_AFTER_MS = 1500;

    /** A volley's feed has started and not ended (gatedFeed): the tuned spot's PARK cut lets it finish. */
    private boolean feeding = false;

    private boolean feedAnyway(long volleyFrom) {
        return FEED_ANYWAY_AFTER_MS > 0 && volleyFrom != 0 && elapsedMs(volleyFrom) >= FEED_ANYWAY_AFTER_MS && canShootHere();
    }

    /** The longest wait a volley this auto had before it fired without reading ready, ms (0: none; {@link #notReadyWait}). */
    private double forcedWaitMs = 0;

    private boolean strictlyReady() {
        return robot.turret.isOnTarget() && robot.flywheel.isReady();
    }

    private boolean closeEnough() {
        double target = robot.flywheel.targetRpm();
        return target > 0 && Math.abs(robot.flywheel.rpm() - target) <= FORCE_RPM_SHARE * target
                && robot.turret.mode() == Turret.Mode.TRACK && robot.turret.reachable() // tracking, inside the travel
                && robot.turret.aimErrorDegrees() <= FORCE_TURRET_DEG
                && robot.flywheel.hoodErrorDegrees() <= FORCE_HOOD_DEG;
    }

    /** Ready to feed: {@link #strictlyReady}, or close enough after FORCE_FIRE_AFTER_MS of this volley. */
    private boolean shooterReady(long volleyFrom) {
        return strictlyReady() || (volleyFrom != 0 && elapsedMs(volleyFrom) >= FORCE_FIRE_AFTER_MS && closeEnough());
    }

    /** What isn't ready, for telemetry: e.g. "flywheel 3420 / 3600 rpm, hood off 2.5 deg". */
    private String notReadyWhy() {
        List<String> w = new ArrayList<>();
        double rpm = robot.flywheel.rpm(), target = robot.flywheel.targetRpm();
        if (!robot.flywheel.isReady()) {
            if (target <= 0 || Math.abs(rpm - target) > FlywheelConstants.READY_TOLERANCE_RPM)
                w.add(String.format(java.util.Locale.US, "flywheel %.0f / %.0f rpm", rpm, target));
            if (robot.flywheel.hoodErrorDegrees() >= FlywheelConstants.HOOD_READY_TOLERANCE_DEG)
                w.add(String.format(java.util.Locale.US, "hood off %.1f deg", robot.flywheel.hoodErrorDegrees()));
        }
        if (!robot.turret.isOnTarget())
            w.add(robot.turret.mode() != Turret.Mode.TRACK ? "turret not tracking"
                    : !robot.turret.reachable() ? "turret can't reach the CELL"
                    : String.format(java.util.Locale.US, "turret off %.1f deg", robot.turret.aimErrorDegrees()));
        if (!canShootHere()) w.add("up CELL out of reach from here");
        return w.isEmpty() ? "ready" : String.join(", ", w);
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
                step("hold: up CELL out of reach",
                        Commands.instant(() -> kept = onBoard() >= 0 ? onBoard() : planned(balls))));
        return shoot;
    }

    /**
     * After a volley of {@code n}: if it fed for long enough, the robot is empty (as planned). If it timed out
     * first, only the share it fed can have gone in: the rest stays on board ({@link #kept}), and the counts aren't
     * reset (balls only leave in a volley that fires). TEST MODE / PATHS ONLY carry on as if it had fired.
     */
    private void volleyEnded(HiveTracker.Cell target, int n) {
        lastVolleyNanos = System.nanoTime();
        double full = feedSec();
        double share = !shooting() || full <= 0 ? 1 : Math.min(1, volleyFedSec / full);
        if (share >= VOLLEY_DONE_SHARE) {
            unshotLoad = false;
            hive.scored(target, n);
            fromPickups = 0;
            collectedAtShot = pollenMap.collected();
            kept = -1;
            return;
        }
        int out = (int) Math.floor(n * share);
        hive.scored(target, out);
        kept = n - out;
        AutoCommands.setStep(String.format(java.util.Locale.US, "volley didn't fire (fed %.2f s; %s): keeping %d", volleyFedSec, notReadyWhy(), kept));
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
        return shootDuring(balls, leg, false);
    }

    /**
     * Same; {@code noneIsEmpty} = a planned 0 ({@code balls}, no volley kept) is certain: no volley, just drive (the
     * tip check's trips after a volley that fired). Otherwise a planned 0 (the middle's loose POLLEN) is still shot.
     */
    public Command shootDuring(int balls, Leg leg, boolean noneIsEmpty) {
        // Leaving a FLOWER: back straight out of its zone first (square to it, dropdown up at the edge), so the
        // volley's timing and aim start from where the robot can turn.
        Command plain = sequential(leaveFlower(), dropdownUpToLeave(), shootDuringFromHere(balls, leg, noneIsEmpty));
        if (!SHOOT_LEAVING_FLOWER || SHOOT_WHILE_DRIVING) return plain;
        double[][] found = {null}; // {t, x, y, heading} (exitShotSpot)
        return Commands.conditional(() -> RobotShape.inFlowerZone(follower.pose()) && volleyDue(balls, noneIsEmpty)
                        && (found[0] = exitShotSpot(leg)) != null,
                exitShot(balls, leg, noneIsEmpty, found), plain);
    }

    /**
     * A volley is due right after a FLOWER (the robot can shoot from the next leg's first stretch): instead of backing
     * out, pausing and spinning in place to shoot (2026-12-14: before the dropdown was up, which snapped it), back
     * straight out on a path to {@code spot}, the heading held square until the dropdown is up and the robot is out of
     * the FLOWER's zone, then turning to face the up CELL on the way; stop there, shoot, and carry on along the leg.
     */
    public static boolean SHOOT_LEAVING_FLOWER = true;
    /**
     * The stop for that volley: the first point of the next leg at least SHOT_OUT_MIN_IN from the FLOWER's wall (room
     * to turn after the dropdown is up), SHOT_MIN_DIST_IN-SHOT_MAX_DIST_IN from the up CELL, and one it can shoot
     * from (HiveSide.canShootFrom, facing it).
     */
    public static double SHOT_OUT_MIN_IN = 36, SHOT_MIN_DIST_IN = 32, SHOT_MAX_DIST_IN = 60;
    /** At the stop: shoot once facing within EXIT_SHOT_AIM_DEG of the HIVE and not turning (at most EXIT_SHOT_TURN_MS). */
    public static double EXIT_SHOT_AIM_DEG = 10, EXIT_SHOT_TURN_MS = 800;
    /**
     * The turn to the HIVE only starts once the dropdown is up, ~35 in. from the far FLOWER's wall, and the stop must
     * be within ~43 in. of it (in front of the CELL's opening): so the last EXIT_SHOT_SLOW_IN in. go at
     * EXIT_SHOT_SLOW_SPEED in/s and the robot turns while rolling in, instead of stopping and then turning.
     */
    public static double EXIT_SHOT_SLOW_IN = 14, EXIT_SHOT_SLOW_SPEED = 12;

    /** The path being driven to an exit shot, while its heading waits for the dropdown (update releases it). */
    private Path exitShotPath = null;

    private boolean volleyDue(int balls, boolean noneIsEmpty) {
        return !(parkOnly || ((noneIsEmpty || kept == 0) && planned(balls) <= 0));
    }

    /** {t on the leg, x, y, heading facing the up CELL} of the exit shot's stop, or null if the leg has none. */
    private double[] exitShotSpot(Leg leg) {
        Path p = paths.get(leg);
        double facing = follower.pose().heading(); // at the FLOWER: square to its wall
        double[] cell = robot.tracker.aimPoint();
        for (int k = 1; k <= 60; k++) {
            double t = k / 60.0;
            com.pedropathing.math.Vector2D v = p.curve.get(t);
            if (wallAhead(v.x(), v.y(), facing) < SHOT_OUT_MIN_IN) continue;
            double d = Math.hypot(cell[0] - v.x(), cell[1] - v.y());
            if (d < SHOT_MIN_DIST_IN || d > SHOT_MAX_DIST_IN) continue;
            double h = Math.atan2(cell[1] - v.y(), cell[0] - v.x());
            if (hive.canShootFrom(new Pose(v.x(), v.y(), h))) return new double[] {t, v.x(), v.y(), h};
        }
        return null;
    }

    /** The exit shot's drive counts as having reached its stop within this (in.); else it was cut short. */
    public static double EXIT_SHOT_REACHED_IN = 4;

    private Command exitShot(int balls, Leg leg, boolean noneIsEmpty, double[][] found) {
        Path[] approach = {null};
        Pose[] spot = {null};
        boolean[] reachedExitSpot = {false};
        return sequential(
                Commands.instant(() -> {
                    double[] f = found[0];
                    spot[0] = new Pose(f[1], f[2], f[3]);
                    Aim.startLegFacingCell(follower.pose().heading(), f[3]);
                    Aim.waitDropdown = true;
                    // the ease-off already let the last POLLEN in: up as soon as its swing has room (no stow delay)
                    if (!robot.dropdown.isStowed()) { stowWhenClear = true; stowAskedNanos = System.nanoTime() - DROPDOWN_STOW_DELAY_MS * 1_000_000L; }
                    // the last EXIT_SHOT_SLOW_IN slower, so the turn (which waits for the dropdown) happens rolling in
                    approach[0] = paths.slowEnd(paths.legUntil(leg, f[0], Heading.aim(0)), 200, EXIT_SHOT_SLOW_IN,
                            EXIT_SHOT_SLOW_SPEED, Heading.aim(0));
                    exitShotPath = approach[0];
                }),
                step("back out, turn to the HIVE once the dropdown is up", AutoCommands.follow(follower, () -> approach[0], false)),
                Commands.instant(() -> {
                    exitShotPath = null;
                    Aim.waitDropdown = false;
                    Pose now = follower.pose();
                    // Only turn to the stop's heading if the robot got there with the dropdown up and out of the
                    // FLOWER's zone. Cut short (pinned, the stall guard), holding the stop's heading would spin it at
                    // the FLOWER with the dropdown still down (sim: pinned at the far FLOWER, it turned ~50 deg with
                    // the dropdown down, then raised it mid-turn). Then keep the heading; leaveFlower and
                    // dropdownUpToLeave below back out square and raise it before anything turns.
                    reachedExitSpot[0] = now.distance(spot[0]) <= EXIT_SHOT_REACHED_IN && robot.dropdown.isStowed()
                            && !RobotShape.inFlowerZone(now);
                    follower.hold(reachedExitSpot[0] ? spot[0] // stop there, facing the HIVE (it coasted round without this)
                            : new Pose(now.x(), now.y(), now.heading()));
                }),
                leaveFlower(), // (out already, unless it was cut short)
                dropdownUpToLeave(), // (up already, unless something kept it down)
                // the turn may finish at the stop (it only starts with the dropdown up): shoot once it has
                Commands.conditional(() -> reachedExitSpot[0],
                        race(Commands.waitUntil(() -> Math.abs(angleError(follower.pose().heading(), spot[0].heading())) <= Math.toRadians(EXIT_SHOT_AIM_DEG)
                                && notTurning()), Commands.waitMs(EXIT_SHOT_TURN_MS)),
                        Commands.instant(() -> {})),
                Commands.waitMs(INTAKE_SETTLE_MS),
                // cut short: turn in place from where it is now (faceHive raises the dropdown first if it is down)
                turnAndShoot(balls, () -> reachedExitSpot[0] ? spot[0] : follower.pose()),
                Commands.instant(() -> { if (kept < 0) kept = 0; }), // it fired: empty, no volley on the rest of the leg
                // (fired: "exit shot done", not "empty: no volley", which reads as a skipped volley in the log and the
                // sim; held, kept > 0: the rest of the leg tries the volley again)
                shootDuringFromHere(balls, leg, noneIsEmpty, true));
    }

    /** How far (0-1) along {@code path} the robot is. */
    private double completionOn(Path path) {
        if (path == null) return 0;
        return Math.max(0, Math.min(1, path.curve.pathCompletion(AutoPaths.closestT(path, follower.pose().toVector2D()))));
    }

    /** Distance (in.) from a point to the wall in the direction {@code heading} faces (square to it). */
    private static double wallAhead(double x, double y, double heading) {
        double ux = Math.cos(heading), uy = Math.sin(heading);
        return Math.abs(ux) >= Math.abs(uy) ? (ux > 0 ? 144 - x : x) : (uy > 0 ? 144 - y : y);
    }

    private Command shootDuringFromHere(int balls, Leg leg, boolean noneIsEmpty) {
        return shootDuringFromHere(balls, leg, noneIsEmpty, false);
    }

    /** {@code afterExitShot}: comes after the exit shot ({@link #exitShot}); an empty robot is no skipped volley, and a held one shoots at the leg's end. */
    private Command shootDuringFromHere(int balls, Leg leg, boolean noneIsEmpty, boolean afterExitShot) {
        // (kept 0: the pickup since the last volley was skipped, so the plan itself says empty)
        java.util.function.BooleanSupplier empty0 = () -> parkOnly || ((noneIsEmpty || kept == 0) && planned(balls) <= 0);
        Path[] active = {null};
        double[] cap = {0};
        Command pick = Commands.instant(() -> {
            active[0] = paths.travel(leg);
            cap[0] = 0;
        });
        // Pinned: keep trying the leg for PIN_TRY_SEC; one to PARK keeps trying while AUTO lasts (PARK is points).
        boolean toPark = leg.end() == FieldPoses.PARK;
        Command go = step(leg.name(), AutoCommands.followLeg(follower, () -> active[0], () -> {
            Path p = paths.travel(leg);
            if (!Aim.aiming) Aim.startLeg(follower.pose().heading()); // turn along the new path from here
            return p;
        }, p -> active[0] = p, AutoPaths.REROUTE_IN + 4, toPark ? AutoCommands.STALL_FAR_IN : PIN_RETRY_FAR_IN,
                sec -> sec < PIN_TRY_SEC || (toPark && !PATHS_ONLY && clock.secondsLeft() > PARK_TRY_UNTIL_SEC)));
        if (toPark) go = sequential(Commands.instant(() -> headingToPark = true), go); // (PARK_IN_TIME stands back)
        // No volley on the leg itself: turn smoothly to where the next pickup starts while driving (Heading.aim).
        Command plainLeg = sequential(Commands.instant(() -> {
            Aim.startLeg(follower.pose().heading());
            // partway along it after an exit shot: turn from here (other legs turn from their start, as before)
            if (afterExitShot) Aim.releasedAt = completionOn(active[0]);
        }), go);
        Command first = sequential(Commands.waitMs(INTAKE_SETTLE_MS), turnAndShoot(balls, follower::pose), plainLeg);
        // The intake current says the robot is empty (a pickup found nothing): no aiming, no volley, just drive.
        Command empty = sequential(Commands.conditional(() -> parkOnly,
                Commands.lazy(() -> step(parkOnlyWhy + ": park, no more volleys", Commands.instant(() -> {}))),
                step(afterExitShot ? "exit shot done: on along the leg" : "empty: no volley", Commands.instant(() -> {}))), plainLeg);
        if (!SHOOT_WHILE_DRIVING) {
            // Into a FLOWER with the volley at its line-up: arrive facing the up CELL (dropdown still up, see
            // holdDropdownUp), stop, shoot, then turn to the FLOWER; the dropdown goes down once lined up.
            boolean toFlower = FACE_HIVE_BEFORE_FLOWER
                    && (leg.end() == FieldPoses.ALLIANCE_FLOWER_LINEUP || leg.end() == FieldPoses.SCORING_FLOWER_LINEUP);
            Command endLeg = !toFlower ? plainLeg : sequential(Commands.instant(() -> {
                Pose end = paths.pose(leg.end());
                double[] cell = robot.tracker.aimPoint();
                if (hive.onRaisedSide(end))
                    Aim.startLegFacingCell(follower.pose().heading(), Math.atan2(cell[1] - end.y(), cell[0] - end.x()));
                else Aim.startLeg(follower.pose().heading());
                if (afterExitShot) Aim.releasedAt = completionOn(active[0]); // partway along it: turn from here
            }), go);
            java.util.function.DoubleSupplier back = toFlower ? () -> paths.pose(leg.end()).heading() : () -> active[0].get(1).heading();
            Command turnBack = turnTo(toFlower ? "turn to the FLOWER" : "turn back", back, () -> legEndOrHere(active[0]));
            // Still holding (the volley didn't fire): the FLOWER is skipped (mustSkipPickup), so no turn to it only to
            // turn back to the HIVE for the next volley (2026-12-17: it turned FLOWER, HIVE, FLOWER, HIVE, no PARK).
            if (toFlower) turnBack = Commands.conditional(() -> kept > 0,
                    step("still holding POLLEN: no turn to the FLOWER (it is skipped)", Commands.instant(() -> {})), turnBack);
            // (after an exit shot that didn't fire: not again from the same spot, but from the leg's end, facing the
            // HIVE, as before exit shots; the same spot twice cost 6 s and the far FLOWER on the robot, 2026-12-15)
            return sequential(pick, Commands.conditional(empty0, empty, Commands.conditional(() -> !afterExitShot && hive.onRaisedSide(follower.pose()), first,
                    // A leg is done at its parametric end, a few inches short while it slows down: turn while
                    // holding the leg's end, not where the robot is, or it never gets there (PARK).
                    sequential(endLeg, Commands.waitMs(INTAKE_SETTLE_MS), turnAndShoot(balls, () -> legEndOrHere(active[0])),
                            turnBack))));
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
            double from = AutoPaths.closestT(active[0], follower.pose().toVector2D()); // the robot may be partway along
            Path capped = paths.capUntil(active[0], from, cross[0], cap[0], leg.heading);
            capOk[0] = capped != active[0];
            if (!capOk[0]) cap[0] = 0;
            active[0] = capped;
        }), Commands.conditional(() -> capOk[0], onTheMove, first)); // couldn't slow it: shoot standing first
        return sequential(pick, Commands.conditional(empty0, empty, Commands.conditional(
                () -> !hive.onRaisedSide(follower.pose()) || secondsLeftOnSide(active[0], 0, true) >= volleySeconds(),
                onTheMove,
                // Shooting a CELL that should have tipped, just out of a FLOWER: shoot standing. A slow moving volley
                // turns to aim while the leg's first part still runs by the FLOWER (sim: 32 deg off square beside the
                // alliance FLOWER, the near CELL still up). Not in the planned routines, whose times count on it.
                Commands.conditional(() -> !(tipCheckOn() && hive.tipFailed() && justLeftFlower())
                                && crossing(active[0], true)[1] / (volleySeconds() + MOVING_VOLLEY_MARGIN_SEC) >= MIN_VOLLEY_SPEED,
                        slowThenMove, first))));
    }

    /**
     * Pinned on a travel leg (another robot holds ours still, AutoCommands' stall guard): hold, then try the leg
     * again from where the robot is (AutoCommands.PIN_RETRY_MS later), for up to this many seconds since it was first
     * pinned on that leg; then give up on the leg as before. A leg to PARK keeps trying until PARK_TRY_UNTIL_SEC of
     * AUTO is left: in the sim a pinned leg to PARK used to end the auto unparked with 20 s to go.
     */
    public static double PIN_TRY_SEC = 3.0, PARK_TRY_UNTIL_SEC = 0.25;
    /**
     * Only pinned more than this (in.) short of a travel leg's end does it try the leg again; closer, it carries on
     * from there (the pickup lines up from where it is). PARK legs try again from AutoCommands.STALL_FAR_IN: only
     * about 4 in. of the robot reaches the LOADING ZONE at PARK. A robot pinned 7 in. short of the middle's top, turned
     * by the leg's heading rule, swung a corner over the middle when it tried again (sim).
     */
    public static double PIN_RETRY_FAR_IN = 10;

    /**
     * Stop-then-shoot: turn to the up CELL if the turret can't reach it from here ({@link #faceHive}, holding the
     * robot at {@code at}), then the volley. Pinned so the turn couldn't finish (the volley held: still on the CELL's
     * half, still out of reach), it waits AutoCommands.PIN_RETRY_MS and tries again, up to HELD_VOLLEY_TRIES more
     * times, while AUTO has HELD_VOLLEY_RETRY_SEC plus PARK's time check left. In the sim a robot pinned at the far
     * FLOWER otherwise held its volley there, crossed to PARK and ended AUTO with 4 POLLEN on board.
     */
    private Command turnAndShoot(int balls, java.util.function.Supplier<Pose> at) {
        Command[] c = new Command[1 + HELD_VOLLEY_TRIES];
        c[0] = sequential(faceHive(at), shootHere(balls));
        for (int k = 1; k < c.length; k++)
            c[k] = Commands.conditional(() -> kept > 0 && hive.onRaisedSide(follower.pose()) && !canShootHere()
                            && secondsLeft() >= HELD_VOLLEY_RETRY_SEC + (parkNeedsPlan != null ? needs(parkNeedsPlan) : PARK_NEEDS_SEC),
                    sequential(step("pinned: turn to shoot again", Commands.waitMs(AutoCommands.PIN_RETRY_MS)), faceHive(at), shootHere(balls)),
                    Commands.instant(() -> {}));
        return sequential(c);
    }

    public static int HELD_VOLLEY_TRIES = 2;
    public static double HELD_VOLLEY_RETRY_SEC = 2.0;

    /** Within this of a FLOWER's hold zone (in.), the robot has just left the FLOWER ({@link #justLeftFlower}). */
    public static double JUST_LEFT_FLOWER_IN = 6;

    private boolean justLeftFlower() {
        Pose p = follower.pose();
        return RobotShape.flowerGap(p.x(), p.y()) < RobotShape.FLOWER_HOLD_IN + RobotShape.FLOWER_BLEND_IN + JUST_LEFT_FLOWER_IN;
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
     * volley starts from rest (it can't spin before START); later ones find it spinning (it holds speed all auto).
     * KilowattSim test (2026-12-08): ~1.1 s, and without counting it the preload volley in the far-FLOWER routines
     * started after the robot had crossed the middle. MEASURE: time from START to "Shooter ready" in telemetry.
     */
    public static double SPIN_UP_SEC = 1.1;

    private double volleySeconds() {
        return INTAKE_SETTLE_MS / 1000 + feedSec()
                + MOVING_VOLLEY_MARGIN_SEC + spinUpSeconds() + notReadyWait();
    }

    /**
     * A shooter that doesn't read ready now (spinning, but outside its tolerance) will likely only fire after
     * FORCE_FIRE_AFTER_MS: a moving volley must allow for it, or it is still firing when the leg reaches the next
     * pickup. Only once a volley this auto has had to fire that way ({@link #forcedWaitMs}, close enough or fed anyway):
     * the preload's can't know.
     */
    private double notReadyWait() {
        if (forcedWaitMs <= 0 || !shooting() || robot.flywheel.isReady() || spinUpSeconds() > 0) return 0;
        return forcedWaitMs / 1000;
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
     * Modular autos (2026-12-17, the team: on a full battery the auto ran "significantly" better than on one that had
     * run 2-3 autos): the drive powers are brought back up to a VoltageDrive.NOMINAL_VOLTAGE battery's when the battery is
     * lower (pedro/VoltageDrive), for every path, hold and push. A battery at or above it drives exactly as before.
     * TeleOp and the non-modular auto don't use it. Off: no boost.
     */
    public static boolean DRIVE_BATTERY_BOOST = true;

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
        this.parkNeedsPlan = parkNeeds;
        modular = true; // (see the field: deeper at the far FLOWER, FAR_TUNED_SHOTS, the brake after a FLOWER)
        if (follower.drivetrain instanceof VoltageDrive) ((VoltageDrive) follower.drivetrain).setEnabled(DRIVE_BATTERY_BOOST);
        List<Command> steps = new ArrayList<>();
        steps.add(trackHive());
        steps.add(Commands.instant(() -> { if (keepIntakeOn()) robot.intake.intake(); })); // KEEP_INTAKE_ON
        Leg forward = Leg.between(FieldPoses.START, FieldPoses.TUNED_SHOT);
        if (FIRST_SHOT_TUNED && !SHOOT_WHILE_DRIVING && forward != null && (shooting() || PATHS_ONLY)) {
            steps.add(step("drive ahead to the tuned spot for the preload", Commands.instant(() -> {})));
            steps.add(shootFromTunedSpot(HiveSide.PRELOAD, forward, 0)); // (the preload needs no settling)
            steps.add(Commands.instant(() -> { if (kept < 0) kept = 0; })); // it fired: empty (no volley on the next leg)
            steps.add(planFrom(0, FieldPoses.TUNED_SHOT, 0, lastNeeds, parkNeeds, order, true));
        } else {
            steps.add(planFrom(0, FieldPoses.START, HiveSide.PRELOAD, lastNeeds, parkNeeds, order, true));
        }
        List<Command> all = new ArrayList<>();
        all.add(parkInTime(sequential(steps.toArray(new Command[0]))));
        return wrap(all);
    }

    /**
     * Whatever the plan is doing, once only the drive to PARK is left of AUTO (parkDriveSeconds from where the robot is,
     * plus PARK_IN_TIME_MARGIN_SEC), stop: holding POLLEN on the up CELL's half that would TIP the HIVE (20 points), face
     * the HIVE and shoot it from there, then PARK if there is still time; otherwise straight to PARK (5 points; out of a
     * FLOWER and dropdown up first, no more volleys), as the tuned spot's volley gives way to PARK (TUNED_PARK_SEC).
     * It never cuts a volley short (it waits for it to end), and stands back once the robot drives its leg to PARK or the
     * plan has chosen a last volley over PARK. 2026-12-17: on the robot the modular HogRider ran late after a volley
     * that didn't fire and never parked; the plan's time checks only come between pickups (sim: pinned on the way to the
     * tuned spot with the GARDEN's load, it got there with 2.6 s left, too late for the volley and for PARK). The
     * non-modular HogRider has a rule like it with a fixed time (HogRiderFixed.PARK_BY_SEC). Off: only the plan's own
     * time checks, as before. Not in PATHS ONLY.
     */
    public static boolean PARK_IN_TIME = true;
    public static double PARK_IN_TIME_MARGIN_SEC = 0.25;
    /** The rule only looks once AUTO has this little left (s): no drive to PARK takes longer (the GARDEN's ~3.5 s). */
    public static double PARK_IN_TIME_FROM_SEC = 10;
    /** Driving the leg to PARK, or the plan chose a last volley over PARK: PARK_IN_TIME stands back. */
    private boolean headingToPark = false;
    private long parkEstimateAt = 0;
    private double parkEstimate = 0;

    private Command parkInTime(Command main) {
        if (!PARK_IN_TIME || PATHS_ONLY) return main;
        boolean[] cut = {false};
        return sequential(
                race(main, Commands.waitUntil(() -> cut[0] = !headingToPark && System.nanoTime() >= volleyAimUntil
                        && secondsLeft() <= PARK_IN_TIME_FROM_SEC && secondsLeft() <= parkEstimate() + PARK_IN_TIME_MARGIN_SEC)),
                Commands.conditional(() -> cut[0], parkNow(), Commands.instant(() -> {})));
    }

    /** POLLEN the plan says is on board now: a held volley's, else a pickup's not shot yet. */
    private int onBoardByPlan() {
        return kept > 0 ? kept : unshotLoad ? HiveSide.FULL_LOAD : 0;
    }

    /** PARK_IN_TIME shoots first only if what it holds tips the HIVE (20 points); a volley that doesn't gives way to PARK (5). */
    private boolean parkRuleShoots(int n) {
        return n > 0 && hive.onRaisedSide(follower.pose()) && hive.wouldTip(n);
    }

    /** {@link #parkDriveSeconds}, worked out again at most every 0.25 s (it plans a route). */
    private double parkEstimate() {
        long now = System.nanoTime();
        if (parkEstimateAt == 0 || now - parkEstimateAt > 250_000_000L) {
            parkEstimate = parkDriveSeconds();
            parkEstimateAt = now;
        }
        return parkEstimate;
    }

    /** PARK_IN_TIME: stop what it was doing; shoot what it holds from here if it can, then PARK (see PARK_IN_TIME). */
    private Command parkNow() {
        int[] n = {0};
        // out of a FLOWER square, dropdown up, then the drawn leg to PARK nearest to where it is (re-planned from here,
        // AutoPaths.travel, when it isn't on it), no volley on the way
        Command park = sequential(Commands.instant(() -> { parkOnly = true; parkOnlyWhy = "out of time"; }),
                Commands.lazy(() -> shootDuring(0, parkLegFrom(follower.pose()), true)));
        return sequential(
                Commands.instant(() -> {
                    n[0] = parkOnly ? 0 : onBoardByPlan();
                    exitShotPath = null;
                    Aim.waitDropdown = false;
                    dropEarlyOff();
                    if (!keepIntakeOn()) robot.intake.stop(); // (KEEP_INTAKE_ON: it stays on)
                    follower.hold(follower.pose());
                }),
                Commands.lazy(() -> step(String.format(java.util.Locale.US, "%.1f s left: stop, %s", secondsLeft(),
                        parkRuleShoots(n[0]) ? "shoot the TIP from here, then PARK if there's time" : "PARK"),
                        Commands.instant(() -> {}))),
                Commands.conditional(() -> parkRuleShoots(n[0]),
                        sequential(Commands.instant(() -> headingToPark = true), leaveFlower(), dropdownUpToLeave(),
                                faceHive(), Commands.lazy(() -> shootHere(n[0])),
                                Commands.conditional(() -> secondsLeft() >= parkDriveSeconds(),
                                        step("time left after the volley: park", park), Commands.instant(() -> {}))),
                        park));
    }

    /** The drawn leg to PARK (not through the middle) whose start is nearest {@code field} (field coordinates). */
    private Leg parkLegFrom(Pose field) {
        Pose red = paths.alliance.fromRed(field); // (the alliance turn is its own inverse)
        Leg best = Leg.SCORING_FLOWER_TO_PARK;
        double bestD = Double.POSITIVE_INFINITY;
        for (Leg l : Leg.values()) {
            if (l.end() != FieldPoses.PARK || l.name().contains("MIDDLE")) continue;
            double d = red.distance(l.points()[0]);
            if (d < bestD) { best = l; bestD = d; }
        }
        return best;
    }

    /**
     * Modular autos, stop-then-shoot: every load for the far CELL is shot from FieldPoses.FAR_TUNED_SHOT, the tuned spot
     * turned over to the far side (36 in. from the far CELL, facing it), as the preload and the last near-CELL load are
     * from FieldPoses.TUNED_SHOT (2026-12-17, the team: "on the second shots shoot from the same position you shoot the
     * first ones from, just on the other side"). After a pickup the robot backs out, drives there (Leg *_TO_FAR_TUNED_SHOT),
     * stops on the spot (ontoSpot), shoots, then drives on (Leg FAR_TUNED_SHOT_TO_*). Off: from where the leg allows, as
     * before (the exit shot). The volley there is cut off once FAR_TUNED_PARK_SEC of AUTO are left (the drive to PARK
     * from there: Leg FAR_TUNED_SHOT_TO_PARK, ~1.4 s planned).
     * OFF since 2026-12-17 (the team, after trying it: back to shooting the first FLOWER's load on the way to the far
     * FLOWER, as before). The legs and the spot stay for turning it back on.
     */
    public static boolean FAR_TUNED_SHOTS = false;
    public static double FAR_TUNED_PARK_SEC = 3.0;
    /**
     * Off: a far-CELL load on the way to the GARDEN (HogRider's far FLOWER load) is shot from where the leg allows, as
     * before (the exit shot, on the way), not from FAR_TUNED_SHOT. From there HogRider reached the GARDEN 2.2 s later
     * (sim), too late for the last volley from TUNED_SHOT: it shot that one from the GARDEN's corner, 72 in. out, a shot
     * the team called impossible. On: the far spot there too.
     */
    public static boolean FAR_TUNED_SHOT_BEFORE_GARDEN = false;

    /**
     * ON (2026-12-17, the team: "the only thing I want changed is the second shooting position, to the 36 in. spot on
     * the other side"): the SECOND volley only, the first pickup's load (HogRider: the alliance FLOWER's), is shot from
     * FieldPoses.FAR_TUNED_SHOT on the way to the next pickup, as FAR_TUNED_SHOTS would; every other volley stays where
     * it was (the preload from TUNED_SHOT; the far FLOWER's load backing out of it, then PARK). Only with time for the
     * detour: at least SECOND_VOLLEY_FAR_EXTRA_SEC spare over what the plan still needs after that pickup (restAfter);
     * else the second volley goes from where the leg allows, exactly as with this off. Off: as before.
     */
    public static boolean SECOND_VOLLEY_FAR_TUNED = true;
    /**
     * Spare time the far spot needs (s): from the alliance FLOWER to PARK it takes 13.5 s instead of 12.3 (sim), and
     * the plan counts 12 (restAfter), so 1.5 s plus ~1 s for a slower robot. With 1.5, a 9 s start delay took the
     * detour and missed PARK (sim); with 2.5 the far spot is used up to an 8 s start delay, and from 8.5 s it shoots on
     * the way exactly as before.
     */
    public static double SECOND_VOLLEY_FAR_EXTRA_SEC = 2.5;

    /** A volley for the far CELL is due ({@code onBoard} planned) and {@code allowed}: shoot it from FAR_TUNED_SHOT. */
    private boolean farSpotDue(int onBoard, boolean allowed) {
        return allowed && modular && !SHOOT_WHILE_DRIVING && (shooting() || PATHS_ONLY) && !parkOnly
                && planned(onBoard) > 0 && hive.canShootFrom(paths.pose(FieldPoses.FAR_TUNED_SHOT));
    }

    /** SECOND_VOLLEY_FAR_TUNED: the volley on the way to pickup {@code i} is the second, with time for the detour. */
    private boolean secondVolleyAtFarSpot(int i) {
        if (!SECOND_VOLLEY_FAR_TUNED || i != 1) return false;
        if (PATHS_ONLY || restAfter == null || restAfter.length == 0) return true;
        return spareMs(0) / 1000 >= SECOND_VOLLEY_FAR_EXTRA_SEC + failedTipExtra() + forcedExtra();
    }

    /**
     * On (stop-then-shoot): before anything else, drive straight ahead from the start to FieldPoses.TUNED_SHOT (13.8
     * in., facing the far wall) and shoot the preload there, where the turret is a shot-table row's distance from the
     * near CELL, then go on to the first pickup from there. From the wall (58 in. out, between the table's 44 and 60
     * in. rows) the preload wasn't accurate (2026-12-15). The flywheel spins up on the way, so it costs little; a
     * volley that doesn't fire is carried as any held volley is. Off: the preload goes from the start, as before.
     * Shooting on the move: always from the start.
     */
    public static boolean FIRST_SHOT_TUNED = true;

    /**
     * The plan from pickup {@code i} on, the robot at {@code at} with {@code onBoard} (planned): drive to the pickup
     * shooting what's on board, take it, and so on, then PARK. Before every leg after the first, the HIVE tip check
     * ({@link #tipChecked}) may take over.
     */
    private Command planFrom(int i, Pose at, int onBoard, double[] lastNeeds, double[] parkNeeds, Pickup[] order,
                             boolean mayRetry) {
        if (i == order.length) return tipChecked(at, onBoard, order, i,
                sequential(toPark(at, onBoard, parkNeeds), afterPark(new ArrayList<>())));
        Pickup p = order[i];
        Command pickup = sequential(Commands.instant(() -> { kept = -1; pickupIndex = i; taken.add(p); pickupSkipped = false; }),
                pickupStarts(p), p.take(this), cameraCleanup(p, i), // camera grabs floor balls
                pickupDone(p));
        Command skip = step("skip " + p.label + ": still holding POLLEN a volley didn't shoot",
                Commands.instant(() -> { skippedAt = p.exit; dropEarlyOff(); }));
        // Holding POLLEN it couldn't shoot here (the up CELL out of reach: the HIVE didn't tip): shoot it from the tuned
        // spot and take this pickup after all, instead of skipping it (see retryTip).
        Leg backToShoot = Leg.between(p.exit, FieldPoses.TUNED_SHOT);
        if (mayRetry && backToShoot != null)
            skip = Commands.conditional(() -> shouldRetryTip(p), sequential(Commands.instant(this::dropEarlyOff),
                    retryTip(backToShoot, onBoard, i, lastNeeds, parkNeeds, order)), skip);
        Command piece = sequential(dropEarlyFor(p), shootDuring(onBoard, travel(at, p.entry)),
                Commands.conditional(() -> mustSkipPickup(p), skip, pickup));
        // A load for the far CELL: shoot it from the far tuned spot first (FAR_TUNED_SHOTS), then on to the pickup.
        Leg toFar = Leg.between(at, FieldPoses.FAR_TUNED_SHOT), fromFar = Leg.between(FieldPoses.FAR_TUNED_SHOT, p.entry);
        if (toFar != null && fromFar != null && (p != Pickup.GDN || FAR_TUNED_SHOT_BEFORE_GARDEN)) {
            Command viaFar = sequential(shootFromTunedSpot(onBoard, toFar, 0, FAR_TUNED_PARK_SEC), // (no settle: it drove there)
                    Commands.instant(() -> { if (kept < 0) kept = 0; }), // it fired: empty (no volley on the next leg)
                    dropEarlyFor(p), shootDuring(onBoard, fromFar), // (a volley it held is tried again on the way)
                    Commands.conditional(() -> mustSkipPickup(p), skip, pickup));
            piece = Commands.conditional(() -> farSpotDue(onBoard, FAR_TUNED_SHOTS || secondVolleyAtFarSpot(i)), viaFar, piece);
        }
        Command main;
        if (i == order.length - 1 && order.length > 1 && lastNeeds != null) {
            main = Commands.conditional(() -> PATHS_ONLY || clock.secondsLeft() >= lastNeeds(lastNeeds) + failedTipExtra() + forcedExtra(),
                    sequential(piece, tipChecked(p.exit, p.load, order, i + 1,
                            sequential(toPark(p.exit, p.load, parkNeeds), afterPark(new ArrayList<>())))),
                    toPark(at, onBoard, parkNeeds));
        } else {
            main = sequential(piece, planFrom(i + 1, p.exit, p.load, lastNeeds, parkNeeds, order, mayRetry));
        }
        // Before the leg: the camera already says the HIVE didn't tip, and neither here nor this pickup can reach the
        // up CELL: shoot from the tuned spot first rather than carry the load to a pickup it then has to skip.
        Leg firstToShoot = i > 0 && mayRetry ? Leg.between(at, FieldPoses.TUNED_SHOT) : null;
        if (firstToShoot != null) {
            int held = onBoard;
            main = Commands.conditional(() -> !SHOOT_WHILE_DRIVING && holds(held) && shouldRetryTip(p),
                    retryTip(firstToShoot, held, i, lastNeeds, parkNeeds, order), main);
        }
        // the preload's leg comes first: no volley before it to check
        return i == 0 ? main : tipChecked(at, onBoard, order, i, main);
    }

    /**
     * After a pickup: it brought its load (planned), unless it was skipped ({@link #ifLinedUp}): then the plan knows
     * the robot is as empty as before it (kept 0: the next leg has no volley to shoot).
     */
    private Command pickupDone(Pickup p) {
        return Commands.instant(() -> {
            skippedAt = null;
            if (pickupSkipped) kept = 0;
            else if (p.load > 0) unshotLoad = true;
        });
    }

    /**
     * The last pickup's time check after a TIP that didn't happen: the plan's times assume the load goes to the other
     * CELL on the way, but now it's shot at the one still up first (often standing, before leaving its half) and the
     * leg starts from facing the HIVE. In the sim that cost 2-3 s, and without this a 15 s start delay lost PARK.
     */
    public static double FAILED_TIP_EXTRA_SEC = 3.0;

    /**
     * The last pickup's time check once a volley this auto has had to fire "close enough" (FORCE_FIRE_AFTER_MS, a
     * shooter that doesn't read ready): the two volleys still to come (on the way to the last pickup, and its own)
     * will likely wait as long. Sim, flywheel 3% slow: HogRider took the GARDEN with 12.3 s left for its 12 and ended
     * 95 in. from PARK; now it skips the GARDEN and parks.
     */
    private double forcedExtra() {
        return forcedWaitMs > 0 && shooting() ? 2 * forcedWaitMs / 1000 : 0;
    }

    private double failedTipExtra() {
        return tipCheckOn() && hive.tipFailed() ? FAILED_TIP_EXTRA_SEC : 0;
    }

    /** {@link #CHECK_TIPS} and shooting for real. */
    private static boolean tipCheckOn() {
        return CHECK_TIPS && CAMERA_SETS_RAISED && shooting();
    }

    /**
     * HIVE tip check, before the leg from {@code at} (holding {@code onBoard}): if the camera has seen that the last
     * expected TIP didn't happen and the plan wouldn't get POLLEN into that CELL next ({@link #needsRefill}),
     * {@link #next} takes over from {@code planned}. It doesn't wait for an answer that isn't in: from a pickup the
     * camera mostly can't see the HIVE (at a FLOWER or the GARDEN the HIVE is behind the robot, out of the turret's
     * reach), so it would only lose time; an answer that comes later counts at once for where the volleys go
     * ({@link #canShootHere} uses the up CELL), and here at the next leg.
     */
    private Command tipChecked(Pose at, int onBoard, Pickup[] order, int next, Command planned) {
        if (!tipCheckOn()) return planned;
        List<Pickup> remaining = new ArrayList<>(java.util.Arrays.asList(order).subList(next, order.length));
        Pose dest = remaining.isEmpty() ? FieldPoses.PARK : remaining.get(0).entry;
        return sequential(waitForTipAnswer(),
                Commands.conditional(() -> needsRefill(onBoard, dest),
                        next(at, onBoard, false, false, remaining), planned));
    }

    /**
     * A quick pickup after a TIP volley (the GARDEN): the camera's answer may be a moment away. Wait for it, at most
     * until TIP_SETTLE_SEC + TIP_ANSWER_SEC after the volley (HiveTracker.tipAnswerDue), where the robot is (still in
     * the pickup). Usually it's in already and this costs nothing. In the sim a GARDEN pickup ended 0.14 s before the
     * answer, and the robot carried its load to the other half, where it couldn't shoot it.
     */
    private Command waitForTipAnswer() {
        return Commands.conditional(hive::tipAnswerDue,
                step("tip check: waiting for the camera", Commands.waitUntil(() -> !hive.tipAnswerDue())),
                Commands.instant(() -> {}));
    }

    /**
     * True if the up CELL is one that should already have tipped (camera) and going on to {@code dest} (red side) with
     * {@code onBoard} (planned) wouldn't put POLLEN into it: the robot is empty, or neither it nor {@code dest} is on
     * that CELL's half. A robot holding POLLEN on the way to that half needs no refill: the next volley goes into the
     * CELL that's still up ({@link #shootDuring} aims at the raised CELL), and the next check says if it tipped then.
     */
    private boolean needsRefill(int onBoard, Pose dest) {
        if (!hive.tipFailed()) return false;
        return !holds(onBoard) || !(hive.onRaisedSide(follower.pose()) || hive.onRaisedSide(paths.pose(dest)));
    }

    /**
     * True if the robot may hold POLLEN: the count says so, or the plan does ({@code onBoard}, or what a held volley
     * kept). The tip check takes the larger: with the intake current reading 0 (a sensor fault) right after a FLOWER,
     * believing the count sent a full robot to the next pickup in the sim (G407, a 5th POLLEN).
     */
    private boolean holds(int onBoard) {
        return onBoard() > 0 || planned(onBoard) > 0;
    }

    /**
     * After a TIP that didn't happen, decided step by step from where the robot is: when the up CELL still needs
     * POLLEN the plan won't bring it ({@link #needsRefill}), refill from the nearest pickup not used yet on its half
     * ({@link #refillPickup}), shooting what's on board into it on the way, if AUTO has time for it. Otherwise the
     * plan's pickups not taken yet ({@code remaining}, in order) while time allows, then PARK, checking again after
     * each pickup. {@code at} = the pickup end (or START, PARK) the robot is at, for the drawn legs; from anywhere
     * else the legs are re-planned ({@link AutoPaths#travel}). {@code sure} = {@code onBoard} 0 is certain (a volley
     * fired since): no volley on the next leg. {@code leftPark} = the robot left PARK for this: it goes back to PARK
     * at the end whatever the clock says.
     */
    private Command next(Pose at, int onBoard, boolean sure, boolean leftPark, List<Pickup> remaining) {
        return Commands.lazy(() -> {
            // the plan's next pickup not taken yet that a drawn leg goes to from here (Router found no clear curve
            // for far FLOWER > GARDEN and middle > far FLOWER: one left out now comes later, from another pickup)
            int k = 0;
            while (k < remaining.size() && (taken.contains(remaining.get(k)) || legTo(at, remaining.get(k).entry) == null)) k++;
            Pickup r = k < remaining.size() ? remaining.get(k) : null;
            // (not when the plan says POLLEN came aboard, no volley has fired since, and the current says empty)
            if (needsRefill(onBoard, r == null ? FieldPoses.PARK : r.entry)) {
                Pickup q = refillPickup(at, onBoard);
                if (q != null) {
                    refills++;
                    List<Pickup> rest = new ArrayList<>(remaining);
                    rest.remove(q);
                    return sequential(step("tip check: the HIVE didn't tip, refill at the " + q.label, Commands.instant(() -> {})),
                            offMiddle(), goTake(at, onBoard, sure, q), waitForTipAnswer(), next(q.exit, q.load, false, leftPark || at == FieldPoses.PARK, rest));
                }
                // Full, on the other half, nothing left to take on the CELL's half: go back there just to shoot it
                // (to where a pickup there starts), then carry on from that pickup's end.
                Pickup s = holds(onBoard) ? shootingTrip(at) : null;
                if (s != null && secondsLeft() >= tripSeconds(at, s, onBoard, false)) {
                    return sequential(step("tip check: the HIVE didn't tip, back to shoot it from the " + s.label, Commands.instant(() -> {})),
                            offMiddle(), shootDuring(onBoard, legTo(at, s.entry)), waitForTipAnswer(),
                            next(s.exit, 0, true, leftPark || at == FieldPoses.PARK, remaining));
                }
            }
            if (at == FieldPoses.PARK) return Commands.instant(() -> {}); // parked, nothing worth leaving for
            if (r == null || secondsLeft() < tripSeconds(at, r, onBoard, true))
                // having left PARK, go back to it whatever the clock says (no shooting from where it is instead)
                return leftPark ? toPark(at, onBoard, null, sure)
                        : sequential(toPark(at, onBoard, parkNeedsPlan, sure), afterPark(remaining));
            List<Pickup> rest = new ArrayList<>(remaining);
            rest.remove(r);
            return sequential(goTake(at, onBoard, sure, r), waitForTipAnswer(), next(r.exit, r.load, false, leftPark, rest));
        });
    }

    /**
     * Parked with AUTO time to spare and the up CELL one that should have tipped (the camera's answer came late, or
     * the last volley missed): leave PARK to shoot it again ({@link #next}: refill or a trip to shoot what's on board,
     * if there's time for that and PARK again), then park again. Only from PARK itself (the PARK_TO_ legs).
     */
    private Command afterPark(List<Pickup> remaining) {
        if (!tipCheckOn()) return Commands.instant(() -> {});
        return Commands.conditional(() -> hive.tipFailed() && follower.pose().distance(paths.pose(FieldPoses.PARK)) < PARKED_IN,
                next(FieldPoses.PARK, 0, true, false, remaining), Commands.instant(() -> {}));
    }

    /** Within this of PARK (in.) the robot counts as parked, for {@link #afterPark}. */
    public static double PARKED_IN = 4;

    /**
     * Drawn legs no routine drives, that the sim showed unsafe: the tip check's detours don't use them. The alliance
     * FLOWER > GARDEN leg turns along the audience wall too late and hits it at ~31 in/s (sim, 2026-12-12).
     */
    private static final java.util.EnumSet<Leg> UNSAFE_LEGS = java.util.EnumSet.of(Leg.ALLIANCE_FLOWER_TO_GARDEN);

    /**
     * The leg the tip check's detours drive from {@code at} (a pickup end, START or PARK, red side) to {@code to}: the
     * drawn one, unless it's in UNSAFE_LEGS; null = don't go there. If the robot isn't at {@code at} (it skipped the
     * pickup because a volley didn't fire, and stands where the pickup starts), no drawn leg starts where it is: any
     * leg to {@code to}, which AutoPaths.travel re-plans from where the robot is, but never to the GARDEN, whose
     * start is against the audience wall (a re-planned leg ran into it at 23 in/s in the sim).
     */
    /**
     * The exit of a pickup the plan skipped (held POLLEN a volley didn't shoot): the plan carries on "from" there, but
     * the robot never went in. It stands at the line-up, still aimed at the HIVE, so {@link #legTo} re-plans from
     * where it is instead of the drawn leg, which starts inside the FLOWER and pulled it back in while it turned (sim,
     * the 1.0 s feed, a late tip answer: 60-118 deg turned beside a FLOWER). Cleared once a pickup is taken.
     */
    private Pose skippedAt = null;

    private Leg legTo(Pose at, Pose to) {
        if (at != skippedAt && follower.pose().distance(paths.pose(at)) <= AT_IN) {
            Leg leg = Leg.between(at, to);
            return leg == null || UNSAFE_LEGS.contains(leg) ? null : leg;
        }
        return to == FieldPoses.GARDEN_LINEUP ? null : Leg.between(FieldPoses.START, to);
    }

    /** The robot is "at" a pickup end for {@link #legTo} within this (in.). */
    public static double AT_IN = 12;

    /**
     * Drive from {@code at} (a pickup end or START: the drawn leg; re-planned if the robot isn't on it) to {@code q},
     * shooting what's on board on the way (into the up CELL, from its half), then take it.
     */
    private Command goTake(Pose at, int onBoard, boolean sure, Pickup q) {
        Leg leg = legTo(at, q.entry);
        Command pickup = sequential(Commands.instant(() -> { kept = -1; pickupIndex = -1; pickupSkipped = false; }), pickupStarts(q), q.take(this),
                cameraCleanup(q, Integer.MAX_VALUE), pickupDone(q));
        return sequential(Commands.instant(() -> taken.add(q)), dropEarlyFor(q), shootDuring(onBoard, leg, sure),
                Commands.conditional(() -> mustSkipPickup(q),
                        step("skip " + q.label + ": still holding POLLEN a volley didn't shoot", Commands.instant(this::dropEarlyOff)), pickup));
    }

    /**
     * Where to refill for the up CELL: the quickest to reach of the pickups not used yet on its half (start side:
     * alliance FLOWER, GARDEN; far side: far FLOWER), if a drawn leg goes there from {@code at} and AUTO has time for
     * the trip, the pickup, the volley and PARK. Null if none. Never the middle sweep (the team, 2026-12-16).
     */
    private Pickup refillPickup(Pose at, int onBoard) {
        boolean near = hive.upCellOnNearSide();
        Pickup[] side = near ? new Pickup[] {Pickup.AF, Pickup.GDN} : new Pickup[] {Pickup.SF};
        Pickup best = null;
        double bestSec = Double.POSITIVE_INFINITY;
        for (Pickup q : side) {
            if (taken.contains(q) || legTo(at, q.entry) == null) continue;
            double sec = tripSeconds(at, q, onBoard, true);
            if (sec < bestSec) { best = q; bestSec = sec; }
        }
        return best != null && secondsLeft() >= bestSec ? best : null;
    }

    /**
     * Where a full robot on the wrong half can go to shoot the up CELL when no pickup there is left: the start of
     * the alliance FLOWER or GARDEN (ours) or the far FLOWER (far), taken already or not, by a drawn leg from
     * {@code at}. Null if none.
     */
    private Pickup shootingTrip(Pose at) {
        Pickup[] side = hive.upCellOnNearSide() ? new Pickup[] {Pickup.AF, Pickup.GDN} : new Pickup[] {Pickup.SF};
        for (Pickup s : side) if (s.exit != at && legTo(at, s.entry) != null) return s;
        return null;
    }

    /** AUTO seconds left (the match clock; PATHS ONLY never runs out). */
    private double secondsLeft() {
        return PATHS_ONLY ? Double.POSITIVE_INFINITY : clock.secondsLeft();
    }

    /**
     * Rough seconds to go from here to {@code q} (shooting {@code onBoard} on the way), take it ({@code take}), and
     * still shoot and PARK after it: Router's drive estimate, TAKE_*_SEC, a standing volley if stop-then-shoot, the
     * routine's PARK check, REFILL_MARGIN_SEC.
     */
    private double tripSeconds(Pose at, Pickup q, int onBoard, boolean take) {
        Pose here = paths.alliance.fromRed(follower.pose()); // red side (the alliance turn is its own inverse)
        double speed = Math.min(40, follower.velocity().toVector2D().magnitude());
        double drive = Router.seconds(Router.route(here, Double.NaN, q.entry, q.approachDeg, speed, false), speed);
        if (Double.isInfinite(drive)) drive = here.distance(q.entry) / 30; // no clear curve found: a slow straight-line guess
        // Router's model is quick: in the sim a leg plus lining up took up to twice its estimate (PARK > alliance
        // FLOWER: 1.5 s estimated, 2.9 s driven)
        drive = drive * DRIVE_ESTIMATE_SCALE + DRIVE_ESTIMATE_ADD_SEC;
        double leave = at == FieldPoses.PARK ? PARK_LEAVE_MARGIN_SEC : 0; // parked already: worth more than a maybe
        double pickup = !take ? 0 : q == Pickup.MID ? TAKE_MIDDLE_SEC : q == Pickup.GDN ? TAKE_GARDEN_SEC : TAKE_FLOWER_SEC;
        double volley = !SHOOT_WHILE_DRIVING && onBoard > 0 ? STANDING_VOLLEY_SEC + feedSec() : 0;
        double park = parkNeedsPlan != null ? needs(parkNeedsPlan) : PARK_NEEDS_SEC;
        return drive + pickup + volley + park + REFILL_MARGIN_SEC + leave;
    }

    /** Refill trips after a TIP that didn't happen, so far. */
    public int refills() {
        return refills;
    }

    /**
     * The routine's steps, with the flywheel kept at the up CELL's speed the whole time (no volley waits for it to spin
     * up; there is no idle speed any more, 2026-12-15), then finish.
     */
    Command wrap(List<Command> steps) {
        Command main = sequential(steps.toArray(new Command[0]));
        // (modular: spinForShot, the measured distance unless a tuned-spot volley sets its row; non-modular as before)
        if (shooting()) main = Groups.deadline(main, modular ? spinForShot() : FlywheelCommands.spinForTarget(robot.flywheel, robot.turret));
        return sequential(main, finish());
    }

    /**
     * Shoot what's on board while driving to PARK; if AUTO is nearly over, shoot from here instead, if the robot is on
     * the raised CELL's half with something to shoot. If it isn't, there's no volley to save time for: head for PARK
     * anyway (it may still get there, and it shoots on the way if it can).
     */
    private Command toPark(Pose from, int balls, double[] parkNeeds) {
        return toPark(from, balls, parkNeeds, false);
    }

    /** {@code noneIsEmpty}: see {@link #shootDuring(int, Leg, boolean)}. */
    private Command toPark(Pose from, int balls, double[] parkNeeds, boolean noneIsEmpty) {
        Command go = shootDuring(balls, travel(from, FieldPoses.PARK), noneIsEmpty);
        Leg there = TUNED_LAST_SHOT ? Leg.between(from, FieldPoses.TUNED_SHOT) : null;
        if (there != null) // the last volley from the tuned spot when it's for the near CELL (else as before)
            go = Commands.conditional(() -> shooting() && planned(balls) > 0
                    && hive.canShootFrom(paths.pose(FieldPoses.TUNED_SHOT)), tunedShot(balls, there), go);
        Leg far = Leg.between(from, FieldPoses.FAR_TUNED_SHOT);
        if (far != null && Leg.between(FieldPoses.FAR_TUNED_SHOT, FieldPoses.PARK) != null) // ...and for the far CELL (FAR_TUNED_SHOTS)
            go = Commands.conditional(() -> farSpotDue(balls, FAR_TUNED_SHOTS), sequential(
                    shootFromTunedSpot(balls, far, 0, FAR_TUNED_PARK_SEC),
                    Commands.instant(() -> { parkOnly = true; parkOnlyWhy = "far tuned shot done"; }),
                    toPark(FieldPoses.FAR_TUNED_SHOT, 0, null, true)), go);
        if (parkNeeds == null) return go;
        // After that volley, still drive to PARK if the drive fits in what is left: the check above counts a volley
        // on the way as well, so a robot running a little late (pinned for 2 s just after the alliance FLOWER, sim)
        // shot from the GARDEN with 5.7 s left and stood there to the end, missing PARK (5 points).
        Command parkAfter = Commands.conditional(() -> !PATHS_ONLY && secondsLeft() >= parkDriveSeconds(),
                step("time left after the volley: park", shootDuring(0, travel(from, FieldPoses.PARK), true)),
                Commands.instant(() -> {}));
        Command shootHereInstead = Commands.conditional(() -> hive.onRaisedSide(follower.pose()),
                // (the plan chose this volley over PARK: PARK_IN_TIME stands back)
                sequential(Commands.instant(() -> headingToPark = true), faceHive(), shootHere(balls), parkAfter),
                step("no volley from here: park anyway", go));
        return ifTimeLeft(needs(parkNeeds), go, shootHereInstead);
    }

    /** Rough seconds to drive from here to PARK: Router's estimate, scaled like {@link #tripSeconds}. */
    private double parkDriveSeconds() {
        Pose here = paths.alliance.fromRed(follower.pose()); // red side (the alliance turn is its own inverse)
        double speed = Math.min(40, follower.velocity().toVector2D().magnitude());
        double drive = Router.seconds(Router.route(here, Double.NaN, FieldPoses.PARK, Double.NaN, speed, false), speed);
        if (Double.isInfinite(drive) || Double.isNaN(drive)) drive = here.distance(FieldPoses.PARK) / 30;
        return drive * DRIVE_ESTIMATE_SCALE + DRIVE_ESTIMATE_ADD_SEC;
    }

    /**
     * Drive to FieldPoses.TUNED_SHOT without shooting on the way, face the HIVE, shoot what's on board, then park
     * (a volley that didn't fire is tried again there first, as any leg to PARK does).
     */
    private Command tunedShot(int balls, Leg there) {
        return sequential(shootFromTunedSpot(balls, there), Commands.instant(() -> parkOnly = true),
                toPark(FieldPoses.TUNED_SHOT, 0, null, true));
    }

    /**
     * Drive {@code there} (ends at the tuned spot) with no volley on the way, its last TUNED_SLOW_IN in. at up to
     * TUNED_SLOW_SPEED in/s, then let it stop (no drive power: the motors brake) and wait until it has been still for
     * TUNED_STILL_MS (under TUNED_STOP_SPEED in/s; at most TUNED_STOP_MS), hold that spot, then face the HIVE and
     * shoot. (Holding where the drive ended instead, it rolled 1.4 in. on and Pedro's hold took 1 s to pull it back.) The spot is only worth it if the robot shoots from it standing:
     * the 13.8 in. from the start at full speed ran 4.6 in. past it and the volley went while it rolled back at 16 in/s
     * (sim, 2026-12-15). Now it stops 1-2 in. past it (sim), and shoots from there: the shot table goes by the real
     * distance, the point is the robot standing near a row it was tuned at, not pulled back onto it while it shoots.
     */
    public static double TUNED_SLOW_IN = 10, TUNED_SLOW_SPEED = 15, TUNED_STOP_SPEED = 2, TUNED_STILL_MS = 100, TUNED_STOP_MS = 1000;
    // (2026-12-16, "speed it up": the preload fires 1.23 s after START instead of 1.36, the flywheel's spin-up being
    // most of that (full speed in fired at 1.22 s but 4.4 in. past the spot); no intake settle for the preload)

    private Command shootFromTunedSpot(int balls, Leg there) {
        return shootFromTunedSpot(balls, there, INTAKE_SETTLE_MS);
    }

    private Command shootFromTunedSpot(int balls, Leg there, double settleMs) {
        return shootFromTunedSpot(balls, there, settleMs, TUNED_PARK_SEC);
    }

    /**
     * Stopped more than TUNED_AT_IN from the tuned spot (rolled past it, or short of it), the robot drives onto it
     * (its own position control, at most TUNED_FIX_POWER, heading kept) until within TUNED_AT_IN / 2 and still, at
     * most TUNED_FIX_MS. The spot is a shot-table row's distance from the CELL; shooting 1-2 in. off it made the
     * volley a blend of two rows (2026-12-16: "go to the tuned 36 in position"). Pedro's hold pulled back 1.4 in. in
     * 1 s (sim); this does it in about 0.4 s, while the flywheel is still spinning up. 0 = off.
     */
    public static double TUNED_AT_IN = 1.0, TUNED_FIX_POWER = 0.3, TUNED_FIX_K = 0.35, TUNED_FIX_D = 0.05, TUNED_FIX_MS = 800;

    Command ontoSpot(Pose spot) {
        return ontoSpot(spot, false, false);
    }

    /**
     * {@code turnToo}: also onto the spot's heading when more than TUNED_AT_DEG off it (the far tuned spot: the 180 deg
     * turn from the far FLOWER coasted on to 280-290 deg, sim). {@code quick}: the modular autos' gains, SPOT_FIX_POWER /
     * SPOT_FIX_K (with TUNED_FIX_POWER / K, 0.3 / 0.35, putting the robot back 2.6 in. took 1.0 s at the last volley's
     * spot, sim, and HogRider then had no time left for that volley). The non-modular HogRider only uses the plain one.
     */
    public static double TUNED_AT_DEG = 4;
    public static double SPOT_FIX_POWER = 0.45, SPOT_FIX_K = 0.6, SPOT_FIX_D = 0.08;

    private Command ontoSpot(Pose spot, boolean turnToo, boolean quick) {
        if (quick && SPOT_EXACT) return ontoSpotExact(spot, turnToo); // (modular, SPOT_EXACT)
        double maxPower = quick ? SPOT_FIX_POWER : TUNED_FIX_POWER, k = quick ? SPOT_FIX_K : TUNED_FIX_K, kd = quick ? SPOT_FIX_D : TUNED_FIX_D;
        double[] h = {0};
        java.util.function.DoubleSupplier headingOff = () -> turnToo ? Math.toDegrees(Math.abs(angleError(follower.pose().heading(), spot.heading()))) : 0;
        return Commands.conditional(() -> TUNED_AT_IN > 0 && (follower.pose().distance(spot) > TUNED_AT_IN || headingOff.getAsDouble() > TUNED_AT_DEG),
                step("onto the tuned spot", sequential(
                        Commands.instant(() -> h[0] = turnToo ? spot.heading() : follower.pose().heading()),
                        race(Commands.infinite(() -> {
                                    Pose p = follower.pose();
                                    double dx = spot.x() - p.x(), dy = spot.y() - p.y(), d = Math.hypot(dx, dy);
                                    com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
                                    double toward = d < 1e-6 ? 0 : (v.x() * dx + v.y() * dy) / d; // + = closing in
                                    double power = Math.max(0, Math.min(maxPower, k * d - kd * toward));
                                    double ux = d < 1e-6 ? 0 : dx / d, uy = d < 1e-6 ? 0 : dy / d, th = p.heading();
                                    double fwd = power * (ux * Math.cos(th) + uy * Math.sin(th));
                                    double left = power * (-ux * Math.sin(th) + uy * Math.cos(th)); // + = left, as Pedro's
                                    double turn = Math.max(-FLOWER_PUSH_TURN_MAX, Math.min(FLOWER_PUSH_TURN_MAX,
                                            FLOWER_PUSH_TURN_K * angleError(th, h[0])));
                                    follower.manual(fwd, left, turn);
                                }),
                                Commands.waitUntil(() -> follower.pose().distance(spot) <= TUNED_AT_IN / 2
                                        && headingOff.getAsDouble() <= TUNED_AT_DEG / 2
                                        && follower.velocity().toVector2D().magnitude() <= TUNED_STOP_SPEED),
                                Commands.waitMs(TUNED_FIX_MS)))),
                Commands.instant(() -> {}));
    }

    /**
     * SPOT_EXACT's way onto a tuned spot: a PD on the whole position error (SPOT_FIX_K), damped in every direction
     * (SPOT_EXACT_D; the old one damped only the speed toward the spot, so it wandered round it), at most SPOT_FIX_POWER, at least
     * SPOT_MIN_POWER while it still has to move and has nearly stopped (static friction), braking once within SPOT_AT_IN;
     * done once within SPOT_AT_IN, under SPOT_STILL_SPEED and (the far spot) its heading within TUNED_AT_DEG / 2, at
     * most SPOT_FIX_MS.
     */
    private Command ontoSpotExact(Pose spot, boolean turnToo) {
        double[] h = {0};
        java.util.function.DoubleSupplier headingOff = () -> turnToo ? Math.toDegrees(Math.abs(angleError(follower.pose().heading(), spot.heading()))) : 0;
        java.util.function.BooleanSupplier there = () -> follower.pose().distance(spot) <= SPOT_AT_IN
                && headingOff.getAsDouble() <= TUNED_AT_DEG / 2 && follower.velocity().toVector2D().magnitude() <= SPOT_STILL_SPEED;
        return Commands.conditional(() -> !there.getAsBoolean(),
                step("onto the tuned spot", sequential(
                        Commands.instant(() -> h[0] = turnToo ? spot.heading() : follower.pose().heading()),
                        race(Commands.infinite(() -> {
                                    Pose p = follower.pose();
                                    double ex = spot.x() - p.x(), ey = spot.y() - p.y(), d = Math.hypot(ex, ey);
                                    com.pedropathing.math.Vector2D v = follower.velocity().toVector2D();
                                    double cx = SPOT_FIX_K * ex - SPOT_EXACT_D * v.x(), cy = SPOT_FIX_K * ey - SPOT_EXACT_D * v.y();
                                    double c = Math.hypot(cx, cy);
                                    if (d <= SPOT_AT_IN) cx = cy = c = 0; // there: no drive (the wheels brake)
                                    else if (c > SPOT_FIX_POWER) { cx *= SPOT_FIX_POWER / c; cy *= SPOT_FIX_POWER / c; }
                                    else if (c < SPOT_MIN_POWER && v.magnitude() < SPOT_STILL_SPEED) { // not left to static friction
                                        cx = SPOT_MIN_POWER * ex / d; cy = SPOT_MIN_POWER * ey / d; }
                                    double th = p.heading();
                                    double fwd = cx * Math.cos(th) + cy * Math.sin(th);
                                    double left = -cx * Math.sin(th) + cy * Math.cos(th); // + = left, as Pedro's
                                    double turn = Math.max(-FLOWER_PUSH_TURN_MAX, Math.min(FLOWER_PUSH_TURN_MAX,
                                            FLOWER_PUSH_TURN_K * angleError(th, h[0])));
                                    follower.manual(fwd, left, turn);
                                }),
                                Commands.waitUntil(there),
                                Commands.waitMs(SPOT_FIX_MS)))),
                Commands.instant(() -> {}));
    }

    /**
     * Modular autos (2026-12-17, the team: "make sure the position is at 36 in on both sides and confirm that it can't
     * be at anything else because sometimes it's closer than 36 in which causes us to miss"). Both tuned spots
     * (FieldPoses.TUNED_SHOT, FAR_TUNED_SHOT) put the turret pivot TUNED_SHOT_DISTANCE_IN (36 in.) from the up CELL's
     * opening, but the robot shot from wherever it was once within 0.5 in. of the spot, often still rolling, and Pedro then
     * held that spot, not the tuned one: with the aim point where the turret really aims (HIVE center (71.5, 70.6)), the sim
     * had the preload fed from 35.4-35.8 in. and the far spot's volley from 35.7-36.0. Now, with SPOT_EXACT:
     * <ul>
     *   <li>the robot drives onto the spot until within SPOT_AT_IN and under SPOT_STILL_SPEED in/s, never at less than
     *       SPOT_MIN_POWER while it still has to move (a small error isn't left to the wheels' static friction), for at most
     *       SPOT_FIX_MS;</li>
     *   <li>Pedro then holds the tuned spot itself, not where the robot happened to stop;</li>
     *   <li>the flywheel and hood are set from the shot table's 36 in. row itself, not from the measured distance;</li>
     *   <li>the volley only starts feeding with the turret pivot within SPOT_START_TOL_IN of 36 in. from the up CELL (by
     *       the robot's pose, as the turret aims) and the robot still, and only keeps feeding while it stays within
     *       SPOT_SHOT_TOL_IN: it waits if it isn't there yet, and stops feeding if it is pushed off (starting again once
     *       it is back);</li>
     *   <li>the drive there hands over to this SPOT_TAKEOVER_IN from the spot, so the robot brakes onto it instead of
     *       rolling past it and coming back (the volley fires ~0.3 s sooner than before, sim);</li>
     *   <li>the one way out: a robot still off the distance SPOT_GIVE_UP_MS after the drive there ended (another robot
     *       in the way) shoots from where it is, holding still, at the table's speed and angle for that distance, rather than keep its 4
     *       POLLEN (G407: it would then skip every pickup after) and miss PARK. 0 = never, it keeps them.</li>
     * </ul>
     * The step line and the match log say "from 36.0 in." when the feed starts. Off: as before.
     */
    public static boolean SPOT_EXACT = true;
    public static double SPOT_AT_IN = 0.25, SPOT_STILL_SPEED = 1.0, SPOT_MIN_POWER = 0.1, SPOT_FIX_MS = 1500;
    /** Damping (power per in/s, every direction) getting onto the spot; SPOT_FIX_K / SPOT_FIX_POWER as the old one. */
    public static double SPOT_EXACT_D = 0.1;
    /** Let the robot coast to a stop after the drive before getting onto the spot (as before); off: straight on. */
    public static boolean SPOT_COAST_FIRST = false;
    /** The drive there ends this close to the spot (in.) and ontoSpotExact brings it in (0 = at the drive's end). */
    public static double SPOT_TAKEOVER_IN = 3;
    public static double SPOT_START_TOL_IN = 0.3, SPOT_SHOT_TOL_IN = 0.5, SPOT_GIVE_UP_MS = 3000;

    /** A tuned-spot volley's guard (SPOT_EXACT): its spot, null = none. */
    private Pose spotGuard = null;
    private long spotGuardFrom = 0;
    private boolean spotGaveUp = false, spotSaid = false;
    /** The shot table distance the flywheel and hood use instead of the measured one (NaN: the measured one). */
    private double fixedShotIn = Double.NaN;

    /**
     * Horizontal distance (in.) from the turret pivot (TurretConstants.TURRET_OFFSET_X / Y from the wheel center) to the
     * up CELL's opening where the turret aims (the tracker's aim point), by the robot's pose: Turret.targetDistance
     * for a robot standing still.
     */
    double shotDistance() {
        Pose p = follower.pose();
        double h = p.heading(), ox = org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_X,
                oy = org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_Y;
        double[] aim = robot.tracker.aimPoint();
        return Math.hypot(aim[0] - (p.x() + ox * Math.cos(h) - oy * Math.sin(h)), aim[1] - (p.y() + ox * Math.sin(h) + oy * Math.cos(h)));
    }

    /** A tuned-spot volley's guard is on (SPOT_EXACT; for the simulator's checks). */
    public boolean atTunedSpot() {
        return spotGuard != null;
    }

    /** ...and it gave up on the spot (SPOT_GIVE_UP_MS: shot from where it was). */
    public boolean tunedSpotGaveUp() {
        return spotGuard != null && spotGaveUp;
    }

    /**
     * A tuned-spot volley may feed now, or it gave up: {@code feedingNow}, while the turret pivot stays within
     * SPOT_SHOT_TOL_IN of 36 in. from the up CELL; to start (or start again after a shove), within SPOT_START_TOL_IN and
     * under TUNED_STOP_SPEED.
     */
    private boolean spotOk(boolean feedingNow) {
        if (spotGuard == null || spotGaveUp) return true;
        double d = shotDistance();
        if (feedingNow ? Math.abs(d - FieldPoses.TUNED_SHOT_DISTANCE_IN) <= SPOT_SHOT_TOL_IN
                : Math.abs(d - FieldPoses.TUNED_SHOT_DISTANCE_IN) <= SPOT_START_TOL_IN
                        && follower.velocity().toVector2D().magnitude() <= TUNED_STOP_SPEED) return true;
        if (SPOT_GIVE_UP_MS > 0 && elapsedMs(spotGuardFrom) >= SPOT_GIVE_UP_MS) {
            spotGaveUp = true;
            fixedShotIn = Double.NaN; // the table's settings for where it really is
            follower.hold(follower.pose()); // and it stays there while it feeds (no longer pulled toward the spot)
            AutoCommands.setStep(AutoCommands.currentStep + String.format(java.util.Locale.US, " (NOT on the spot: from %.1f in.)", d));
            return true;
        }
        return false;
    }

    /** Once, when a guarded volley starts feeding: say where from. */
    private void saySpotDistance() {
        if (spotGuard == null || spotSaid || spotGaveUp) return;
        spotSaid = true;
        AutoCommands.setStep(AutoCommands.currentStep + String.format(java.util.Locale.US, " (from %.1f in.)", shotDistance()));
    }

    /** SPOT_EXACT: {@code body}, the tuned-spot guard (spotGuardOn) turned off however it ends. */
    private Command spotGuarded(Command body) {
        if (!SPOT_EXACT) return body;
        return Groups.deadline(body, new com.pedropathing.ivy.CommandBuilder()
                .setDone(() -> false)
                .setEnd(end -> { spotGuard = null; fixedShotIn = Double.NaN; }));
    }

    /** The guard on, from now: the drive to the spot has ended (SPOT_GIVE_UP_MS counts from here). */
    private void spotGuardOn(Pose spot) {
        if (!SPOT_EXACT) return;
        spotGuard = spot;
        spotGuardFrom = System.nanoTime();
        spotGaveUp = false;
        spotSaid = false;
    }

    /** The flywheel and hood for the volley: the measured distance, or the tuned spot's row (fixedShotIn). */
    private Command spinForShot() {
        return Commands.infinite(() -> robot.flywheel.setTargetForDistance(
                Double.isNaN(fixedShotIn) ? robot.turret.targetDistance() : fixedShotIn)).requiring(robot.flywheel);
    }

    /** {@code there} ends at the tuned spot (TUNED_SHOT or FAR_TUNED_SHOT); the volley gives way to PARK at {@code parkSec}. */
    private Command shootFromTunedSpot(int balls, Leg there, double settleMs, double parkSec) {
        Path[] active = {null};
        java.util.function.Supplier<Path> plan = () -> paths.slowEnd(paths.travel(there), 1000, TUNED_SLOW_IN, TUNED_SLOW_SPEED, there.heading);
        Command drive = sequential(
                // (modular, out of a FLOWER: the dropdown comes up as soon as its swing has room while it backs out, as
                // for the exit shot, instead of after: the ease-off already let the last POLLEN in)
                Commands.instant(() -> { if (modular && !PATHS_ONLY && !robot.dropdown.isStowed() && RobotShape.inFlowerZone(follower.pose())) {
                    stowWhenClear = true; stowAskedNanos = System.nanoTime() - DROPDOWN_STOW_DELAY_MS * 1_000_000L; } }),
                leaveFlower(), dropdownUpToLeave(), Commands.instant(() -> {
                    active[0] = plan.get();
                    Aim.startLeg(follower.pose().heading());
                }),
                // (SPOT_EXACT: ontoSpotExact takes over SPOT_TAKEOVER_IN from the spot, so it brakes onto it, not past it)
                race(step(there.name(), AutoCommands.followLeg(follower, () -> active[0], plan, p -> active[0] = p,
                        AutoPaths.REROUTE_IN + 4, PIN_RETRY_FAR_IN, sec -> sec < PIN_TRY_SEC)),
                        Commands.waitUntil(() -> SPOT_EXACT && SPOT_TAKEOVER_IN > 0 && AutoCommands.PAUSE_AT_END_SEC <= 0 // (PATHS ONLY's
                                && follower.pose().distance(paths.pose(there.end())) <= SPOT_TAKEOVER_IN)));            // pause at each point: the leg's own end)
        Pose[] stop = {null}; // where it stopped: held there for the volley (not pulled back onto the spot meanwhile)
        long[] still = {0}; // since when it has been under TUNED_STOP_SPEED (0: it isn't)
        Command stopped = race(Commands.waitUntil(() -> {
                    if (follower.velocity().toVector2D().magnitude() > TUNED_STOP_SPEED) { still[0] = 0; return false; }
                    if (still[0] == 0) still[0] = System.nanoTime();
                    return elapsedMs(still[0]) >= TUNED_STILL_MS; // (a robot that rolled past is still for a moment as it turns back)
                }), Commands.waitMs(TUNED_STOP_MS));
        Pose spot = paths.pose(there.end());
        Command parkCut = Commands.waitUntil(() -> !PATHS_ONLY && (clock.secondsLeft() <= parkSec && !feeding
                || clock.secondsLeft() <= parkSec - TUNED_FEED_GRACE_SEC));
        if (SPOT_EXACT) // see SPOT_EXACT: onto the spot itself, hold it, shoot only from 36 in., the shooter at its row
            return spotGuarded(sequential(drive,
                    // (no coasting to a stop first: ontoSpotExact brakes it onto the spot, 0.2-0.3 s sooner, sim)
                    Commands.conditional(() -> SPOT_COAST_FIRST, sequential(Commands.instant(() -> { still[0] = 0; follower.manual(0, 0, 0); }), stopped),
                            Commands.instant(() -> {})),
                    Commands.instant(() -> spotGuardOn(spot)),
                    // (PARK cuts the getting-on too: it may take up to SPOT_FIX_MS)
                    race(sequential(
                            ontoSpot(spot, there.end() == FieldPoses.FAR_TUNED_SHOT, true), // (the far spot: its heading too)
                            Commands.instant(() -> {
                                stop[0] = new Pose(spot.x(), spot.y(), follower.pose().heading());
                                follower.hold(stop[0]);
                                fixedShotIn = FieldPoses.TUNED_SHOT_DISTANCE_IN;
                            }),
                            Commands.waitMs(settleMs),
                            turnAndShoot(balls, () -> stop[0])),
                        parkCut)));
        return sequential(drive, Commands.instant(() -> { still[0] = 0; follower.manual(0, 0, 0); }), stopped,
                ontoSpot(spot, there.end() == FieldPoses.FAR_TUNED_SHOT, true), // (the far spot: its heading too)
                Commands.instant(() -> { stop[0] = follower.pose(); follower.hold(stop[0]); }),
                Commands.waitMs(settleMs),
                // the volley gives way to PARK: not started once only parkSec (TUNED_PARK_SEC) are left; one already
                // feeding finishes (cut short mid-feed it left POLLEN half fed, sim), unless TUNED_FEED_GRACE_SEC more go by
                race(turnAndShoot(balls, () -> stop[0]), parkCut));
    }

    /**
     * The HIVE didn't tip (a volley missed, the camera put the old CELL back up) and the robot holds POLLEN it can't
     * shoot from where it is or from pickup {@code p}'s start: before 2026-12-14 it kept the load and skipped every
     * pickup after (G407: never more than 4), e.g. it skipped the far FLOWER and drove on to the GARDEN with the
     * preload's TIP missed (video 2026-12-14, tip check off). Now, if the tuned spot reaches the up CELL and AUTO has
     * RETRY_TIP_MIN_SEC left, it shoots there ({@link #retryTip}). Once per auto. The full tip check (CHECK_TIPS) has
     * its own plan for this and turns this off.
     */
    private boolean shouldRetryTip(Pickup p) {
        return RETRY_MISSED_TIP && !tipCheckOn() && shooting()
                && !hive.onRaisedSide(follower.pose()) && !hive.onRaisedSide(paths.pose(p.entry))
                && hive.canShootFrom(paths.pose(FieldPoses.TUNED_SHOT)) && secondsLeft() >= RETRY_TIP_MIN_SEC;
    }

    public static boolean RETRY_MISSED_TIP = true;
    /** AUTO seconds a missed-TIP retry needs left: to the tuned spot, a volley, then a pickup and PARK (EST). */
    public static double RETRY_TIP_MIN_SEC = 12;

    /**
     * Drive {@code there} (to the tuned spot), shoot what's on board ({@code balls} planned) into the up CELL, then carry on with the plan from
     * pickup {@code i}, from the tuned spot (Leg.java has a leg from it to every pickup).
     */
    private Command retryTip(Leg there, int balls, int i, double[] lastNeeds, double[] parkNeeds, Pickup[] order) {
        return sequential(step("the HIVE didn't tip: shoot it again from in front of it", Commands.instant(() -> {})),
                shootFromTunedSpot(balls, there), // balls: the planned load (a held volley's kept wins, see planned)
                Commands.instant(() -> { if (kept < 0) kept = 0; }), // it fired: empty (no volley on the next leg)
                planFrom(i, FieldPoses.TUNED_SHOT, 0, lastNeeds, parkNeeds, order, false));
    }

    /**
     * Seconds the tuned spot keeps for the drive to PARK (Leg TUNED_SHOT_TO_PARK: ~2.2 s planned, 2.7 s in the sim,
     * plus margin): its volley is cut off then. Before 2026-12-14 a volley there that didn't fire was tried again
     * on the way to PARK (another SHOOT_TIMEOUT_MS), and the robot sat at the tuned spot to the end (IMG_4086).
     */
    public static double TUNED_PARK_SEC = 4.0;
    /**
     * A volley already feeding when TUNED_PARK_SEC comes finishes, up to this much later (s): a feed is ~0.6 s. 2026-12-17:
     * 4.5 s and cut mid-feed until then; with the far tuned spot HogRider got to its last volley 0.06 s after 4.5 s
     * left (sim) and kept the GARDEN's 4. Now: 4.0, the volley (~0.6 s) and the drive to PARK (2.6 s, sim) leave ~0.8 s.
     */
    public static double TUNED_FEED_GRACE_SEC = 1.0;

    /** After the tuned shot: drive to PARK with no more volleys, whatever a volley that didn't fire kept. */
    private boolean parkOnly = false;
    /** Why parkOnly is on, for the step line ("tuned shot done", or the PARK_IN_TIME rule). */
    private String parkOnlyWhy = "tuned shot done";

    /** The last pickup's time check: {moving, stopped[, stopped and empty: unused since the current count went]}. */
    private double lastNeeds(double[] n) {
        return SHOOT_WHILE_DRIVING ? n[0] : n[1];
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

    /**
     * Leave everything safe for the AUTO -> TELEOP transition. KEEP_INTAKE_ON: the intake stops once the robot has
     * stopped at the end (it arrives at PARK at ~20 in/s and settles for ~1 s, sim), at most KEEP_INTAKE_END_MS later.
     */
    public Command finish() {
        if (keepIntakeOn())
            return step("done", sequential(
                    Commands.instant(robot.dropdown::stow).requiring(robot.dropdown),
                    FlywheelCommands.stop(robot.flywheel),
                    race(Commands.waitUntil(() -> follower.velocity().toVector2D().magnitude() <= TUNED_STOP_SPEED),
                            Commands.waitMs(KEEP_INTAKE_END_MS)),
                    IntakeCommands.stop(robot.intake)));
        return step("done", sequential(
                IntakeCommands.stop(robot.intake),
                Commands.instant(robot.dropdown::stow).requiring(robot.dropdown),
                FlywheelCommands.stop(robot.flywheel)));
    }

    public static double KEEP_INTAKE_END_MS = 2000;

    // ------------------------------------------------------------------ for hand-written routines (HogRiderFixed)

    Follower follower() {
        return follower;
    }

    Robot robot() {
        return robot;
    }

    AutoPaths paths() {
        return paths;
    }

    AutoClock clock() {
        return clock;
    }

    /** A volley is aiming and feeding: no turret pre-aim meanwhile ({@link #preAimTurret}); off again with false. */
    void volleyAim(boolean on) {
        volleyAimUntil = on ? System.nanoTime() + (long) 10e9 : 0;
        if (on) preAiming = false;
    }

    /**
     * A fixed routine's volley is done: the robot is empty. The G409 wait (lastVolleyNanos) runs from now, the early
     * dropdown drop at the next FLOWER no longer waits for a volley (unshotLoad), and the count starts from 0
     * (as volleyEnded after a volley that fired).
     */
    void volleyFired() {
        lastVolleyNanos = System.nanoTime();
        unshotLoad = false;
        kept = -1;
        fromPickups = 0;
        collectedAtShot = pollenMap.collected();
    }

    private static String label(Leg... legs) {
        StringBuilder sb = new StringBuilder();
        for (Leg l : legs) sb.append(sb.length() == 0 ? "" : " + ").append(l.name());
        return sb.toString();
    }
}
