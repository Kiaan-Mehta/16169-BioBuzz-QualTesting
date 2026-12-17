package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoCommands.race;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.sequential;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.step;
import static org.firstinspires.ftc.teamcode.auto.FieldPoses.pose;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker.Cell;

import java.util.ArrayList;
import java.util.List;

/**
 * The non-modular HogRider (BioBuzzAuto's "Auto type: NON-MODULAR"): one fixed list, the same every run, odometry
 * only. Nothing the camera sees changes anything (HiveTracker cameraSetsRaised off; TurretConstants.CAMERA_CORRECTION
 * off moves neither the aim nor the pose), there are no time checks, retries, skipped pickups or held volleys, and
 * which CELL the turret aims at is written into the list (HiveSide.script), not counted or seen.
 * <p>
 * The near CELL's TIP isn't checked by the camera: it is made sure of by a backup volley. The preload and then the
 * GARDEN's 4 both go into the near CELL from the same tuned spot (FieldPoses.TUNED_SHOT, the shot table's 36 in.
 * row), so the HIVE tips even if the preload missed. Then the far side as before: the alliance FLOWER's 4 and the far
 * FLOWER's 4 into the far CELL (two full loads tip it), then PARK.
 * <ol>
 *   <li>From the usual START (FieldPoses.START), straight ahead to TUNED_SHOT, stop (onto the spot if it ended more
 *       than AutoBlocks.TUNED_AT_IN off), 4 into the near CELL.</li>
 *   <li>To the GARDEN (Leg.TUNED_SHOT_TO_GARDEN's way) and take it head on: front first, facing the audience wall.</li>
 *   <li>Back straight out of the corner (still facing the audience wall), across to TUNED_SHOT, turning to face the
 *       HIVE on the way, stop, 4 more into the near CELL (the backup).</li>
 *   <li>To the alliance FLOWER, turning to face it on the way, take it.</li>
 *   <li>Back out, dropdown up, drive to FAR_SHOT_1, stop, 4 into the far CELL.</li>
 *   <li>On to the far FLOWER, turning to face it on the way, take it.</li>
 *   <li>Back out, dropdown up, turn to the far CELL (FAR_SHOT_2_DEG), 4 into it (the second TIP).</li>
 *   <li>PARK.</li>
 * </ol>
 * A volley feeds once the turret is on target and the flywheel ready, or after READY_MAX_MS with the turret on
 * target, or after AIM_MAX_MS whatever (FEED_ALL_SEC, with the shot boost), but never with the CELL out of the
 * turret's reach (then the POLLEN is kept, and the next pickup skipped, so it never holds more than 4: G407). A
 * drive to the tuned spot that ends more than TUNED_RETRY_IN off it (pinned on the way) is driven again, up to
 * TUNED_RETRIES times. The one clock rule: with PARK_BY_SEC of
 * AUTO left, whatever it is doing, it stops and parks. The pickups are the modular auto's own (AutoBlocks.flowerIntake
 * / floorIntake), and so is the way out of a FLOWER (back straight out, dropdown up before any turn). Points are RED
 * side; blue is the same turned round (Alliance.fromRed).
 */
public final class HogRiderFixed {
    private HogRiderFixed() {}

    /**
     * The far CELL volley after the alliance FLOWER: on the modular auto's own way to the far FLOWER
     * (Leg.ALLIANCE_FLOWER_TO_SCORING_FLOWER, cut at t = 0.648), where its exit shot stops. About 34 in. from the far
     * CELL, facing it (308 deg).
     */
    public static final Pose FAR_SHOT_1 = pose(39.178, 106.38, 308);
    /** After the far FLOWER: face the far CELL (289 deg) where the back-out ends (about (48.4, 115)), 37 in. from it. */
    public static final double FAR_SHOT_2_DEG = 289;
    /** Into the GARDEN: the last this many in. at up to AutoBlocks.TUNED_SLOW_SPEED, so it stops on the line-up. */
    public static double GARDEN_SLOW_IN = 8;
    /** Out of the GARDEN: still facing the audience wall for this share of the way back, then turn to the HIVE. */
    public static double GARDEN_BACK_OUT_SHARE = 0.25;

    /**
     * A volley feeds as soon as the turret is on target and the flywheel ready; after READY_MAX_MS it feeds with the
     * turret on target alone (a flywheel that settles just outside its ready window, as the modular auto's "close
     * enough"), and after AIM_MAX_MS whatever the turret says, so a volley never takes longer than that (ms).
     */
    public static double READY_MAX_MS = 600, AIM_MAX_MS = 1500;
    /** Seconds of AUTO kept for the drive to PARK: then the robot stops whatever it is doing and parks. 0 = off. */
    public static double PARK_BY_SEC = 3.0;
    /**
     * That stop-and-park drives the same short way as the normal end (FAR_FLOWER_TO_PARK) when the robot is within this
     * of PARK (in.), as it is anywhere past the alliance FLOWER; farther, Router plans the way. Router's way from the
     * far FLOWER took 2.0 s instead of 1.3 s and the robot ended 4 in. short of PARK at 30 s (sim, turret never on target).
     */
    public static double PARK_DIRECT_IN = 45;
    /**
     * Still this far (in.) from the tuned spot after driving there (pinned or blocked on the way: the leg's stall guard
     * gave up), it drives there again the same way (up to TUNED_RETRIES times) before shooting. A normal run stops within 1 in., so never does.
     * Without it, pinned leaving the GARDEN, it shot the backup volley from the GARDEN corner, 72 in. away with the CELL
     * behind it: out of the turret's reach, all 4 wasted (sim, 2026-12-17).
     */
    public static double TUNED_RETRY_IN = 6;
    public static int TUNED_RETRIES = 2;
    /** Before a volley after a pickup: let the last POLLEN reach the transfer (ms). Not before the preload. */
    public static double SETTLE_MS = 200;

    public static Command build(AutoBlocks b) {
        Robot robot = b.robot();
        Cell near = b.hive().nearCell();
        Cell far = near == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
        List<Command> s = new ArrayList<>();
        // which CELL is up comes from this list alone (see the class comment)
        s.add(Commands.instant(() -> robot.tracker.cameraSetsRaised = false));
        s.add(b.trackHive());
        // a volley that kept its POLLEN (CELL out of reach) skips the next pickup: never more than 4 on board (G407)
        boolean[] kept = {false};

        // 1. preload into the near CELL from the tuned spot (3 NECTAR + 4 should tip it; aim stays on it for the backup)
        s.add(toTunedSpot(b, "START_TO_TUNED_SHOT", Heading.constant(90), FieldPoses.TUNED_SHOT));
        s.add(volley(b, kept, "near CELL", near, HiveSide.START_COUNT, 0, near, HiveSide.START_COUNT + HiveSide.PRELOAD));

        // 2. GARDEN, head on
        //    (front first the whole way, turning left, away from the middle; the last bit straight down x = 11, so it
        //    doesn't slide into the red wall at the line-up)
        s.add(unlessKept(kept, "the GARDEN",
                drive(b, "TUNED_SHOT_TO_GARDEN", Heading.tangent(), GARDEN_SLOW_IN, AutoBlocks.TUNED_SLOW_SPEED,
                        FieldPoses.p(36.0, 36.0), FieldPoses.p(11.0, 38.0), FieldPoses.GARDEN_LINEUP),
                b.floorIntake(Leg.GARDEN_INTAKE),
                b.pickupEnds(Pickup.GDN)));

        // 3. backup volley into the near CELL from the same tuned spot: back straight out of the corner first (no
        //    turning against the walls), then across, turning to face the HIVE on the way. Then the far CELL is up.
        s.add(toTunedSpot(b, "GARDEN_TO_TUNED_SHOT", Heading.squareThen(270, 90, GARDEN_BACK_OUT_SHARE),
                FieldPoses.p(10.0, 26.0), FieldPoses.p(40.0, 26.0), FieldPoses.p(54.79, 22.0), FieldPoses.TUNED_SHOT));
        s.add(volley(b, kept, "near CELL (backup)", near, HiveSide.START_COUNT + HiveSide.PRELOAD, SETTLE_MS, far, 0));

        // 4. alliance FLOWER (turning to face it on the way)
        s.add(unlessKept(kept, "the alliance FLOWER",
                b.dropEarlyFor(Pickup.AF),
                drive(b, "TUNED_SHOT_TO_ALLIANCE_FLOWER", Heading.linear(90, 180), 0, 0,
                        FieldPoses.p(40.0, 30.0), FieldPoses.p(30.513, 46.830), FieldPoses.ALLIANCE_FLOWER_LINEUP),
                b.flowerIntake(Leg.ALLIANCE_FLOWER_INTAKE),
                b.pickupEnds(Pickup.AF),
                b.leaveFlower(),
                b.dropdownUpToLeave()));

        // 5. far CELL, first load
        s.add(drive(b, "ALLIANCE_FLOWER_TO_FAR_SHOT", Heading.linear(180, 308), AutoBlocks.EXIT_SHOT_SLOW_IN,
                AutoBlocks.EXIT_SHOT_SLOW_SPEED,
                FieldPoses.p(29.852, 46.813), FieldPoses.p(29.482, 78.804), FieldPoses.p(33.774, 96.971), FAR_SHOT_1));
        s.add(stopHere(b));
        s.add(volley(b, kept, "far CELL", far, 0, SETTLE_MS, far, HiveSide.FULL_LOAD));

        // 6. far FLOWER (the rest of the same curve, turning to face it on the way)
        s.add(unlessKept(kept, "the far FLOWER",
                b.dropEarlyFor(Pickup.SF),
                drive(b, "FAR_SHOT_TO_SCORING_FLOWER", Heading.linear(308, 90), 0, 0,
                        FieldPoses.p(42.113, 111.490), FieldPoses.p(45.377, 114.017), FieldPoses.p(48.4, 114.771),
                        FieldPoses.SCORING_FLOWER_LINEUP),
                b.flowerIntake(Leg.SCORING_FLOWER_INTAKE),
                b.pickupEnds(Pickup.SF),
                b.leaveFlower(),
                b.dropdownUpToLeave()));

        // 7. far CELL, second load (tips it: the near CELL goes up): back out, turn to face it where the back-out ends
        //    (a drive toward PARK first, turning on the way, took longer than turning in place)
        s.add(turn(b, "face the far CELL", Math.toRadians(FAR_SHOT_2_DEG)));
        s.add(volley(b, kept, "far CELL", far, HiveSide.FULL_LOAD, SETTLE_MS, near, 0));

        // 8. PARK. The one rule with a clock in it: once only PARK_BY_SEC of AUTO are left, whatever step the robot is
        // on stops and it goes to PARK (out of a FLOWER and dropdown up first), so PARK's 5 points are never lost.
        boolean[] done = {false};
        s.add(Commands.instant(() -> done[0] = true));
        Command main = sequential(s.toArray(new Command[0]));
        Pose parkSpot = b.paths().pose(FieldPoses.PARK);
        Command park = Commands.conditional(() -> done[0],
                toPark(b, "FAR_FLOWER_TO_PARK"),
                sequential(step(String.format(java.util.Locale.US, "%.1f s left: stop and park", PARK_BY_SEC),
                                Commands.instant(() -> b.robot().intake.stop())),
                        b.leaveFlower(), b.dropdownUpToLeave(),
                        Commands.conditional(() -> b.follower().pose().distance(parkSpot) <= PARK_DIRECT_IN,
                                toPark(b, "park"),
                                // farther: Router plans the way to PARK (AutoPaths.travel re-plans when off the leg)
                                step("park", AutoCommands.follow(b.follower(),
                                        () -> b.paths().travel(Leg.SCORING_FLOWER_TO_PARK), false)))));
        List<Command> all = new ArrayList<>();
        all.add(PARK_BY_SEC > 0 && !AutoBlocks.PATHS_ONLY
                ? race(main, Commands.waitUntil(() -> b.clock().secondsLeft() <= PARK_BY_SEC)) : main);
        all.add(park);
        return b.wrap(all);
    }

    /** {@code pickup}, unless the last volley kept its POLLEN: then skip it, so the robot never holds more than 4. */
    private static Command unlessKept(boolean[] kept, String what, Command... pickup) {
        return Commands.conditional(() -> !kept[0], sequential(pickup),
                step("4 POLLEN kept from the last volley: skip " + what, Commands.instant(() -> {})));
    }

    /** The way to PARK from the far side: the far FLOWER's, facing the HIVE (from wherever the robot is). */
    private static Command toPark(AutoBlocks b, String label) {
        return drive(b, label, Heading.faceHive(), 0, 0,
                FieldPoses.p(15.0, 108.0), FieldPoses.p(14.25, 106.5), FieldPoses.PARK);
    }

    /**
     * Drive to TUNED_SHOT through {@code red} (the last TUNED_SLOW_IN in. slowly) and stop on it ({@link #atTunedSpot});
     * still more than TUNED_RETRY_IN from it, the same drive again, up to TUNED_RETRIES times.
     */
    private static Command toTunedSpot(AutoBlocks b, String label, Heading heading, Pose... red) {
        Pose spot = b.paths().pose(FieldPoses.TUNED_SHOT);
        Command next = Commands.instant(() -> {});
        for (int i = TUNED_RETRIES; i >= 1; i--) {
            next = Commands.conditional(() -> b.follower().pose().distance(spot) > TUNED_RETRY_IN,
                    sequential(drive(b, label + " (again: not at the tuned spot)", heading, AutoBlocks.TUNED_SLOW_IN,
                            AutoBlocks.TUNED_SLOW_SPEED, red), atTunedSpot(b), next),
                    Commands.instant(() -> {}));
        }
        return sequential(drive(b, label, heading, AutoBlocks.TUNED_SLOW_IN, AutoBlocks.TUNED_SLOW_SPEED, red),
                atTunedSpot(b), next);
    }

    /** Stopped at the end of a drive to TUNED_SHOT: let it stop, onto the spot if it is more than TUNED_AT_IN off, hold. */
    private static Command atTunedSpot(AutoBlocks b) {
        Follower f = b.follower();
        return sequential(stopHere(b), b.ontoSpot(b.paths().pose(FieldPoses.TUNED_SHOT)),
                Commands.instant(() -> f.hold(f.pose())));
    }

    /**
     * Drive from where the robot is through {@code red} (control points, then the end; RED side) with {@code heading}.
     * {@code slowIn} > 0: the last slowIn in. at up to {@code slowSpeed} in/s, so it stops on the end point.
     */
    private static Command drive(AutoBlocks b, String label, Heading heading, double slowIn, double slowSpeed, Pose... red) {
        Follower f = b.follower();
        AutoPaths paths = b.paths();
        return step(label, AutoCommands.follow(f, () -> {
            Pose[] pts = new Pose[red.length + 1];
            pts[0] = f.pose();
            for (int i = 0; i < red.length; i++) pts[i + 1] = paths.pose(red[i]);
            if (pts[0].distance(pts[pts.length - 1]) < 1.0) return null; // already there
            Path p = heading.applyTo(pts.length == 2 ? com.pedropathing.api.Paths.line(pts[0], pts[1])
                    : com.pedropathing.api.Paths.curve(pts), paths.alliance);
            return slowIn > 0 ? paths.slowEnd(p, 1000, slowIn, slowSpeed, heading) : p;
        }, false));
    }

    /** Turn in place to a RED-side heading (rad), holding where the robot is (AutoBlocks.turnTo: dropdown up first). */
    private static Command turn(AutoBlocks b, String label, double redHeadingRad) {
        double field = b.paths().pose(new Pose(0, 0, redHeadingRad)).heading();
        return b.turnTo(label, () -> field);
    }

    /**
     * Stop where the drive ended: no drive power (the motors brake) until the robot has been still for
     * AutoBlocks.TUNED_STILL_MS (at most TUNED_STOP_MS), then hold that spot. Holding the end point at once, it rolled
     * on and Pedro took a second to pull it back (AutoBlocks.shootFromTunedSpot does the same).
     */
    private static Command stopHere(AutoBlocks b) {
        Follower f = b.follower();
        long[] still = {0};
        return sequential(
                Commands.instant(() -> { still[0] = 0; f.manual(0, 0, 0); }),
                race(Commands.waitUntil(() -> {
                            if (f.velocity().toVector2D().magnitude() > AutoBlocks.TUNED_STOP_SPEED) { still[0] = 0; return false; }
                            if (still[0] == 0) still[0] = System.nanoTime();
                            return (System.nanoTime() - still[0]) / 1e6 >= AutoBlocks.TUNED_STILL_MS;
                        }),
                        Commands.waitMs(AutoBlocks.TUNED_STOP_MS)),
                Commands.instant(() -> f.hold(f.pose())));
    }

    /**
     * One volley of 4 into the {@code at} CELL ({@code inBefore} in it), standing: aim there (HiveSide.script), wait {@code settleMs}, wait for
     * the turret on target and the flywheel ready (at most READY_MAX_MS), then feed for FEED_ALL_SEC with the shot
     * boost. Then the script's next state: {@code thenUp} is up with {@code thenIn} in it.
     */
    private static Command volley(AutoBlocks b, boolean[] kept, String which, Cell at, int inBefore, double settleMs, Cell thenUp, int thenIn) {
        Robot robot = b.robot();
        String name = "4 into the " + which;
        if (AutoBlocks.PATHS_ONLY) return step("PATHS ONLY: skip " + name, Commands.instant(() -> {}));
        long[] from = {0};
        Command fire = AutoBlocks.SHOOTING
                ? sequential(
                        Commands.instant(() -> { b.volleyAim(true); robot.turret.track(); from[0] = System.nanoTime(); }),
                        Commands.waitUntil(() -> {
                            double ms = (System.nanoTime() - from[0]) / 1e6;
                            return robot.turret.isOnTarget() && (robot.flywheel.isReady() || ms >= READY_MAX_MS)
                                    || ms >= AIM_MAX_MS;
                        }),
                        // never fed with the CELL out of the turret's reach (the robot isn't where it should be): kept
                        Commands.conditional(robot.turret::reachable,
                                sequential(Commands.instant(() -> { kept[0] = false; robot.flywheel.startShotBoost(); }),
                                        IntakeCommands.feedFor(robot.intake, IntakeConstants.FEED_ALL_SEC)),
                                step("CELL out of turret reach: keep the POLLEN (the next pickup is skipped)",
                                        Commands.instant(() -> kept[0] = true))),
                        Commands.instant(() -> b.volleyAim(false)))
                : Commands.waitMs(IntakeConstants.FEED_ALL_SEC * 1000); // TEST MODE: same time, nothing fed
        return sequential(
                Commands.instant(() -> b.hive().script(at, inBefore)),
                settleMs > 0 ? Commands.waitMs(settleMs) : Commands.instant(() -> {}),
                step((AutoBlocks.SHOOTING ? "shoot " : "SHOOTING OFF: skip ") + name, fire),
                Commands.instant(() -> { b.hive().script(thenUp, thenIn); b.volleyFired(); }));
    }
}
