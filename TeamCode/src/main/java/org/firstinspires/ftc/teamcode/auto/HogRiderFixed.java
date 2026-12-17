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

import java.util.ArrayList;
import java.util.List;

/**
 * HOG_RIDER written out step by step: the same pickups (alliance FLOWER, far FLOWER, GARDEN; no middle sweep) and the
 * same four volleys (near, far, far, near), but as one fixed list. Every run does the same thing in the same order,
 * whatever the clock, the ball count or the camera says:
 * <ul>
 *   <li>no time checks: it always takes the GARDEN, always shoots four times, always parks;</li>
 *   <li>no retries, no skipped pickups, no held volleys, no missed-TIP detours;</li>
 *   <li>every volley is shot standing, from a fixed spot written below, at the CELL the plan says. The HIVE
 *       camera still corrects the robot's position, but it never changes which CELL is aimed at (HiveTracker
 *       cameraSetsRaised off): the near CELL until the preload's TIP, the far CELL until the far FLOWER's
 *       volley tips it, then the near CELL;</li>
 *   <li>a volley waits for the turret on target and the flywheel ready, at most READY_MAX_MS for the flywheel and
 *       AIM_MAX_MS in all, then feeds (FEED_ALL_SEC);</li>
 *   <li>one clock rule: with PARK_BY_SEC of AUTO left, whatever it is doing, it stops and parks.</li>
 * </ul>
 * The pickups themselves are the modular auto's own (AutoBlocks.flowerIntake / floorIntake: the dropdown rules, the
 * press, the shimmy and ease-off at a FLOWER), and so is the safe way out of a FLOWER (back straight out, dropdown up
 * before any turn). Points are RED side; blue is the same turned round (Alliance.fromRed).
 * <p>
 * Plan (sim, red): done and parked at 23.7 s with the ball count calibrated, 27.7 s with it uncalibrated (every
 * FLOWER hold runs its full time). If the flywheel never reads ready (every volley waits READY_MAX_MS), the last
 * volley is cut off by PARK_BY_SEC and it parks with those 4 still loaded.
 * <ol>
 *   <li>Straight ahead to TUNED_36 (36 in. from the near CELL, a shot-table row), stop, preload into the near CELL
 *       (its TIP raises the far CELL).</li>
 *   <li>Drive to the alliance FLOWER, turning to face it on the way (dropdown down on the way), take it.</li>
 *   <li>Back out, dropdown up, drive to FAR_SHOT_1, stop, 4 into the far CELL.</li>
 *   <li>On along the same curve to the far FLOWER, turning to face it on the way, take it.</li>
 *   <li>Back out, dropdown up, turn to the far CELL, 4 into it (its TIP raises the near CELL).</li>
 *   <li>Down the red side to the GARDEN, take it head on (front first, facing the audience wall).</li>
 *   <li>Back out of the corner, drive to LAST_SHOT (44 in. from the near CELL, toward PARK), stop, 4 into it.</li>
 *   <li>PARK.</li>
 * </ol>
 */
public final class HogRiderFixed {
    private HogRiderFixed() {}

    /** The tuned shot for this routine: this far (in.) from the near CELL's opening, straight ahead of the start. */
    public static final double TUNED_DISTANCE_IN = 36;
    /** Near CELL opening (TurretConstants) and the turret pivot 1.29 in. behind the wheel center, as FieldPoses.TUNED_SHOT. */
    private static final double NEAR_CELL_X = 72 - 12.75, NEAR_CELL_Y = 72 - 8.8, PIVOT_BEHIND = 1.29;
    /** (54.79, 28.77), facing the far wall: 21.8 in. ahead of the start. */
    public static final Pose TUNED_36 = pose(FieldPoses.START.x(), NEAR_CELL_Y + PIVOT_BEHIND
            - Math.sqrt(TUNED_DISTANCE_IN * TUNED_DISTANCE_IN - Math.pow(NEAR_CELL_X - FieldPoses.START.x(), 2)), 90);
    /**
     * The far CELL volley after the alliance FLOWER: on the modular auto's own way to the far FLOWER
     * (Leg.ALLIANCE_FLOWER_TO_SCORING_FLOWER, cut at t = 0.648), where its exit shot stops. 32.6 in. from the far
     * CELL, facing it (308 deg).
     */
    public static final Pose FAR_SHOT_1 = pose(39.178, 106.38, 308);
    /**
     * The last volley, into the near CELL, on the way from the GARDEN to PARK: the turret pivot 44 in. from the CELL
     * (a shot-table row), facing it (44 deg). From the tuned spot instead (back across the field and back) the last
     * volley and PARK didn't both fit with a FLOWER hold that runs its whole time (sim, intake current uncalibrated).
     */
    public static final double LAST_SHOT_DEG = 44;
    public static final Pose LAST_SHOT = pose(28.5, 33.5, LAST_SHOT_DEG);
    /** After the far FLOWER: face the far CELL (289 deg) where the back-out ends (about (48.4, 117)), 34 in. from it. */
    public static final double FAR_SHOT_2_DEG = 289;

    /**
     * A volley feeds as soon as the turret is on target and the flywheel ready; after READY_MAX_MS it feeds with the
     * turret on target alone (a flywheel that settles just outside its ready window, as the modular auto's "close
     * enough"), and after AIM_MAX_MS whatever the turret says, so a volley never takes longer than that (ms).
     */
    public static double READY_MAX_MS = 600, AIM_MAX_MS = 1500;
    /** Seconds of AUTO kept for the drive to PARK: then the robot stops whatever it is doing and parks. 0 = off. */
    public static double PARK_BY_SEC = 4.5;
    /** Before a volley: let the last POLLEN reach the transfer (ms). */
    public static double SETTLE_MS = 200;

    public static Command build(AutoBlocks b) {
        Robot robot = b.robot();
        List<Command> s = new ArrayList<>();
        // which CELL is up comes from the plan alone (see the class comment)
        s.add(Commands.instant(() -> robot.tracker.cameraSetsRaised = false));
        s.add(b.trackHive());

        // 1. preload from the tuned spot
        s.add(drive(b, "START_TO_TUNED_36", Heading.constant(90), 10, AutoBlocks.TUNED_SLOW_SPEED, TUNED_36));
        s.add(stopHere(b));
        s.add(volley(b, "near"));

        // 2. alliance FLOWER (turning to face it on the way)
        s.add(b.dropEarlyFor(Pickup.AF));
        s.add(drive(b, "TUNED_36_TO_ALLIANCE_FLOWER", Heading.linear(90, 180), 0, 0,
                FieldPoses.p(40.0, 30.0), FieldPoses.p(30.513, 46.830), FieldPoses.ALLIANCE_FLOWER_LINEUP));
        s.add(b.flowerIntake(Leg.ALLIANCE_FLOWER_INTAKE));
        s.add(b.pickupEnds(Pickup.AF));

        // 3. far CELL, first time
        s.add(b.leaveFlower());
        s.add(b.dropdownUpToLeave());
        s.add(drive(b, "ALLIANCE_FLOWER_TO_FAR_SHOT", Heading.linear(180, 308), AutoBlocks.EXIT_SHOT_SLOW_IN,
                AutoBlocks.EXIT_SHOT_SLOW_SPEED,
                FieldPoses.p(29.852, 46.813), FieldPoses.p(29.482, 78.804), FieldPoses.p(33.774, 96.971), FAR_SHOT_1));
        s.add(stopHere(b));
        s.add(volley(b, "far"));

        // 4. far FLOWER (the rest of the same curve, turning to face it on the way)
        s.add(b.dropEarlyFor(Pickup.SF));
        s.add(drive(b, "FAR_SHOT_TO_SCORING_FLOWER", Heading.linear(308, 90), 0, 0,
                FieldPoses.p(42.113, 111.490), FieldPoses.p(45.377, 114.017), FieldPoses.p(48.4, 114.771),
                FieldPoses.SCORING_FLOWER_LINEUP));
        s.add(b.flowerIntake(Leg.SCORING_FLOWER_INTAKE));
        s.add(b.pickupEnds(Pickup.SF));

        // 5. far CELL, second time (tips it: the near CELL goes up)
        s.add(b.leaveFlower());
        s.add(b.dropdownUpToLeave());
        s.add(turn(b, "face the far CELL", Math.toRadians(FAR_SHOT_2_DEG)));
        s.add(volley(b, "far"));

        // 6. GARDEN, head on (the modular auto's own way down: Leg.SCORING_FLOWER_TO_GARDEN)
        s.add(drive(b, "FAR_FLOWER_TO_GARDEN", Heading.linear(FAR_SHOT_2_DEG, 270), 0, 0,
                FieldPoses.p(12.0, 96.0), FieldPoses.p(42.0, 18.0), FieldPoses.p(11.0, 32.0), FieldPoses.GARDEN_LINEUP));
        s.add(b.floorIntake(Leg.GARDEN_INTAKE));
        s.add(b.pickupEnds(Pickup.GDN));

        // 7. near CELL on the way to PARK: back out of the corner first (no turning against the walls), then to
        //    LAST_SHOT, turning to face the CELL on the way
        s.add(drive(b, "GARDEN_BACK_OUT", Heading.constant(270), 0, 0, FieldPoses.p(20.0, 24.0)));
        s.add(drive(b, "GARDEN_TO_LAST_SHOT", Heading.linear(270, LAST_SHOT_DEG), 8, AutoBlocks.TUNED_SLOW_SPEED, LAST_SHOT));
        s.add(stopHere(b));
        s.add(volley(b, "near"));

        // 8. PARK. The one rule with a clock in it: once only PARK_BY_SEC of AUTO are left, whatever step the robot is
        // on stops and it goes to PARK (out of a FLOWER and dropdown up first), so PARK's 5 points are never lost.
        boolean[] done = {false};
        s.add(Commands.instant(() -> done[0] = true));
        Command main = sequential(s.toArray(new Command[0]));
        Command park = Commands.conditional(() -> done[0],
                drive(b, "LAST_SHOT_TO_PARK", Heading.faceHive(), 0, 0,
                        FieldPoses.p(28.5, 60.0), FieldPoses.p(15.176, 97.178), FieldPoses.PARK),
                sequential(step(String.format(java.util.Locale.US, "%.1f s left: stop and park", PARK_BY_SEC),
                                Commands.instant(() -> b.robot().intake.stop())),
                        b.leaveFlower(), b.dropdownUpToLeave(),
                        // from wherever it is: Router plans the way to PARK (AutoPaths.travel re-plans when off the leg)
                        step("park", AutoCommands.follow(b.follower(), () -> b.paths().travel(Leg.GARDEN_TO_PARK), false))));
        List<Command> all = new ArrayList<>();
        all.add(PARK_BY_SEC > 0 && !AutoBlocks.PATHS_ONLY
                ? race(main, Commands.waitUntil(() -> b.clock().secondsLeft() <= PARK_BY_SEC)) : main);
        all.add(park);
        return b.wrap(all);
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
     * One volley of 4 into the {@code which} ("near" / "far") CELL, standing: wait for the turret on target and the
     * flywheel ready (at most READY_MAX_MS), then feed for FEED_ALL_SEC with the shot boost. The plan's count goes
     * into the HIVE (HiveSide: the preload and the second far volley tip it, which raises the other CELL).
     */
    private static Command volley(AutoBlocks b, String which) {
        Robot robot = b.robot();
        String name = "4 into the " + which + " CELL";
        if (AutoBlocks.PATHS_ONLY) return step("PATHS ONLY: skip " + name, Commands.instant(() -> {}));
        org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker.Cell[] target = {null};
        long[] from = {0};
        Command fire = AutoBlocks.SHOOTING
                ? sequential(
                        Commands.instant(() -> { b.volleyAim(true); robot.turret.track(); from[0] = System.nanoTime(); }),
                        Commands.waitUntil(() -> {
                            double ms = (System.nanoTime() - from[0]) / 1e6;
                            return robot.turret.isOnTarget() && (robot.flywheel.isReady() || ms >= READY_MAX_MS)
                                    || ms >= AIM_MAX_MS;
                        }),
                        Commands.instant(robot.flywheel::startShotBoost),
                        IntakeCommands.feedFor(robot.intake, IntakeConstants.FEED_ALL_SEC),
                        Commands.instant(() -> b.volleyAim(false)))
                : Commands.waitMs(IntakeConstants.FEED_ALL_SEC * 1000); // TEST MODE: same time, nothing fed
        return sequential(
                Commands.waitMs(SETTLE_MS),
                Commands.instant(() -> target[0] = b.hive().volleyStarts()),
                step((AutoBlocks.SHOOTING ? "shoot " : "SHOOTING OFF: skip ") + name, fire),
                Commands.instant(() -> { b.hive().scored(target[0], HiveSide.FULL_LOAD); b.volleyFired(); }));
    }
}
