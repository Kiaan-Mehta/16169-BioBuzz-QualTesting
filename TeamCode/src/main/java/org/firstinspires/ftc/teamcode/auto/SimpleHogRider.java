package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoCommands.race;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.sequential;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.step;
import static org.firstinspires.ftc.teamcode.auto.FieldPoses.p;
import static org.firstinspires.ftc.teamcode.auto.FieldPoses.pose;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker.Cell;

/**
 * The default auto (2026-12-18, the team: the modular HogRider's features made it unreliable). Read {@link #build} top
 * to bottom: that is everything the robot does, in order, the same every run. Preload, GARDEN (2026-12-18: insurance
 * for the first TIP, into the near CELL from the same spot, as HogRiderFixed does), alliance FLOWER, far FLOWER, PARK,
 * every volley standing still: the near ones 36 in. from the CELL's lip (a row of the shot table), the far ones 26.7.
 * <ul>
 *   <li>Every drive is one path. None slows down partway; the two short ones are capped at one speed all the way.</li>
 *   <li>Both far-CELL volleys go from one spot, {@link #FAR_SPOT}, straight in front of the far FLOWER. The robot gets
 *       there without turning (it keeps facing the red wall, the turret points left at the CELL), so the only turns
 *       in place are 90 deg to the far FLOWER and 90 deg back.</li>
 *   <li>A volley feeds when the shooter is ready, or after HogRiderFixed.AIM_MAX_MS whatever it reads.</li>
 *   <li>One clock rule: with {@link #PARK_BY_SEC} left it parks (a volley already feeding finishes first).</li>
 * </ul>
 * The FLOWER pickup (line up, dropdown, press, shimmy) is AutoBlocks.flowerIntake, as tuned on the robot. Which CELL is
 * up is written in the list, so a missed preload is not noticed. Points are RED side; blue is turned round.
 */
public final class SimpleHogRider {
    private SimpleHogRider() {}

    /**
     * Both far-CELL volleys: on the far FLOWER's line, facing the red wall, the turret 110 deg to the left (its limit is
     * 127), 26.7 in. from the far CELL's lip. Not 36 like the preload: that is y 124, where the robot turns 0.4 in. from
     * the FLOWER and the dropdown has no room to come up. The hood and flywheel use the real distance.
     */
    public static final Pose FAR_SPOT = pose(FieldPoses.SCORING_FLOWER_X, 114.233, 180);
    /**
     * PARK on the LOADING ZONE's corner nearest the far wall, facing the red wall (2026-12-18: the alliance partner parks
     * too). Any part of the robot in the zone scores: ~5 in. of its front left corner is in, each way, which leaves the
     * partner ~19 of the zone's 23 in. (y 96 to 115).
     */
    public static final Pose PARK = pose(15.5, FieldPoses.LOADING_ZONE_Y1 + 2, 180);

    /**
     * PRELOAD_ONLY_PARK's PARK (2026-12-19, the team: after the shot "go through the middle and then out the side and
     * then park instead on the other side of the park zone"): the LOADING ZONE's other end, nearest the HIVE, facing the
     * red wall, ~11 in. of the robot in the zone, so the partner keeps PARK's end (8 in. between them).
     */
    public static final Pose PARK_OTHER_END = pose(15.5, FieldPoses.LOADING_ZONE_Y0 + 4, 180);

    /** Speed cap (in/s) for the whole of the two short drives to a shooting spot, so the robot doesn't roll past it. */
    public static double SHORT_DRIVE_SPEED = 30;
    /** {@link #stopAt}: there once this close (in., deg) and this slow (in/s), or after STOP_MAX_MS. */
    public static double STOP_IN = 1.0, STOP_DEG = 4, STOP_SPEED = 2, STOP_MAX_MS = 1200;
    /** Before a volley after a pickup: let the last POLLEN reach the transfer (ms). */
    public static double SETTLE_MS = 200;
    /** Seconds of AUTO kept for the drive to PARK (~1.3 s from FAR_SPOT). 3.0 until 2026-12-18: it cut into the last volley. */
    public static double PARK_BY_SEC = 2.0;

    public static Command build(AutoBlocks b) {
        Cell near = b.hive().nearCell();
        Cell far = near == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
        b.useModularDriving();
        boolean[] parking = {false};

        Command main = sequential(
                Commands.instant(() -> b.robot().tracker.cameraSetsRaised = false),
                b.trackHive(),

                // 1. preload into the near CELL (3 NECTAR + 4 should tip it; the aim stays on it for the GARDEN backup)
                drive(b, "to the near spot", Heading.constant(90), SHORT_DRIVE_SPEED, FieldPoses.TUNED_SHOT),
                stopAt(b, FieldPoses.TUNED_SHOT),
                intakePause(b),
                HogRiderFixed.volley(b, "near CELL", near, HiveSide.START_COUNT, 0, near, HiveSide.START_COUNT + HiveSide.PRELOAD),
                intakeOn(b),

                // 2. GARDEN, head on: insurance for the first TIP (front first, turning left, away from the middle; the
                //    last bit straight down x = 11, so it doesn't slide into the red wall at the line-up)
                drive(b, "to the GARDEN", Heading.tangent(), 0,
                        p(36.0, 36.0), p(11.0, 38.0), FieldPoses.GARDEN_LINEUP),
                b.floorIntake(Leg.GARDEN_INTAKE),

                // 3. back to the near spot, the GARDEN's 4 into the near CELL too (tips the HIVE if the preload didn't:
                //    the far CELL comes up); straight out of the corner first, turning to face the HIVE on the way
                drive(b, "back to the near spot", Heading.squareThen(270, 90, HogRiderFixed.GARDEN_BACK_OUT_SHARE),
                        0, p(14.0, 24.0), FieldPoses.TUNED_SHOT),
                stopAt(b, FieldPoses.TUNED_SHOT),
                intakePause(b),
                HogRiderFixed.volley(b, "near CELL (GARDEN backup)", near, HiveSide.START_COUNT + HiveSide.PRELOAD, SETTLE_MS, far, 0),
                intakeOn(b),

                // 4. alliance FLOWER
                drive(b, "to the alliance FLOWER", Heading.linear(90, 180), 0,
                        p(40.0, 30.0), p(30.513, 46.830), FieldPoses.ALLIANCE_FLOWER_LINEUP),
                b.flowerIntake(Leg.ALLIANCE_FLOWER_INTAKE),

                // 5. straight back, then round to the far spot without turning (the dropdown comes up on the way)
                drive(b, "to the far spot", Heading.constant(180), 0,
                        // not a straight line: that clips the HIVE frame, and the dropdown has to leave the FLOWER straight
                        p(24.0, 46.830), p(32.0, 46.830), p(22.0, 99.0), FAR_SPOT),
                stopAt(b, FAR_SPOT),
                intakePause(b),
                HogRiderFixed.volley(b, "far CELL", far, 0, SETTLE_MS, far, HiveSide.FULL_LOAD),
                intakeOn(b),

                // 6. far FLOWER, straight ahead once turned (flowerIntake turns, then lowers the dropdown)
                b.flowerIntake(Leg.SCORING_FLOWER_INTAKE),

                // 7. straight back to the same spot, turn back, shoot (tips the HIVE)
                drive(b, "back to the far spot", Heading.constant(90), SHORT_DRIVE_SPEED, FAR_SPOT),
                b.dropdownUpToLeave(),
                stopAt(b, FAR_SPOT),
                intakePause(b),
                HogRiderFixed.volley(b, "far CELL", far, HiveSide.FULL_LOAD, SETTLE_MS, near, 0),

                // 8. PARK
                Commands.instant(() -> parking[0] = true),
                drive(b, "park", Heading.constant(180), 0, PARK));

        return b.wrap(java.util.Collections.singletonList(AutoBlocks.PATHS_ONLY ? main : parkInTime(b, main, parking)));
    }

    /**
     * GARDEN_FAR (2026-12-19, the team: "make the paths for them in the same simple style as the simple auto Ethan
     * created", from Mighty Meadow Bots' "3 tip solo auto with shoot on the move" reel): {@link #build}'s pickups in
     * their order. The preload TIPs the HIVE, so the GARDEN's 4 go straight into the far CELL instead of backing the
     * near CELL up; the alliance FLOWER's 4 then TIP it again (2 TIPs, ~22 s in the sim). Their third TIP needs 8 more
     * in the near CELL, two more pickups and volleys from the near side: there's no time for that standing still
     * (~9 s short in the sim), so it PARKs after the second TIP. Not the far FLOWER either: the second TIP dumps the far
     * CELL around the far spot, and a spilled POLLEN on top of the FLOWER's 4 was a G407 MAJOR in the sim. Every shot
     * standing still from the same two spots, as in build.
     */
    public static Command gardenFar(AutoBlocks b) {
        Cell near = b.hive().nearCell();
        Cell far = near == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
        b.useModularDriving();
        boolean[] parking = {false};

        Command main = sequential(
                Commands.instant(() -> b.robot().tracker.cameraSetsRaised = false),
                b.trackHive(),

                // 1. preload into the near CELL (3 NECTAR + 4 should tip it), as build
                drive(b, "to the near spot", Heading.constant(90), SHORT_DRIVE_SPEED, FieldPoses.TUNED_SHOT),
                stopAt(b, FieldPoses.TUNED_SHOT),
                intakePause(b),
                HogRiderFixed.volley(b, "near CELL", near, HiveSide.START_COUNT, 0, far, 0),
                intakeOn(b),

                // 2. GARDEN, as build
                drive(b, "to the GARDEN", Heading.tangent(), 0,
                        p(36.0, 36.0), p(11.0, 38.0), FieldPoses.GARDEN_LINEUP),
                b.floorIntake(Leg.GARDEN_INTAKE),

                // 3. up the red wall side to the far spot, the GARDEN's 4 into the far CELL (straight out of the corner
                //    first, then turning to face the red wall; clear of the alliance FLOWER and the HIVE frame)
                drive(b, "GARDEN to the far spot", Heading.squareThen(270, 180, HogRiderFixed.GARDEN_BACK_OUT_SHARE), 0,
                        p(14.0, 24.0), p(22.0, 60.0), p(22.0, 99.0), FAR_SPOT),
                stopAt(b, FAR_SPOT),
                intakePause(b),
                HogRiderFixed.volley(b, "far CELL (GARDEN)", far, 0, SETTLE_MS, far, HiveSide.FULL_LOAD),
                intakeOn(b),

                // 4. down to the alliance FLOWER, coming in along its line
                drive(b, "to the alliance FLOWER", Heading.constant(180), 0,
                        p(26.0, 99.0), p(32.0, 60.0), p(34.0, 46.830), FieldPoses.ALLIANCE_FLOWER_LINEUP),
                b.flowerIntake(Leg.ALLIANCE_FLOWER_INTAKE),

                // 5. back to the far spot as build, its 4 into the far CELL (the second TIP)
                drive(b, "to the far spot", Heading.constant(180), 0,
                        p(24.0, 46.830), p(32.0, 46.830), p(22.0, 99.0), FAR_SPOT),
                stopAt(b, FAR_SPOT),
                intakePause(b),
                HogRiderFixed.volley(b, "far CELL (alliance FLOWER)", far, HiveSide.FULL_LOAD, SETTLE_MS, near, 0),

                // 6. PARK
                Commands.instant(() -> parking[0] = true),
                drive(b, "park", Heading.constant(180), 0, PARK));

        return b.wrap(java.util.Collections.singletonList(AutoBlocks.PATHS_ONLY ? main : parkInTime(b, main, parking)));
    }

    /**
     * PRELOAD_PARK (2026-12-19, the team): stop waiting for the partner's TIP with this many seconds of AUTO left and
     * PARK without shooting. The far spot, the volley and PARK take ~6 s (sim), up to ~8 with a slow volley.
     */
    public static double TIP_WAIT_LEFT_SEC = 9;
    /**
     * PRELOAD_PARK: after the preload, the far FLOWER and a second volley from the far 36 in. spot only with this many
     * seconds of AUTO left (sim: 11.2 s for the FLOWER, the volley and PARK; the volley has to be done before
     * PARK_BY_SEC); else it PARKs. From FAR_START, with the TIP seen by ~12 s into AUTO there is time for it.
     */
    public static double FLOWER_LEFT_SEC = 13;
    /**
     * PRELOAD_PARK: wait for the partner's TIP with the turret camera (on), or go as soon as the start delay is up and
     * take the far CELL as up (off; init menu "Wait for TIP (camera)"). Off since 2026-12-19, the team: the camera
     * wasn't seeing the TIP; they time it with the start delay instead.
     */
    public static boolean TIP_CAMERA = false;
    /** PRELOAD_PARK: the TIP counts once the tracker has the far CELL up and a sighting this recent (s) agrees. */
    public static double TIP_FRESH_SEC = 0.5;

    /**
     * PRELOAD_PARK (2026-12-19, the team: "our teammate will tip the hive first", then we shoot the preload and PARK).
     * The alliance partner starts at START and its preload TIPs our HIVE; this robot starts on the far wall, the side
     * whose CELL is down (FieldPoses.FAR_START, Routine.start), waits there with the turret camera on the HIVE until it
     * sees the TIP (the far CELL up, {@link #waitForTip}), then drives to FieldPoses.FAR_TUNED_SHOT (36 in. from the far CELL's lip, TUNED_SHOT on the other side) and shoots the preload
     * into the far CELL. Then (2026-12-19, the team: "grab flower using our shimmy method and shoot that from 36 in as
     * well"), with {@link #FLOWER_LEFT_SEC} left, the far FLOWER as {@link #build} takes it and its 4 into the far CELL
     * from the same spot (should TIP the HIVE back). Then PARK where {@link #build} does ({@link #PARK}). No TIP seen with {@link #TIP_WAIT_LEFT_SEC}
     * left: it PARKs without shooting. {@link #TIP_CAMERA} off, PATHS ONLY or TEST MODE: no waiting for the camera,
     * it goes as soon as the start delay is up, as if tipped.
     */
    public static Command preloadPark(AutoBlocks b) {
        return preloadPark(b, true);
    }

    /** PRELOAD_ONLY_PARK (2026-12-19, the team): {@link #preloadPark} without the far FLOWER: the preload, then PARK at {@link #PARK_OTHER_END}. */
    public static Command preloadOnlyPark(AutoBlocks b) {
        return preloadPark(b, false);
    }

    private static Command preloadPark(AutoBlocks b, boolean flower) {
        Cell near = b.hive().nearCell();
        Cell far = near == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING;
        b.useModularDriving();
        boolean[] parking = {false}, tipped = {false};
        HiveTracker tracker = b.robot().tracker;
        // camera off (TIP_CAMERA, or nothing shot: PATHS ONLY / TEST MODE): the start delay did the waiting
        boolean camera = TIP_CAMERA && AutoBlocks.SHOOTING && !AutoBlocks.PATHS_ONLY;
        Command shootFar = sequential(
                // off the far wall first (the far FLOWER is beside the start), then over to the spot, facing the HIVE all the way
                drive(b, "to the far 36 in. spot", Heading.constant(270), SHORT_DRIVE_SPEED,
                        p(FieldPoses.FAR_START.x(), 120.0), FieldPoses.FAR_TUNED_SHOT),
                stopAt(b, FieldPoses.FAR_TUNED_SHOT),
                intakePause(b),
                HogRiderFixed.volley(b, "far CELL", far, 0, 0, far, HiveSide.PRELOAD),
                // the far FLOWER as the main auto takes it, when there's time for it and the volley after it
                Commands.conditional(() -> flower && (AutoBlocks.PATHS_ONLY || b.clock().secondsLeft() >= FLOWER_LEFT_SEC), sequential(
                        intakeOn(b),
                        drive(b, "to the far spot", Heading.linear(270, 180), 0, FAR_SPOT),
                        b.flowerIntake(Leg.SCORING_FLOWER_INTAKE),
                        drive(b, "back to the far spot", Heading.constant(90), SHORT_DRIVE_SPEED, FAR_SPOT),
                        b.dropdownUpToLeave(),
                        // facing the red wall by the end, then it turns to face the HIVE on the spot, as on the way here
                        drive(b, "back to the far 36 in. spot", Heading.linear(90, 180), 0, FieldPoses.FAR_TUNED_SHOT),
                        stopAt(b, FieldPoses.FAR_TUNED_SHOT),
                        intakePause(b),
                        HogRiderFixed.volley(b, "far CELL (FLOWER)", far, HiveSide.PRELOAD, SETTLE_MS, near, 0)), // (should TIP it)
                        Commands.instant(() -> {})),
                Commands.instant(() -> parking[0] = true),
                flower ? drive(b, "park", Heading.constant(180), 0, p(46.0, 116.0), PARK) // (dips first: away from the far FLOWER as it turns)
                        // no FLOWER: down toward the middle first (clear of the HIVE frame), then out to the red wall side
                        : drive(b, "park: through the middle, out the side", Heading.linear(270, 180), 0,
                                p(54.0, 104.0), p(36.0, 102.0), PARK_OTHER_END));
        Command noTip = sequential(
                Commands.instant(() -> parking[0] = true),
                drive(b, "no TIP seen: park", Heading.linear(270, 180), 0,
                        p(FieldPoses.FAR_START.x(), 122.0), PARK)); // (off the wall first, turning on the way)
        Command main = sequential(
                b.trackHive(), // (the camera is on the turret: it looks where the turret aims)
                camera ? waitForTip(b, far, tipped) : Commands.instant(() -> { tracker.setRaisedCell(far); tipped[0] = true; }),
                Commands.conditional(() -> tipped[0], shootFar, noTip));
        return b.wrap(java.util.Collections.singletonList(AutoBlocks.PATHS_ONLY ? main : parkInTime(b, main, parking)));
    }

    /**
     * Camera on until it sees the far CELL up ({@link #TIP_FRESH_SEC}; the tracker takes FRAMES_TO_CONFIRM_TIP frames
     * to change CELL, mid-TIP frames count for nothing), or {@link #TIP_WAIT_LEFT_SEC} is reached. Then the camera
     * has no say again: the far CELL stays the one aimed at.
     */
    private static Command waitForTip(AutoBlocks b, Cell far, boolean[] tipped) {
        HiveTracker tracker = b.robot().tracker;
        return step("camera: waiting for the partner's TIP", sequential(
                Commands.instant(() -> tracker.cameraSetsRaised = true),
                Commands.waitUntil(() -> (tipped[0] = tipSeen(tracker, far)) || b.clock().secondsLeft() <= TIP_WAIT_LEFT_SEC),
                Commands.instant(() -> tracker.cameraSetsRaised = false)));
    }

    private static boolean tipSeen(HiveTracker tracker, Cell far) {
        if (tracker.raisedCell() != far || tracker.lastSeenCell() == null || tracker.secondsSinceSeen() > TIP_FRESH_SEC) return false;
        Boolean raised = HiveTracker.isRaisedHeight(tracker.lastSeenHeight());
        if (raised == null) return false;
        Cell seen = tracker.lastSeenCell();
        return (raised ? seen : seen == Cell.SCORING ? Cell.AUDIENCE : Cell.SCORING) == far;
    }

    /** {@code main}, but with PARK_BY_SEC left it stops whatever it is doing and parks (unless it already is {@code parking}). */
    private static Command parkInTime(AutoBlocks b, Command main, boolean[] parking) {
        boolean[] late = {false};
        return sequential(
                race(main, Commands.waitUntil(() -> late[0] = b.clock().secondsLeft() <= PARK_BY_SEC
                        && !parking[0] && b.robot().intake.mode() != Intake.Mode.FEED)),
                Commands.conditional(() -> late[0], sequential(
                        b.leaveFlower(), b.dropdownUpToLeave(),
                        // from the audience half, round the HIVE frame first
                        Commands.conditional(() -> b.paths().alliance.fromRed(b.follower().pose()).y() < 60,
                                drive(b, "out of time: park", Heading.constant(180), 0, p(18.0, 40.0), p(18.0, 90.0), PARK),
                                drive(b, "out of time: park", Heading.constant(180), 0, PARK))),
                        Commands.instant(() -> {})));
    }

    /** One path from where the robot is through {@code red} (control points, then the end). {@code maxSpeed} 0 = no cap. */
    private static Command drive(AutoBlocks b, String label, Heading heading, double maxSpeed, Pose... red) {
        Follower f = b.follower();
        return step(label, AutoCommands.follow(f, () -> {
            Pose[] pts = new Pose[red.length + 1];
            pts[0] = f.pose();
            for (int i = 0; i < red.length; i++) pts[i + 1] = b.paths().pose(red[i]);
            if (pts[0].distance(pts[red.length]) < 1) return null; // already there
            Path path = heading.applyTo(pts.length == 2 ? Paths.line(pts[0], pts[1]) : Paths.curve(pts), b.paths().alliance);
            return maxSpeed > 0 && f.algorithm() instanceof Foresight
                    ? path.with(((Foresight) f.algorithm()).config.maxVelocityConstraint.at(maxSpeed)) : path;
        }, false));
    }

    /** Hold {@code red} (position and heading) until the robot is there and still, at most STOP_MAX_MS. */
    private static Command stopAt(AutoBlocks b, Pose red) {
        Follower f = b.follower();
        Pose spot = b.paths().pose(red);
        return step("stop on the spot", sequential(
                Commands.instant(() -> f.hold(spot)),
                race(Commands.waitUntil(() -> {
                    double off = f.pose().heading() - spot.heading();
                    return f.pose().distance(spot) <= STOP_IN
                            && Math.abs(Math.atan2(Math.sin(off), Math.cos(off))) <= Math.toRadians(STOP_DEG)
                            && f.velocity().toVector2D().magnitude() <= STOP_SPEED;
                }), Commands.waitMs(STOP_MAX_MS))));
    }

    /**
     * Before each volley (the team, 2026-12-18): the intake AND the transfer off (Intake.stop: both motors stopped,
     * braking) for at least this long (ms), and they stay off until the volley feeds (both on). Turning the intake back
     * on before the volley let a ball into the shooter early: intaking, the roller pushes and the stopped transfer only
     * half brakes (TRANSFER_INTAKE_EASE).
     */
    public static double INTAKE_PAUSE_MS = 500;

    private static Command intakePause(AutoBlocks b) {
        if (AutoBlocks.PATHS_ONLY || INTAKE_PAUSE_MS <= 0) return Commands.instant(() -> {});
        Robot robot = b.robot();
        return sequential(Commands.instant(robot.intake::stop), Commands.waitMs(INTAKE_PAUSE_MS));
    }

    /** The intake stays on while driving (a volley stops it). */
    private static Command intakeOn(AutoBlocks b) {
        Robot robot = b.robot();
        return Commands.instant(() -> { if (!AutoBlocks.PATHS_ONLY) robot.intake.intake(); });
    }
}
