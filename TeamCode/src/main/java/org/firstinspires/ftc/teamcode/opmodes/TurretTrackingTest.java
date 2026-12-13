package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.CorrectedLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelCommands;
import org.firstinspires.ftc.teamcode.subsystems.shooter.SingleBallFeed;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretCommands;

import java.util.function.Supplier;

/**
 * Bring-up OpMode for the turret, shooter (flywheel + hood) and intake, and the tool for filling in the shot table.
 *
 * Init: X = blue, B = red, dpad up/down = which CELL starts raised.
 * Run:  A = track, Y = hold forward, bumpers = trim -/+ 1 degree.
 *       Hold right trigger = flywheel and hood at the table values for the current distance.
 *       Dpad up/down = RPM offset +/- 50, dpad right/left = shot angle offset +/- 1 deg (steeper / flatter), on top
 *       of the table. Back = reset both offsets. To tune a distance: change the offsets until shots go in, then copy
 *       "Distance", "Flywheel target" and "Hood shot angle cmd" into the TABLE_* arrays in FlywheelConstants.
 *       Hold left trigger = intake (transfer off), hold B = eject.
 *       X = shoot everything once the shooter is ready, right stick button = feed everything immediately.
 *       Both run the two intake motors for FEED_ALL_SEC, with the flywheel's shot boost.
 *       "Shots seen / rpm drops" shows how much each ball slowed the wheel: if later balls in a burst drop it
 *       much more (or the wheel hasn't recovered), speed loss is what makes them land short.
 *
 * Until Pedro is tuned ({@link Constants#create} returns null) the robot pose is fixed at {@link #START_POSE},
 * so put the robot there and leave it still; the turret will still follow the HIVE using the camera correction.
 */
@TeleOp
public class TurretTrackingTest extends OpMode {
    /** Pedro coordinates: audience-side tile row, centered, facing the far wall (see FAR_WALL_DIRECTION_DEG). */
    public static Pose START_POSE = new Pose(72, 24, Math.toRadians(90));

    private Alliance alliance = Alliance.RED;
    private HiveTracker.Cell startRaised = HiveTracker.startingRaisedCell(Alliance.RED);
    private Follower follower;
    private Turret turret;
    private Flywheel flywheel;
    private Intake intake;
    private Command feeding = Command.NOOP;
    private double rpmOffset = 0;
    private double angleOffset = 0;
    private boolean lastLeftBumper, lastRightBumper, lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight, lastX,
            lastStickButton;

    @Override
    public void init() {
        Scheduler.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        flywheel = new Flywheel(hardwareMap);
        intake = new Intake(hardwareMap);
        follower = Constants.create(hardwareMap);
        if (follower != null) follower.setPose(START_POSE);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            startRaised = HiveTracker.startingRaisedCell(alliance);
        }
        if (gamepad1.b && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            startRaised = HiveTracker.startingRaisedCell(alliance);
        }
        if (gamepad1.dpad_up) startRaised = HiveTracker.Cell.SCORING;
        if (gamepad1.dpad_down) startRaised = HiveTracker.Cell.AUDIENCE;
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Raised CELL at start (dpad)", startRaised);
        telemetry.addData("Follower", follower == null ? "NOT CONFIGURED - using fixed START_POSE" : "ok");
    }

    @Override
    public void start() {
        // The camera needs the alliance, so the turret is built once the driver has chosen.
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance, 0);
        tracker.setRaisedCell(startRaised);
        Supplier<Pose> pose = follower != null ? follower::pose : () -> START_POSE;
        turret = new Turret(hardwareMap, pose, tracker);
        TurretCommands.track(turret).schedule();
    }

    @Override
    public void loop() {
        if (follower != null) {
            // Pedro wants strafe positive to the LEFT and turn positive counterclockwise; stick x is positive right.
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            follower.update();
        }

        if (gamepad1.a) TurretCommands.track(turret).schedule();
        if (gamepad1.y) TurretCommands.holdAngle(turret, 0).schedule();
        if (gamepad1.left_bumper && !lastLeftBumper) turret.setTrimDegrees(turret.trimDegrees() - 1);
        if (gamepad1.right_bumper && !lastRightBumper) turret.setTrimDegrees(turret.trimDegrees() + 1);
        lastLeftBumper = gamepad1.left_bumper;
        lastRightBumper = gamepad1.right_bumper;

        if (gamepad1.dpad_up && !lastDpadUp) rpmOffset += 50;
        if (gamepad1.dpad_down && !lastDpadDown) rpmOffset -= 50;
        if (gamepad1.dpad_right && !lastDpadRight) angleOffset += 1;
        if (gamepad1.dpad_left && !lastDpadLeft) angleOffset -= 1;
        if (gamepad1.back) {
            rpmOffset = 0;
            angleOffset = 0;
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;

        if (gamepad1.x && !lastX) {
            feeding = Groups.sequential(Commands.waitUntil(flywheel::isReady),
                    SingleBallFeed.ENABLED // SingleBallFeed experiment: keep only the else branch to remove it
                            ? SingleBallFeed.feed(flywheel, intake, () -> true)
                            : FlywheelCommands.boostedFeed(flywheel, IntakeCommands.feedAll(intake)));
            feeding.schedule();
        }
        if (gamepad1.right_stick_button && !lastStickButton) {
            feeding = FlywheelCommands.boostedFeed(flywheel, IntakeCommands.feedAll(intake));
            feeding.schedule();
        }
        lastX = gamepad1.x;
        lastStickButton = gamepad1.right_stick_button;
        if (!feeding.isScheduled()) {
            if (gamepad1.left_trigger > 0.5) IntakeCommands.intake(intake).schedule();
            else if (gamepad1.b) IntakeCommands.eject(intake).schedule();
            else if (intake.mode() != Intake.Mode.STOP) IntakeCommands.stop(intake).schedule();
        }

        Scheduler.execute();
        turret.update();
        if (follower != null && follower.localizer instanceof CorrectedLocalizer) {
            turret.correctPose((CorrectedLocalizer) follower.localizer);
        }
        if (gamepad1.right_trigger > 0.5) {
            flywheel.setTargetRpm(Flywheel.rpmForDistance(turret.targetDistance()) + rpmOffset);
            flywheel.setShotAngle(Flywheel.shotAngleForDistance(turret.targetDistance()) + angleOffset);
        } else {
            flywheel.stop();
        }
        flywheel.update();
        intake.update();

        if (follower != null) telemetry.addData("Pose", follower.pose());
        if (follower != null && follower.localizer instanceof CorrectedLocalizer) {
            double[] offset = ((CorrectedLocalizer) follower.localizer).offset();
            telemetry.addData("Pose correction applied", "(%.1f, %.1f) in", offset[0], offset[1]);
        }
        telemetry.addData("Distance (in) / RPM offset / angle offset", "%.1f / %+.0f / %+.0f deg",
                turret.targetDistance(), rpmOffset, angleOffset);
        turret.addTelemetry(telemetry);
        flywheel.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        if (flywheel != null) flywheel.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.tracker().close();
        Scheduler.reset();
    }
}
