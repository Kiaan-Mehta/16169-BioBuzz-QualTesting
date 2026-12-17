package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.MatchState;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.FieldPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCommands;
import org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelCommands;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretCommands;

import static org.firstinspires.ftc.teamcode.opmodes.TeleOpControls.*;

/**
 * Match TeleOp. If an auto just ran, it continues from auto's final pose and HIVE state ({@link MatchState});
 * otherwise it starts from the auto start pose for the alliance chosen in init.
 *
 * Controls are set in {@link TeleOpControls}; change a button there. Defaults:
 * gamepad1 (driver): left stick = drive and strafe, right stick = turn. Robot-centric (stick up = toward the
 *   intake) unless {@code TeleOpControls.FIELD_CENTRIC}; then start = re-zero field-centric (point the robot away
 *   from you first). In init: X = blue, B = red, back = ignore auto's saved state.
 *   A = intake on / off, B = eject on / off (press, not hold; pressing either while a shot still waits for aim
 *   or speed drops that shot), Y = shoot everything (back to back, once aimed and at speed; it can't be
 *   cancelled once it feeds), right bumper = lower / raise the dropdown.
 * gamepad2 (operator): A = turret track, Y = turret forward (locked straight; the shoot button then fires straight
 *   ahead and doesn't switch back to tracking, A does), dpad left/right = turret trim (1 deg a press, on top of
 *   tracking or the lock), dpad up/down = override raised CELL (up = SCORING / far side, down = AUDIENCE side).
 * The turret aims from odometry only (TurretConstants.CAMERA_CORRECTION off); the camera only picks the raised CELL.
 * The flywheel and hood hold the speed and angle for the turret's distance to the raised CELL the whole time.
 */
@TeleOp
public class BioBuzzTeleOp extends OpMode {
    /** Driver Station name. The bare @TeleOp uses the class name, so the autos preselect this. */
    public static final String NAME = "BioBuzzTeleOp";

    private Follower follower;
    private Robot robot;
    private Alliance alliance = Alliance.RED;
    private boolean useAutoState;
    private double driverForwardHeading;
    private Command shooting = Command.NOOP;
    /** What the intake toggles last asked for (STOP, INTAKE or EJECT); applied whenever no shot is running. */
    private Intake.Mode intakeToggle = Intake.Mode.STOP;
    private final TeleOpControls.Reader controls = new TeleOpControls.Reader();

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            throw new IllegalStateException("Pedro is not configured yet: fill in pedro/Constants.create()");
        }
        useAutoState = MatchState.hasFreshAutoState();
        if (useAutoState) alliance = MatchState.alliance;
    }

    @Override
    public void init_loop() {
        controls.update(gamepad1, gamepad2);
        if (controls.held(SELECT_BLUE)) alliance = Alliance.BLUE;
        if (controls.held(SELECT_RED)) alliance = Alliance.RED;
        if (controls.held(IGNORE_AUTO_STATE)) useAutoState = false;

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Drive", FIELD_CENTRIC ? "field-centric" : "robot-centric");
        if (useAutoState) {
            telemetry.addData("Using auto state", "pose %s, raised %s, %.0f s old (back = ignore)",
                    MatchState.pose, MatchState.raisedCell, MatchState.ageSeconds());
        } else {
            telemetry.addData("Using auto state", "no - starting from the auto start pose");
            telemetry.addLine("PLACE ROBOT (same as auto): " + FieldPoses.placement(alliance));
        }
    }

    @Override
    public void start() {
        // No auto just ran: the robot starts where the autos do (FieldPoses.START, turned for blue as auto does).
        Pose startPose = useAutoState ? MatchState.pose : alliance.fromRed(FieldPoses.START);
        follower.setPose(startPose);
        follower.update();

        robot = new Robot(hardwareMap, alliance, follower);
        if (useAutoState && MatchState.raisedCell != null) {
            robot.tracker.restore(MatchState.raisedCell, MatchState.hiveCorrectionX, MatchState.hiveCorrectionY,
                    MatchState.hiveSeenByCamera);
        }
        MatchState.clear();

        // Drivers stand at their alliance wall: red looks toward +X (heading 0), blue toward -X.
        driverForwardHeading = alliance == Alliance.RED ? 0 : Math.PI;
        TurretCommands.track(robot.turret).schedule();
    }

    @Override
    public void loop() {
        controls.update(gamepad1, gamepad2);
        drive();
        operate();

        Scheduler.execute();
        // Every loop, the whole match: the flywheel speed and hood angle for the turret's distance to the raised CELL.
        robot.flywheel.setTargetForDistance(robot.turret.targetDistance());
        robot.update();

        Pose pose = follower.pose();
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        robot.addTelemetry(telemetry);
    }

    private void drive() {
        // Pedro wants strafe positive to the LEFT and turn positive counterclockwise; the sticks read right positive.
        double forward = controls.value(DRIVE_FORWARD);
        double left = -controls.value(DRIVE_STRAFE);
        double turn = -controls.value(DRIVE_TURN);
        if (FIELD_CENTRIC) {
            if (controls.pressed(RESET_FIELD_CENTRIC)) driverForwardHeading = follower.pose().heading();
            DrivePowers powers = ManualDrive.fieldCentric(forward, left, turn,
                    follower.pose().heading() - driverForwardHeading);
            follower.manual(powers);
        } else {
            follower.manual(forward, left, turn);
        }
        follower.update();
    }

    private void operate() {
        // Turret
        if (controls.pressed(TURRET_TRACK)) TurretCommands.track(robot.turret).schedule();
        if (controls.pressed(TURRET_FORWARD)) TurretCommands.holdAngle(robot.turret, 0).schedule();
        if (controls.pressed(TURRET_TRIM_LEFT)) robot.turret.setTrimDegrees(robot.turret.trimDegrees() + 1);
        if (controls.pressed(TURRET_TRIM_RIGHT)) robot.turret.setTrimDegrees(robot.turret.trimDegrees() - 1);
        if (controls.pressed(RAISED_CELL_SCORING)) robot.tracker.setRaisedCell(HiveTracker.Cell.SCORING);
        if (controls.pressed(RAISED_CELL_AUDIENCE)) robot.tracker.setRaisedCell(HiveTracker.Cell.AUDIENCE);

        // Dropdown
        if (controls.pressed(DROPDOWN_TOGGLE)) robot.dropdown.toggle();

        // Shooting
        // A second press while a shot runs does nothing (restarting it would cut a volley mid-feed).
        if (controls.pressed(SHOOT) && !shooting.isScheduled()) startShooting();

        // Intake / eject toggle on each press. During a shot the press is kept and applied once the shot ends.
        if (controls.pressed(INTAKE)) toggleIntake(Intake.Mode.INTAKE);
        if (controls.pressed(EJECT)) toggleIntake(Intake.Mode.EJECT);
        if (!shooting.isScheduled() && robot.intake.mode() != intakeToggle) {
            if (intakeToggle == Intake.Mode.INTAKE) IntakeCommands.intake(robot.intake).schedule();
            else if (intakeToggle == Intake.Mode.EJECT) IntakeCommands.eject(robot.intake).schedule();
            else IntakeCommands.stop(robot.intake).schedule();
        }
    }

    private void toggleIntake(Intake.Mode mode) {
        intakeToggle = intakeToggle == mode ? Intake.Mode.STOP : mode;
        // There is no cancel button: a shot still waiting for aim or speed (it can wait forever if the CELL is out
        // of the turret's reach) gives way to the intake. Once it feeds, it finishes the volley.
        if (shooting.isScheduled() && robot.intake.mode() != Intake.Mode.FEED) shooting.cancel();
    }

    private void startShooting() {
        // The intake stops while the shot waits (the stopped transfer holds the balls) and stays off afterwards,
        // until A or B is pressed again.
        intakeToggle = Intake.Mode.STOP;
        robot.intake.stop(); // directly: the shot's group may claim the intake before a scheduled stop runs
        // Turret locked (turret forward): shoot where it points, without switching it back to tracking.
        shooting = robot.turret.mode() == Turret.Mode.FIXED
                ? FlywheelCommands.shootAsAimed(robot.flywheel, robot.turret, IntakeCommands.feedAll(robot.intake))
                : FlywheelCommands.shoot(robot.flywheel, robot.turret, IntakeCommands.feedAll(robot.intake));
        shooting.schedule();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
        Scheduler.reset();
    }
}
