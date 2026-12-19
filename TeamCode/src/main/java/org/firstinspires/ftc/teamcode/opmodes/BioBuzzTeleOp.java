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
 *   A = intake on / off, B = eject on / off (press, not hold), Y = shoot everything (back to back, at once: no
 *   wait for aim, flywheel speed or hood; it can't be cancelled once it feeds; afterwards the intake goes back to
 *   intaking / ejecting / off as it was before the shot), right bumper = lower / raise the
 *   dropdown.
 * gamepad2 (operator): A = turret track, Y = turret forward (locked straight; shooting doesn't change it, A does), dpad left/right = turret trim (1 deg a press, on top of
 *   tracking or the lock), dpad up/down = set the raised CELL by hand (up = SCORING / far side, down = AUDIENCE side;
 *   it stays until changed, so press again after every TIP), B = let the camera pick the raised CELL again,
 *   X = pose reset (robot parked on FieldPoses.RESET_SPOT_RED facing 0 / _BLUE facing 180: x, y and heading snap
 *   there; rumbles).
 * The turret aims from odometry only (TurretConstants.CAMERA_CORRECTION off); the camera only picks the raised CELL,
 * until driver 2 sets it by hand.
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
    /** Loop timing for telemetry: a slow loop makes a tracking turret lag (it gets a new target once per loop). */
    private long lastLoopNanos = 0, loopMaxAtNanos = 0;
    private double loopMs = 0, loopAvgMs = 0, loopMaxMs = 0;
    /** The last pose reset's move {dx, dy (in.), dHeading (deg)}, null before the first; and when it happened. */
    private double[] lastReset;
    private long lastResetNanos;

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
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1e6;
            loopAvgMs = loopAvgMs == 0 ? loopMs : loopAvgMs + 0.05 * (loopMs - loopAvgMs);
            if (loopMs >= loopMaxMs || now - loopMaxAtNanos > 2_000_000_000L) {
                loopMaxMs = loopMs;
                loopMaxAtNanos = now;
            }
        }
        lastLoopNanos = now;
        controls.update(gamepad1, gamepad2);
        drive();
        operate();

        Scheduler.execute();
        // Every loop, the whole match: the flywheel speed and hood angle for the turret's distance to the raised CELL.
        robot.flywheel.setTargetForDistance(robot.turret.targetDistance());
        robot.update();
        // After robot.update, like the camera's pose correction: follower.update reads the new pose next loop.
        if (controls.pressed(RESET_POSE)) resetPose();

        telemetry.addData("CELL up", "%s  (%s)", robot.tracker.raisedCell() == HiveTracker.Cell.SCORING ? "FAR" : "AUDIENCE",
                robot.tracker.cameraSetsRaised ? "camera" : "BY HAND: press again after a TIP, B = camera");
        Pose pose = follower.pose();
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Pose reset (driver 2)", lastReset == null ? "not used yet"
                : String.format(java.util.Locale.US, "moved %.1f, %.1f in, %.1f deg (the drift it fixed), %.0f s ago",
                        lastReset[0], lastReset[1], lastReset[2], (System.nanoTime() - lastResetNanos) / 1e9));
        telemetry.addData("Loop (ms) now / avg / max 2 s", "%.0f / %.0f / %.0f", loopMs, loopAvgMs, loopMaxMs);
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
        if (controls.pressed(RAISED_CELL_SCORING)) setRaisedByHand(HiveTracker.Cell.SCORING);
        if (controls.pressed(RAISED_CELL_AUDIENCE)) setRaisedByHand(HiveTracker.Cell.AUDIENCE);
        if (controls.pressed(RAISED_CELL_CAMERA)) {
            robot.tracker.cameraSetsRaised = true;
            (RAISED_CELL_CAMERA.gamepad == 1 ? gamepad1 : gamepad2).rumbleBlips(2);
        }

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

    /**
     * Driver 2, robot parked on the alliance's reset spot and facing its heading: the odometry pose jumps to it, so
     * the distance (the hood angle and flywheel speed) and the aim are right again. Rumbles to confirm.
     */
    private void resetPose() {
        Pose spot = alliance == Alliance.RED ? FieldPoses.RESET_SPOT_RED : FieldPoses.RESET_SPOT_BLUE;
        lastReset = robot.resetPose(spot);
        lastResetNanos = System.nanoTime();
        (RESET_POSE.gamepad == 1 ? gamepad1 : gamepad2).rumble(300);
    }

    /** Driver 2 says which CELL is up: the turret, hood and flywheel go to it, and the camera can't change it back. */
    private void setRaisedByHand(HiveTracker.Cell cell) {
        robot.tracker.cameraSetsRaised = false;
        robot.tracker.setRaisedCell(cell);
        gamepad2.rumble(150);
    }

    private void toggleIntake(Intake.Mode mode) {
        intakeToggle = intakeToggle == mode ? Intake.Mode.STOP : mode;
        // There is no cancel button. A shot feeds at once (the loop after the press), and once it feeds it finishes
        // the volley; pressed in that same loop, the intake wins and the shot is dropped.
        if (shooting.isScheduled() && robot.intake.mode() != Intake.Mode.FEED) shooting.cancel();
    }

    private void startShooting() {
        // The intake stops for the shot, and afterwards goes back to what it was doing before (intakeToggle is kept:
        // operate() applies it once the shot ends). A or B during the shot changes what it goes back to.
        robot.intake.stop(); // directly: the shot's group may claim the intake before a scheduled stop runs
        // Fires at once: no wait for aim, flywheel speed or hood, and the turret stays as driver 2 left it.
        shooting = FlywheelCommands.shootNow(robot.flywheel, robot.turret, IntakeCommands.feedAll(robot.intake));
        shooting.schedule();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
        Scheduler.reset();
    }
}
