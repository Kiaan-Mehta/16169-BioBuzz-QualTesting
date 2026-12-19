package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.MatchState;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoBlocks;
import org.firstinspires.ftc.teamcode.auto.AutoClock;
import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.auto.AutoPaths;
import org.firstinspires.ftc.teamcode.auto.FieldPoses;
import org.firstinspires.ftc.teamcode.auto.Routine;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * BIOBUZZ auto. {@link RedAuto} and {@link BlueAuto} share this code; every pose is written for RED
 * ({@link FieldPoses}, {@link org.firstinspires.ftc.teamcode.auto.Leg}) and rotated for BLUE by
 * {@link Alliance#fromRed}.
 *
 * During init, gamepad 1 picks the auto type (MODULAR / NON-MODULAR, {@link #NON_MODULAR}), the routine ({@link Routine}), a start delay, PATHS ONLY (drives the paths and nothing
 * else; see {@link AutoBlocks#PATHS_ONLY}) and how long it stops at the end of each path, SHOOTING (OFF = test mode: drives and picks up, never shoots; see
 * {@link AutoBlocks#SHOOTING}), whether to shoot on the move and the POLLEN camera:
 * D-pad up/down chooses a line, D-pad left/right changes it. The choice is remembered until the app restarts.
 * All paths are built in init, so nothing heavy runs when the match starts.
 *
 * The robot pose and HIVE state are saved to {@link MatchState} every loop for {@link BioBuzzTeleOp}.
 */
public abstract class BioBuzzAuto extends OpMode {
    protected abstract Alliance alliance();

    /** RED start pose, read by BioBuzzTeleOp when no auto ran. Edit {@link FieldPoses#START}, not these. */
    public static final double START_X = FieldPoses.START.x();
    public static final double START_Y = FieldPoses.START.y();
    public static final double START_HEADING = Math.toDegrees(FieldPoses.START.heading());

    // Init-menu choices; static so they carry over between matches.
    public static Routine routine = Routine.SIMPLE_HOG_RIDER;
    /**
     * Init menu "Auto type" (2026-12-17, until the team picks one): MODULAR (default) runs {@link #routine}, planned by
     * AutoBlocks.plan; NON-MODULAR runs the fixed, odometry-only HogRider (Routine.HOG_RIDER_FIXED, HogRiderFixed).
     */
    public static boolean NON_MODULAR = false;

    /**
     * True for the OpModes that always run the non-modular HogRider ("Red Auto Non-Modular", "Blue Auto
     * Non-Modular"), whatever the init menu's Auto type says; the plain "Red Auto" / "Blue Auto" follow the menu.
     */
    protected boolean alwaysNonModular() {
        return false;
    }

    private boolean nonModular() {
        return alwaysNonModular() || NON_MODULAR;
    }

    /** The routine START runs: the fixed HogRider when non-modular, else the one picked. */
    private Routine running() {
        return nonModular() ? Routine.HOG_RIDER_FIXED : routine;
    }
    public static double startDelaySec = 0;
    public static double MAX_DELAY_SEC = 15, DELAY_STEP_SEC = 0.5;
    /** PATHS ONLY: stop this long at the end of every path to check the robot is where the code meant it to be. */
    public static double pauseSec = 0;
    public static double MAX_PAUSE_SEC = 10, PAUSE_STEP_SEC = 0.5;
    private static final String[] MENU = {"Auto type", "Routine", "Start delay", "Paths only", "Pause at each point", "Shooting", "Shoot on the move", "HIVE tip check", "Wait for TIP (camera)"};
    private int menuLine = 0;

    private Follower follower;
    private Robot robot;
    private AutoPaths paths;
    private final AutoClock clock = new AutoClock();
    /** The blocks the running routine was built from (null until start). */
    private AutoBlocks blocks;
    private final String missingLegs = Routine.missingLegs();

    @Override
    public void init() {
        Scheduler.reset();
        Alliance alliance = alliance();

        follower = Constants.create(hardwareMap);
        if (follower == null) {
            throw new IllegalStateException("Pedro is not configured yet: fill in pedro/Constants.create()");
        }
        paths = new AutoPaths(alliance, follower);
        follower.setPose(paths.pose(running().start())); // (FieldPoses.START, or PRELOAD_PARK's far-wall start)
        follower.update();

        // Built in init so the turret camera is already streaming at the start.
        robot = new Robot(hardwareMap, alliance, follower);
        MatchState.saveFromAuto(follower.pose(), alliance, robot.tracker);
    }

    @Override
    public void init_loop() {
        updateMenu();

        telemetry.addLine("===== " + alliance() + " AUTO: " + (nonModular() ? "NON-MODULAR" : routine == Routine.SIMPLE_HOG_RIDER ? "SIMPLE" : "MODULAR") + " =====");
        telemetry.addLine("PLACE ROBOT: " + running().placement(alliance())
                + (AutoBlocks.PATHS_ONLY ? ", NO POLLEN (paths only)"
                        : AutoBlocks.SHOOTING ? ", 4 POLLEN preloaded" : ", NO POLLEN (shooting off: test mode)"));
        String[] values = {
                alwaysNonModular() ? "NON-MODULAR (this OpMode always is; Red/Blue Auto follow this line)"
                        : NON_MODULAR ? "NON-MODULAR (fixed HogRider, odometry only)" : "the routine below",
                nonModular() ? "(non-modular) " + Routine.HOG_RIDER_FIXED.label : routine.label,
                String.format("%.1f s", startDelaySec),
                AutoBlocks.PATHS_ONLY ? "ON  ** drives the paths only: no intake, dropdown, shooter, turret, camera grabs or camera pose correction; load no POLLEN; turn the Driver Station's 30 s timer off **" : "OFF",
                AutoBlocks.PATHS_ONLY ? (pauseSec > 0 ? String.format("%.1f s at the end of every path", pauseSec) : "0 s (no stops)") : "(paths only)",
                AutoBlocks.PATHS_ONLY ? "(paths only)" : AutoBlocks.SHOOTING ? "ON" : "OFF  ** TEST MODE: no flywheel, turret or feeding; load no POLLEN, stock only the first pickup **",
                // still matters in PATHS ONLY: it decides the headings on the legs and the turns to the HIVE
                AutoBlocks.PATHS_ONLY ? (AutoBlocks.SHOOT_WHILE_DRIVING ? "ON (paths only: drives the moving-shot headings)"
                        : "OFF (paths only: stops and turns to the HIVE where it would shoot)")
                        : AutoBlocks.SHOOT_WHILE_DRIVING ? "ON" : "OFF (stop, then shoot)",
                !AutoBlocks.SHOOTING || AutoBlocks.PATHS_ONLY ? "(needs shooting)"
                        : !AutoBlocks.CAMERA_SETS_RAISED ? "(camera off: AutoBlocks.CAMERA_SETS_RAISED; the count decides)"
                        : AutoBlocks.CHECK_TIPS ? "ON (camera checks each TIP; if the HIVE didn't tip, refill and shoot that CELL again)"
                        : "OFF (trust the count)",
                running() != Routine.PRELOAD_PARK ? "(Partner TIP routine only)"
                        : org.firstinspires.ftc.teamcode.auto.SimpleHogRider.TIP_CAMERA ? "ON (waits until the camera sees the partner's TIP)"
                        : "OFF (goes when the start delay is up: set the delay to after the partner's TIP)"
        };
        for (int i = 0; i < MENU.length; i++) {
            telemetry.addLine((i == menuLine ? ">> " : "   ") + MENU[i] + ": " + values[i]);
        }
        telemetry.addLine("   " + running().description);
        telemetry.addLine("D-pad up/down: choose   left/right: change");
        if (!missingLegs.isEmpty()) telemetry.addLine("!! Missing legs: " + missingLegs);
        Pose start = follower.pose();
        telemetry.addData("Start pose", "(%.1f, %.1f, %.0f deg), set again at START",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Raised CELL at start", robot.tracker.raisedCell());
        telemetry.addData("Camera", robot.tracker.cameraState());
        telemetry.addData("POLLEN count", AutoBlocks.USE_POLLEN_CAMERA ? "camera" : "by the plan (no count)");
    }

    /** The WasPressed methods clear themselves when read, so each is read exactly once per loop. */
    private void updateMenu() {
        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        boolean right = gamepad1.dpadRightWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed();

        if (up) menuLine = (menuLine + MENU.length - 1) % MENU.length;
        if (down) menuLine = (menuLine + 1) % MENU.length;
        int dir = right ? 1 : left ? -1 : 0;
        if (dir == 0) return;

        switch (menuLine) {
            case 0:
                if (!alwaysNonModular()) NON_MODULAR = !NON_MODULAR;
                break;
            case 1:
                if (nonModular()) break; // the fixed HogRider has no choices
                Routine[] all = Routine.values();
                do routine = all[(routine.ordinal() + dir + all.length) % all.length];
                while (routine == Routine.HOG_RIDER_FIXED); // chosen by "Auto type", not in this list
                break;
            case 2:
                startDelaySec = Math.max(0, Math.min(MAX_DELAY_SEC, startDelaySec + dir * DELAY_STEP_SEC));
                break;
            case 3:
                AutoBlocks.PATHS_ONLY = !AutoBlocks.PATHS_ONLY;
                break;
            case 4:
                pauseSec = Math.max(0, Math.min(MAX_PAUSE_SEC, pauseSec + dir * PAUSE_STEP_SEC));
                break;
            case 5:
                AutoBlocks.SHOOTING = !AutoBlocks.SHOOTING;
                break;
            case 6:
                AutoBlocks.SHOOT_WHILE_DRIVING = !AutoBlocks.SHOOT_WHILE_DRIVING;
                break;
            case 7:
                AutoBlocks.CHECK_TIPS = !AutoBlocks.CHECK_TIPS;
                break;
            case 8:
                org.firstinspires.ftc.teamcode.auto.SimpleHogRider.TIP_CAMERA = !org.firstinspires.ftc.teamcode.auto.SimpleHogRider.TIP_CAMERA;
                break;
        }
    }

    /** The step listener there was before the match log's (null on the robot). */
    private java.util.function.Consumer<String> logBefore = null;

    @Override
    public void start() {
        AutoCommands.PAUSE_AT_END_SEC = AutoBlocks.PATHS_ONLY ? pauseSec : 0; // read when the routine is built, just below
        // PATHS ONLY and TEST MODE (shooting off): the plan's TIPs, not the camera's HIVE. Nothing is shot, so the real
        // HIVE never tips, and the camera would undo every planned TIP: the robot would then drive other legs than a match.
        // And in a match too unless AutoBlocks.CAMERA_SETS_RAISED (off): the plan's count decides, odometry only.
        robot.tracker.cameraSetsRaised = AutoBlocks.CAMERA_SETS_RAISED && AutoBlocks.SHOOTING && !AutoBlocks.PATHS_ONLY;
        // The robot is where it was placed: START. Set the pose again (init set it too): the Pinpoint counts every
        // move after INIT, so a robot slid into place after INIT would start off by that much. Clears any camera offset.
        follower.setPose(paths.pose(running().start())); // (FieldPoses.START, or PRELOAD_PARK's far-wall start)
        // PATHS ONLY checks the paths on odometry alone: the turret doesn't track then, so the camera would move the
        // pose only when it happened to glimpse the HIVE, by up to MAX_POSE_CORRECTION_IN from CELL positions that
        // are still estimates. TeleOp builds its own Robot, so this doesn't carry over. Whether the camera moves the
        // pose at all, in every OpMode, is TurretConstants.CORRECT_POSE.
        robot.correctPose = !AutoBlocks.PATHS_ONLY;
        clock.start();
        blocks = new AutoBlocks(follower, robot, paths, clock);
        // Every step into the Robot Controller's match log (FIRST/matchlogs on the Control Hub: REV Hardware Client >
        // Logs, or Android Studio's Device Explorer), with the time, where the robot thinks it is and what it thinks
        // it holds: a run on the field can then be read step by step, skips and volleys that didn't fire included.
        final AutoBlocks b = blocks;
        final java.util.function.Consumer<String> before = logBefore = AutoCommands.stepListener; // kept, passed on
        AutoCommands.stepListener = label -> {
            if (before != null) before.accept(label);
            try {
                Pose p = follower.pose();
                com.qualcomm.robotcore.util.RobotLog.ii("16169Auto", String.format(java.util.Locale.US,
                        "%5.2f s | %s | (%.1f, %.1f, %.0f deg) | POLLEN %s | HIVE %s | flywheel %.0f rpm",
                        30 - clock.secondsLeft(), label, p.x(), p.y(), Math.toDegrees(p.heading()),
                        b.countText(), b.hive().status(), robot.flywheel.rpm()) + batteryText());
            } catch (RuntimeException e) {
                // logging must never stop the auto
            }
        };
        com.qualcomm.robotcore.util.RobotLog.ii("16169Auto", "START " + running().label + (AutoBlocks.PATHS_ONLY ? " PATHS ONLY"
                : AutoBlocks.SHOOTING ? "" : " SHOOTING OFF") + " | start delay " + startDelaySec + " s");
        schedule(sequential(
                AutoCommands.step("start delay", Commands.waitMs(startDelaySec * 1000)),
                running().build(blocks)));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        robot.update();
        if (blocks != null) blocks.update();
        MatchState.saveFromAuto(follower.pose(), alliance(), robot.tracker);

        Pose pose = follower.pose();
        telemetry.addData("Routine", running().label + (AutoBlocks.PATHS_ONLY ? "   [PATHS ONLY]"
                : AutoBlocks.SHOOTING ? "" : "   [SHOOTING OFF: test mode]"));
        telemetry.addData("Step", AutoCommands.currentStep);
        if (!AutoCommands.pauseInfo.isEmpty()) telemetry.addData("PAUSED", AutoCommands.pauseInfo);
        telemetry.addData("Time left", "%.1f s", clock.secondsLeft());
        if (blocks != null) telemetry.addData("HIVE", blocks.hive().status());
        if (blocks != null) telemetry.addData("POLLEN on board", blocks.countText());
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower mode", follower.mode());
        String battery = batteryText();
        if (!battery.isEmpty()) telemetry.addData("Drive battery boost", battery.substring(3));
        robot.addTelemetry(telemetry);
    }

    /**
     * " | battery 12.41 V, drive x1.048" while the modular auto's drive boost is on (AutoBlocks.DRIVE_BATTERY_BOOST,
     * pedro/VoltageDrive), else "" (the non-modular auto's log and telemetry are as before).
     */
    private String batteryText() {
        if (!(follower.drivetrain instanceof org.firstinspires.ftc.teamcode.pedro.VoltageDrive)) return "";
        org.firstinspires.ftc.teamcode.pedro.VoltageDrive vd = (org.firstinspires.ftc.teamcode.pedro.VoltageDrive) follower.drivetrain;
        if (!vd.enabled()) return "";
        return String.format(java.util.Locale.US, " | battery %.2f V, drive x%.3f (up to %.1f V)", vd.batteryVolts(), vd.boost(),
                org.firstinspires.ftc.teamcode.pedro.VoltageDrive.NOMINAL_VOLTAGE);
    }

    @Override
    public void stop() { // quick and never throws: see Robot.stop (900 ms, or the app restarts and disconnects)
        AutoCommands.stepListener = logBefore;
        if (follower != null && robot != null) {
            try {
                MatchState.saveFromAuto(follower.pose(), alliance(), robot.tracker);
            } catch (RuntimeException e) {
                com.qualcomm.robotcore.util.RobotLog.ee("BioBuzzAuto", e, "save for TeleOp");
            }
            robot.stop();
        }
        try {
            Scheduler.reset();
        } catch (RuntimeException e) {
            com.qualcomm.robotcore.util.RobotLog.ee("BioBuzzAuto", e, "scheduler reset");
        }
    }
}
