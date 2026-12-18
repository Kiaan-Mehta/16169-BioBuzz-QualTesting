package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.CorrectedLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.intake.Dropdown;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.function.Supplier;

/**
 * All mechanisms (not the drivetrain, which is Pedro's Follower), shared by auto and TeleOp.
 *
 * Robot configuration (Control Hub + Expansion Hub; every motor is a goBILDA bare motor with encoder, every
 * servo an Axon Mini). The ports are a proposal; only the names matter to the code.
 * <pre>
 *   Control Hub   motor 0-3   lf, lr, rf, rr                                   (Pedro drivetrain)
 *                 servo 0-2   turretServoA, turretServoB, hood
 *                 analog 0-1  turretFeedback (servo A's 4th wire), hoodFeedback (hood servo's 4th wire)
 *                 I2C bus 1   pinpoint                                         (goBILDA Pinpoint)
 *   Expansion Hub motor 0-3   intakeFront, intakeTransfer, flywheel, flywheel2  (flywheel2 optional)
 *                 servo 0-1   dropdownLeft, dropdownRight
 *   USB                       TurretCam                                        (goBILDA global shutter)
 * </pre>
 */
public class Robot {
    public final HiveTracker tracker;
    public final Turret turret;
    public final Flywheel flywheel;
    public final Intake intake;
    public final Dropdown dropdown;
    private final Supplier<Pose> pose;
    private final Follower follower;
    /** Null if Constants.create() doesn't wrap its localizer: then the camera only corrects the aim. */
    private final CorrectedLocalizer localizer;
    /**
     * False: the turret camera's correction is not moved into the Pedro pose (it still corrects the aim). Auto's
     * PATHS ONLY turns it off at START, so the paths are checked on odometry alone (see BioBuzzAuto.start).
     */
    public boolean correctPose = true;

    public Robot(HardwareMap hardwareMap, Alliance alliance, Follower follower) {
        this.pose = follower::pose;
        this.follower = follower;
        this.localizer = follower.localizer instanceof CorrectedLocalizer
                ? (CorrectedLocalizer) follower.localizer : null;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        tracker = new HiveTracker(hardwareMap, alliance, 0);
        turret = new Turret(hardwareMap, pose, tracker);
        flywheel = new Flywheel(hardwareMap);
        intake = new Intake(hardwareMap);
        dropdown = new Dropdown(hardwareMap);
    }

    /** Ready to shoot: turret aimed, flywheel at speed and hood at its angle. */
    public boolean readyToShoot() {
        return turret.isOnTarget() && flywheel.isReady();
    }

    /** Once per loop, after follower.update() and Scheduler.execute(). */
    public void update() {
        turret.update();
        if (localizer != null && correctPose) {
            turret.correctPose(localizer);
        }
        flywheel.update();
        intake.update();
    }

    /**
     * Set the whole pose (x, y and heading) to a known spot: TeleOp's pose reset, with the robot parked on it. Call
     * after {@link #update}. Uses follower.setPose, one Pinpoint write (fine while parked; it also clears the
     * CorrectedLocalizer offset, now part of the new pose). Returns the drift it fixed: {dx, dy (in.), dHeading (deg)}.
     */
    public double[] resetPose(Pose spot) {
        Pose now = pose.get();
        follower.setPose(spot);
        turret.poseReset();
        return new double[]{spot.x() - now.x(), spot.y() - now.y(),
                Math.toDegrees(Angle.normalizeSigned(spot.heading() - now.heading()))};
    }

    public void addTelemetry(Telemetry telemetry) {
        if (localizer == null) {
            telemetry.addData("Pose correction", "off (Constants.create has no CorrectedLocalizer)");
        } else {
            double[] offset = localizer.offset();
            telemetry.addData("Pose correction applied", "(%.1f, %.1f) in%s", offset[0], offset[1],
                    correctPose ? "" : " (off: paths only)");
        }
        turret.addTelemetry(telemetry);
        flywheel.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        dropdown.addTelemetry(telemetry);
    }

    /**
     * At the end of an OpMode, STOP included. The SDK gives stop() 900 ms; past that it restarts the Robot Controller
     * app ("stuck in stop()"), which disconnects the Driver Station. Closing the turret camera's VisionPortal can take
     * that long, or fail, while it is busy (pressing STOP in the middle of auto disconnected the robot, 2026-12-14),
     * so the motors stop first and the camera closes on its own thread. Nothing here can throw out of stop().
     */
    public void stop() {
        try { flywheel.stop(); } catch (RuntimeException e) { RobotLog.ee("Robot", e, "flywheel stop"); }
        try { intake.stop(); } catch (RuntimeException e) { RobotLog.ee("Robot", e, "intake stop"); }
        tracker.closeInBackground();
    }
}
