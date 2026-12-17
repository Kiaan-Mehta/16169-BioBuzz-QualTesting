package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretCommands;

/** Pedro Ivy commands for the flywheel. {@link Flywheel#update()} still runs every loop. */
public final class FlywheelCommands {
    private FlywheelCommands() {}

    /** Keep the flywheel speed matched to the turret's current distance to the raised CELL until cancelled. */
    public static Command spinForTarget(Flywheel flywheel, Turret turret) {
        return Commands.infinite(() -> flywheel.setTargetForDistance(turret.targetDistance()))
                .requiring(flywheel);
    }

    public static Command spinAt(Flywheel flywheel, double rpm) {
        return Commands.instant(() -> flywheel.setTargetRpm(rpm)).requiring(flywheel);
    }

    public static Command stop(Flywheel flywheel) {
        return Commands.instant(flywheel::stop).requiring(flywheel);
    }

    public static Command waitUntilReady(Flywheel flywheel) {
        return Commands.waitUntil(flywheel::isReady);
    }

    /**
     * Start the shot boost ({@link Flywheel#startShotBoost}) and run {@code feed}. Use it for every feed that
     * shoots, so tuning and matches see the same burst. It doesn't claim the flywheel, so a running
     * {@link #spinForTarget} keeps going.
     */
    public static Command boostedFeed(Flywheel flywheel, Command feed) {
        return Groups.sequential(Commands.instant(flywheel::startShotBoost), feed);
    }

    /**
     * Aim and spin up together, wait until both the turret and the flywheel are ready, then run {@code feed}
     * (e.g. {@code IntakeCommands.feedAll}). The flywheel keeps tracking distance while feeding, and is left at that
     * speed afterwards: it never idles between shots (TeleOp and auto hold the shot speed the whole time).
     * From start to end (or until it is dropped) the flywheel gets no reverse power ({@link #noReverse}).
     */
    public static Command shoot(Flywheel flywheel, Turret turret, Command feed) {
        return Groups.deadline(
                Groups.sequential(
                        TurretCommands.track(turret),
                        Commands.waitUntil(() -> turret.isOnTarget() && flywheel.isReady()),
                        boostedFeed(flywheel, feed)),
                spinForTarget(flywheel, turret),
                noReverse(flywheel));
    }

    /**
     * As {@link #shoot}, but the turret stays where it is pointed instead of being switched to tracking: for TeleOp
     * with the turret locked at a fixed angle (driver 2's turret forward). Waits until the turret has reached that
     * angle ({@link Turret#isSettled}) and the flywheel and hood are ready.
     */
    public static Command shootAsAimed(Flywheel flywheel, Turret turret, Command feed) {
        return Groups.deadline(
                Groups.sequential(
                        Commands.waitUntil(() -> turret.isSettled() && flywheel.isReady()),
                        boostedFeed(flywheel, feed)),
                spinForTarget(flywheel, turret),
                noReverse(flywheel));
    }

    /**
     * Keep the flywheel's power at or above 0 (no MIN_POWER braking) while this runs; back to normal when it ends,
     * however it ends. Never finishes by itself. Claims nothing, so it can run beside {@link #spinForTarget}.
     */
    public static Command noReverse(Flywheel flywheel) {
        return new CommandBuilder()
                .setStart(() -> flywheel.setNoReverse(true))
                .setDone(() -> false)
                .setEnd(endCondition -> flywheel.setNoReverse(false));
    }
}
