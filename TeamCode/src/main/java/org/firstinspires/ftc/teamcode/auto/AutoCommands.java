package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.function.Supplier;

/** Ivy commands that only auto needs. */
public final class AutoCommands {
    private AutoCommands() {}

    /** Label of the step running now, for telemetry. */
    public static volatile String currentStep = "";
    /**
     * Hears every step label as it is set, even several in one loop (tools/autosim counts volleys, retries and
     * skipped volleys with it). Null on the robot.
     */
    public static volatile java.util.function.Consumer<String> stepListener = null;

    /** Sets {@link #currentStep} and tells {@link #stepListener}. */
    public static void setStep(String label) {
        currentStep = label;
        java.util.function.Consumer<String> l = stepListener;
        if (l != null) l.accept(label);
    }

    // Stall guard: pinned (partner, wall, POLLEN) = neither moved STALL_MOVE_IN nor turned STALL_TURN_DEG for
    // STALL_MS while still more than STALL_FAR_IN from the end. The leg then gives up so the auto carries on.
    public static double STALL_MS = 700;
    public static double STALL_MOVE_IN = 0.75;
    public static double STALL_TURN_DEG = 5.0;
    public static double STALL_FAR_IN = 3.0;
    // settle = true: path done AND (within SETTLE_IN of the end, or SETTLE_TIMEOUT_MS after the path ended).
    public static double SETTLE_IN = 1.0;
    public static double SETTLE_TIMEOUT_MS = 600;

    /**
     * PATHS ONLY (init menu "Pause at each point"): seconds to stop and hold at the end of every path, so the robot's
     * real position can be checked against the point the code drove it to. 0 = don't stop. Set before the routine is
     * built (BioBuzzAuto.start).
     */
    public static double PAUSE_AT_END_SEC = 0;
    /** While paused at a point, the point and where Pedro thinks the robot is, for telemetry ("" otherwise). */
    public static volatile String pauseInfo = "";

    /**
     * A path is done at its parametric end while the robot is still rolling in (a leg hands over at speed), so a
     * pause first waits until the robot is within PAUSE_ARRIVE_IN and PAUSE_ARRIVE_DEG of the point and slower than
     * PAUSE_STILL_SPEED (in/s), or PAUSE_ARRIVE_MAX_MS has gone by, and only then counts PAUSE_AT_END_SEC. Without
     * this a 0.5 s pause ended 3-7 in. short of the point (sim), the PAUSED line showed that as an error in the path,
     * and the next path started from there.
     */
    public static double PAUSE_ARRIVE_IN = 1.0, PAUSE_ARRIVE_DEG = 3, PAUSE_STILL_SPEED = 2, PAUSE_ARRIVE_MAX_MS = 2500;

    /**
     * Hold {@code target} (the end of the path just driven): until the robot gets there (see PAUSE_ARRIVE_IN), then
     * for PAUSE_AT_END_SEC, showing the point and Pedro's pose in {@link #pauseInfo}. If the stall guard gave up on
     * the path ({@code stalled}: something, a FLOWER say, stopped the robot more than STALL_FAR_IN short), it holds where the robot is
     * instead, so it doesn't drive into what stopped it for the whole pause; the PAUSED line still shows the point.
     * The same stall guard runs during the pause: stuck more than STALL_FAR_IN from what it holds for STALL_MS (held
     * back by hand, say), it holds where it is from then on, and the pause counts from then.
     */
    private static Command pauseAtEnd(Follower follower, Supplier<Pose> target, java.util.function.BooleanSupplier stalled, String step) {
        final long[] from = {0, 0}; // pause started, robot got to the point (0 = not yet)
        final Pose[] t = {null, null, null}; // the path's end, what is held, where the robot last moved
        final long[] moved = {0};
        return new CommandBuilder()
                .setStart(() -> {
                    from[0] = moved[0] = System.nanoTime();
                    from[1] = 0;
                    t[0] = target.get();
                    t[1] = t[0] == null ? null : stalled.getAsBoolean() ? follower.pose() : t[0];
                    t[2] = follower.pose();
                    if (t[1] != null) follower.hold(t[1]);
                })
                .setExecute(() -> {
                    if (t[0] == null) return;
                    Pose p = follower.pose();
                    long now = System.nanoTime();
                    double turned = Math.toDegrees(Math.abs(Math.atan2(Math.sin(p.heading() - t[2].heading()), Math.cos(p.heading() - t[2].heading()))));
                    if (p.distance(t[1]) <= STALL_FAR_IN || p.distance(t[2]) > STALL_MOVE_IN || turned > STALL_TURN_DEG) {
                        t[2] = p;
                        moved[0] = now;
                    } else if ((now - moved[0]) / 1e6 > STALL_MS) { // stuck short of it: stop pushing
                        t[1] = t[2] = p;
                        moved[0] = now;
                        follower.hold(p);
                        if (from[1] == 0) from[1] = now;
                    }
                    double dh = Math.toDegrees(Math.atan2(Math.sin(p.heading() - t[0].heading()), Math.cos(p.heading() - t[0].heading())));
                    double dhHeld = Math.toDegrees(Math.atan2(Math.sin(p.heading() - t[1].heading()), Math.cos(p.heading() - t[1].heading())));
                    if (from[1] == 0 && ((p.distance(t[1]) <= PAUSE_ARRIVE_IN && Math.abs(dhHeld) <= PAUSE_ARRIVE_DEG
                            && follower.velocity().toVector2D().magnitude() < PAUSE_STILL_SPEED)
                            || (now - from[0]) / 1e6 >= PAUSE_ARRIVE_MAX_MS)) from[1] = now;
                    String left = from[1] == 0 ? "getting there"
                            : String.format(java.util.Locale.US, "%.1f s left", Math.max(0, PAUSE_AT_END_SEC - (now - from[1]) / 1e9));
                    pauseInfo = String.format(java.util.Locale.US,
                            "%s after %s | point (%.1f, %.1f, %.0f deg) | Pedro (%.1f, %.1f, %.0f deg), %.1f in., %.0f deg off",
                            left, t[1] == t[0] ? step : step + " (STALLED: holding where it stopped)", t[0].x(), t[0].y(), Math.toDegrees(t[0].heading()),
                            p.x(), p.y(), Math.toDegrees(p.heading()), p.distance(t[0]), dh);
                })
                .setDone(() -> t[0] == null || (from[1] != 0 && (System.nanoTime() - from[1]) / 1e9 >= PAUSE_AT_END_SEC))
                .setEnd(end -> pauseInfo = "");
    }

    /** End pose of a path, with the heading it ends on (null for no path). */
    private static Pose endOf(Path path) {
        return path == null ? null : path.curve.get(1.0).toPose(path.heading(1.0));
    }

    /** {@code drive}, then the PATHS ONLY pause at the end of {@code path} when one is set ({@code stalled}: see pauseAtEnd). */
    private static Command withPause(Command drive, Follower follower, Supplier<Path> path, java.util.function.BooleanSupplier stalled) {
        if (PAUSE_AT_END_SEC <= 0) return drive;
        final String[] step = {""};
        return sequential(Commands.instant(() -> step[0] = currentStep), drive,
                Commands.lazy(() -> pauseAtEnd(follower, () -> endOf(path.get()), stalled, step[0])));
    }

    /**
     * Like {@code PedroCommands.follow}, plus:
     *  - the path can be built when the step starts (e.g. from wherever the robot is now; null = already there),
     *  - the stall guard above,
     *  - settle = true waits until Pedro says the robot is still at the end (for a stationary shot); otherwise the
     *    step ends at the path's end, like Ivy's follow, and the next step starts while Pedro holds the pose.
     */
    public static Command follow(Follower follower, Supplier<Path> pathSupplier, boolean settle) {
        final State s = new State();
        return withPause(new CommandBuilder()
                .setStart(() -> {
                    s.path = pathSupplier.get();
                    s.stalled = false;
                    s.gaveUp = false;
                    s.endedNanos = 0;
                    if (s.path == null) return;
                    Heading.legStartHeading = follower.pose().heading();
                    follower.follow(s.path);
                    s.lastPose = follower.pose();
                    s.lastMoveNanos = System.nanoTime();
                })
                .setExecute(() -> {
                    if (s.path == null || s.stalled || !follower.following()) return;
                    Pose now = follower.pose();
                    double turned = Math.toDegrees(Math.abs(Math.atan2(
                            Math.sin(now.heading() - s.lastPose.heading()),
                            Math.cos(now.heading() - s.lastPose.heading()))));
                    if (now.distance(s.lastPose) > STALL_MOVE_IN || turned > STALL_TURN_DEG) {
                        s.lastPose = now;
                        s.lastMoveNanos = System.nanoTime();
                    } else if ((System.nanoTime() - s.lastMoveNanos) / 1e6 > STALL_MS) {
                        s.stalled = true; // pinned: give up on the leg (or, within STALL_FAR_IN of its end, call it done)
                        s.gaveUp = follower.distanceToEndpoint() > STALL_FAR_IN;
                        if (s.gaveUp) setStep(currentStep + " (STALLED)");
                    }
                })
                .setDone(() -> {
                    if (s.path == null || s.stalled) return true;
                    if (!settle) return follower.atParametricEnd();
                    if (follower.following()) return false;
                    if (s.endedNanos == 0) s.endedNanos = System.nanoTime();
                    return follower.pose().distance(s.path.endPose()) <= SETTLE_IN
                            || (System.nanoTime() - s.endedNanos) / 1e6 >= SETTLE_TIMEOUT_MS;
                })
                .setEnd(end -> {
                    if (s.path != null && (s.stalled || end != EndCondition.NATURALLY)) {
                        follower.hold(follower.pose());
                    }
                }), follower, () -> s.path, () -> s.gaveUp);
    }

    /**
     * Drive a travel leg, re-planning if the robot gets pushed more than {@code offLimit} in. off it (another robot,
     * a POLLEN under a wheel): {@code replan} gives a new path from where it is now, and {@code current} hears about
     * every path used, so the volley logic always measures against the one being driven. At most MAX_REPLANS times.
     * Pinned (the stall guard) it gives up on the leg at once, as {@link #follow} does.
     */
    public static Command followLeg(Follower follower, Supplier<Path> first, Supplier<Path> replan,
                                    java.util.function.Consumer<Path> current, double offLimit) {
        return followLeg(follower, first, replan, current, offLimit, Double.POSITIVE_INFINITY, sec -> false);
    }

    /**
     * Pinned short of the end of a travel leg: hold still (not pushing into whatever pins it) for PIN_RETRY_MS, then
     * try the leg again from where the robot is. Without this a pinned leg was given up: the next step started from
     * where the robot stood, a pickup lined up from 40-70 in. away and drove in diagonally beside the FLOWER (sim), and
     * a pinned leg to PARK ended the auto unparked with 20 s left.
     */
    public static double PIN_RETRY_MS = 400;
    /** Only a robot pinned short of a leg's end tries it again: its closest point on the leg before this (0-1). */
    public static double PIN_RETRY_BEFORE_T = 0.97;

    /**
     * True if {@code p} is just beyond the end of {@code path} (within PAST_END_IN of it), the way the path runs into
     * its end: it rolled past it.
     */
    private static boolean pastEnd(Path path, Pose p) {
        com.pedropathing.math.Vector2D end = path.curve.get(1.0), before = path.curve.get(0.98);
        if (Math.hypot(p.x() - end.x(), p.y() - end.y()) > PAST_END_IN) return false;
        return (end.x() - before.x()) * (p.x() - end.x()) + (end.y() - before.y()) * (p.y() - end.y()) > 0;
    }

    public static double PAST_END_IN = 12;

    /**
     * Same, and pinned more than {@code retryFarIn} (at least STALL_FAR_IN) short of the end (the stall guard) it
     * holds and tries the leg again (PIN_RETRY_MS later, {@code replan} from where it is) for as long as
     * {@code keepTrying} says, given the seconds since it was first pinned on this leg; then, or pinned closer to the
     * end than that, it gives up on the leg like {@link #follow}.
     */
    public static Command followLeg(Follower follower, Supplier<Path> first, Supplier<Path> replan,
                                    java.util.function.Consumer<Path> current, double offLimit, double retryFarIn,
                                    java.util.function.DoublePredicate keepTrying) {
        final State s = new State();
        final int[] replans = {0};
        final long[] pinned = {0, 0}; // first pinned on this leg, holding until (0 = driving)
        final String[] label = {""};
        return withPause(new CommandBuilder()
                .setStart(() -> {
                    s.path = first.get();
                    s.stalled = false;
                    s.gaveUp = false;
                    replans[0] = 0;
                    pinned[0] = pinned[1] = 0;
                    label[0] = currentStep;
                    if (s.path == null) return;
                    Heading.legStartHeading = follower.pose().heading();
                    follower.follow(s.path);
                    s.lastPose = follower.pose();
                    s.lastMoveNanos = System.nanoTime();
                })
                .setExecute(() -> {
                    if (s.path == null || s.stalled) return;
                    if (pinned[1] != 0) { // holding after a pin: try the leg again from here
                        if (System.nanoTime() < pinned[1]) return;
                        pinned[1] = 0;
                        s.path = replan.get();
                        current.accept(s.path);
                        follower.follow(s.path);
                        s.lastPose = follower.pose();
                        s.lastMoveNanos = System.nanoTime();
                        setStep(label[0] + " (pinned: trying again)");
                        return;
                    }
                    if (!follower.following()) return;
                    Pose now = follower.pose();
                    if (replans[0] < MAX_REPLANS && ++s.checks % 5 == 0 // every 5th loop is plenty
                            && s.path.curve.get(AutoPaths.closestT(s.path, now.toVector2D())).distance(now.toVector2D()) > offLimit) {
                        replans[0]++;
                        s.path = replan.get();
                        current.accept(s.path);
                        follower.follow(s.path);
                        s.lastPose = now;
                        s.lastMoveNanos = System.nanoTime();
                        setStep(currentStep + " (re-planned)");
                        return;
                    }
                    double turned = Math.toDegrees(Math.abs(Math.atan2(
                            Math.sin(now.heading() - s.lastPose.heading()),
                            Math.cos(now.heading() - s.lastPose.heading()))));
                    if (now.distance(s.lastPose) > STALL_MOVE_IN || turned > STALL_TURN_DEG) {
                        s.lastPose = now;
                        s.lastMoveNanos = System.nanoTime();
                    } else if ((System.nanoTime() - s.lastMoveNanos) / 1e6 > STALL_MS) {
                        long t = System.nanoTime();
                        boolean far = follower.distanceToEndpoint() > STALL_FAR_IN;
                        // (short of the end, not past it: a robot that rolled past the end and was pinned there
                        // looped back round to it in the sim, a corner over the middle)
                        boolean shortOfEnd = far && follower.distanceToEndpoint() > retryFarIn
                                && AutoPaths.closestT(s.path, now.toVector2D()) < PIN_RETRY_BEFORE_T && !pastEnd(s.path, now);
                        if (shortOfEnd && pinned[0] == 0) pinned[0] = t;
                        if (shortOfEnd && keepTrying.test((t - pinned[0]) / 1e9)) { // pinned: wait, then try again
                            pinned[1] = t + (long) (PIN_RETRY_MS * 1e6);
                            follower.hold(now);
                            setStep(label[0] + " (pinned: waiting)");
                            return;
                        }
                        s.stalled = true; // pinned: give up on the leg (or, within STALL_FAR_IN of its end, call it done)
                        s.gaveUp = far;
                        if (s.gaveUp) setStep(label[0] + " (STALLED)");
                    }
                })
                .setDone(() -> s.path == null || s.stalled || (pinned[1] == 0 && follower.atParametricEnd()))
                .setEnd(end -> {
                    if (s.path == null) return;
                    if (s.stalled || end != EndCondition.NATURALLY) follower.hold(follower.pose());
                    // Pedro holds the end pose it worked out when the leg STARTED (PathTracker caches it), and a
                    // Heading.aim leg starts with Aim.aiming on: that cached heading points at the CELL, not where
                    // the next pickup starts (333 deg instead of 90 at the far FLOWER), so the robot swung toward it
                    // until the next step took over. Hold the end with the heading the leg gives now.
                    else follower.hold(s.path.curve.get(1.0).toPose(s.path.heading(1.0)));
                }), follower, () -> s.path, () -> s.gaveUp);
    }

    /** Most re-plans in one leg (a robot pinned against us shouldn't make it re-plan forever). */
    public static int MAX_REPLANS = 3;

    // ------------------------------------------------------------ command groups that don't waste loops
    // Ivy 1.1.1's groups only notice that a child finished on the NEXT loop: Groups.sequential starts a child, then
    // looks at it again a loop later, and parallel / race mark a finished child a loop after it finished. So every
    // label, instant step and finished drive in a chain costs a whole loop, and each level of nesting adds one: about
    // 8 loops (0.15 s at 20 ms a loop) between a travel leg ending and the next pickup lining up, 2.5 s over
    // HogRider in the simulator. These run the same commands in the same order, but move on in the same loop.
    // Use them everywhere in auto (AutoBlocks imports them in place of Groups.*).

    /** Most children one loop may finish and move past (a guard against a chain of instant steps). */
    public static int MAX_CHAIN = 64;

    private static java.util.Set<Object> requirementsOf(Command... commands) {
        java.util.Set<Object> all = new java.util.HashSet<>();
        for (Command c : commands) all.addAll(c.requirements());
        return all;
    }

    private static int priorityOf(Command... commands) {
        int p = 0;
        for (Command c : commands) p = Math.max(p, c.priority());
        return p;
    }

    /** Like Groups.sequential (one after another), but the next child starts in the loop the last one finished. */
    public static CommandBuilder sequential(Command... children) {
        final int[] at = {0};
        final Runnable moveOn = () -> {
            for (int n = 0; at[0] < children.length && n < MAX_CHAIN; n++) {
                if (!children[at[0]].done()) return;
                children[at[0]].end(EndCondition.NATURALLY);
                if (++at[0] < children.length) children[at[0]].start();
            }
        };
        return new CommandBuilder()
                .requiring(requirementsOf(children))
                .setPriority(priorityOf(children))
                .setStart(() -> {
                    at[0] = 0;
                    if (children.length > 0) children[0].start();
                    moveOn.run();
                })
                .setExecute(() -> {
                    if (at[0] >= children.length) return;
                    children[at[0]].execute();
                    moveOn.run();
                })
                .setDone(() -> at[0] >= children.length)
                .setEnd(end -> {
                    if (end == EndCondition.SUSPENDED) {
                        if (at[0] < children.length) children[at[0]].end(end);
                        return;
                    }
                    for (int k = at[0]; k < children.length; k++) children[k].end(end);
                    at[0] = children.length;
                });
    }

    /** Like Groups.parallel (all at once, done when all are), but a finished child is noticed in the same loop. */
    public static CommandBuilder parallel(Command... children) {
        final boolean[] finished = new boolean[children.length];
        final Runnable mark = () -> {
            for (int k = 0; k < children.length; k++) {
                if (!finished[k] && children[k].done()) {
                    children[k].end(EndCondition.NATURALLY);
                    finished[k] = true;
                }
            }
        };
        return new CommandBuilder()
                .requiring(requirementsOf(children))
                .setPriority(priorityOf(children))
                .setStart(() -> {
                    java.util.Arrays.fill(finished, false);
                    for (Command c : children) c.start();
                    mark.run();
                })
                .setExecute(() -> {
                    for (int k = 0; k < children.length; k++) if (!finished[k]) children[k].execute();
                    mark.run();
                })
                .setDone(() -> {
                    for (boolean f : finished) if (!f) return false;
                    return true;
                })
                .setEnd(end -> {
                    for (int k = 0; k < children.length; k++) if (!finished[k]) children[k].end(end);
                });
    }

    /** Like Groups.race (done when the first child is, the rest interrupted), in the loop it finishes. */
    public static CommandBuilder race(Command... children) {
        final boolean[] over = {false};
        final Runnable check = () -> {
            int winner = -1;
            for (int k = 0; k < children.length && winner < 0; k++) if (children[k].done()) winner = k;
            if (winner < 0) return;
            over[0] = true;
            for (int k = 0; k < children.length; k++)
                children[k].end(k == winner ? EndCondition.NATURALLY : EndCondition.INTERRUPTED);
        };
        return new CommandBuilder()
                .requiring(requirementsOf(children))
                .setPriority(priorityOf(children))
                .setStart(() -> {
                    over[0] = false;
                    for (Command c : children) c.start();
                    check.run();
                })
                .setExecute(() -> {
                    if (over[0]) return;
                    for (Command c : children) c.execute();
                    check.run();
                })
                .setDone(() -> over[0] || children.length == 0)
                .setEnd(end -> {
                    if (!over[0]) for (Command c : children) c.end(end);
                });
    }

    /** Shows {@code label} on telemetry while {@code command} runs. */
    public static Command step(String label, Command command) {
        return sequential(Commands.instant(() -> setStep(label)), command);
    }

    private static final class State {
        Path path;
        Pose lastPose;
        long lastMoveNanos, endedNanos;
        boolean stalled, gaveUp; // gaveUp: stalled more than STALL_FAR_IN from the end (STALLED)
        int checks;
    }
}
