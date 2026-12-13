package org.firstinspires.ftc.teamcode.subsystems.intake;

import static org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCountConstants.*;

/**
 * How many POLLEN are in the robot, from the roller bed's (motor A) current. While intaking, the transfer (B) is
 * stopped and holds the balls, and the roller bed keeps pushing every ball it holds against it: each ball adds
 * drag, so motor A draws more current the more balls there are. Calibrate {@link IntakeCountConstants#AMPS_WITH_BALLS}
 * with the Intake Current Test OpMode; until then {@link #calibrated()} is false and auto falls back to the camera.
 *
 * Self-zero: the empty current drifts during a match (battery, warm rollers, dirt), so whenever the robot is known
 * empty (after {@link #shot()}) and the intake runs, the first steady TARE_SEC of current re-measures "empty" and
 * shifts every level by the same amount (only if it moved less than TARE_MAX_STEPS of one ball's step, so a ball
 * coming in during the window can't fool it). Auto starts the intake right after each volley to get that window.
 *
 * Self-scale: one ball's step also drifts (floor drag, worn rollers, a calibration done on another battery). Auto
 * runs the intake for a moment with the preload in ({@link #measureFull}); the next self-zero then gives the step
 * between empty and that known load, and every level is scaled to it (only within SCALE_MIN..SCALE_MAX).
 *
 * Only a steady reading counts: the intake has run for COUNT_SETTLE_SEC (no start-up spike), the reading is
 * filtered over COUNT_FILTER_SEC, and a new count has to hold for COUNT_HOLD_SEC. Between readings (intake off,
 * feeding) the count stays where it was, because balls only leave the robot in a volley: call {@link #shot()}
 * when one ends, and {@link #set} for what you know without measuring (the preload).
 *
 * Pure logic, no hardware: feed it {@link #update} every loop with the intake mode and motor A's current.
 */
public class IntakeBallCounter {
    private double filtered = Double.NaN;
    private long intakingSinceNanos = -1, lastNanos = -1, candidateSinceNanos = -1, confirmedAtNanos = -1;
    private int count = -1, candidate = -1;
    private boolean measured = false;
    /** Amps the empty level has moved from calibration (self-zero). */
    private double offset = 0;
    private boolean tareArmed = false;
    private long tareStartNanos = -1;
    private double tareSum = 0, tareMin = Double.NaN, tareMax = Double.NaN;
    private int tareSamples = 0;
    /**
     * Self-scale: measuring a known load now; the load is known (count frozen until the next set / shot); how many,
     * when it started, the sum and samples so far.
     */
    private boolean fullArmed = false, loadKnown = false;
    private int fullBalls = 0;
    private long fullStartNanos = -1;
    private double fullSum = 0, fullAmps = Double.NaN;
    private int fullSamples = 0;
    /** One ball's step now, as a share of the calibrated step (self-scale). */
    private double scale = 1;
    /** The reading has been impossibly low while intaking since (-1 = it isn't); and it was long enough: broken. */
    private long lowSinceNanos = -1;
    private boolean faulty = false;

    /** True once AMPS_WITH_BALLS holds a rising set of measured currents. */
    public static boolean calibrated() {
        double[] a = AMPS_WITH_BALLS;
        if (a == null || a.length < 2 || a[0] <= 0) return false;
        for (int i = 1; i < a.length; i++) if (a[i] <= a[i - 1]) return false;
        return true;
    }

    /** Current (amps) to POLLEN count: whichever calibrated level it is closest to (half way between levels). */
    public static int countFor(double amps) {
        double[] a = AMPS_WITH_BALLS;
        int n = 0;
        for (int i = 1; i < a.length; i++) if (amps >= (a[i - 1] + a[i]) / 2) n = i;
        return n;
    }

    /**
     * Every loop. {@code intaking} = the intake is in INTAKE (and not reversing to clear a jam);
     * {@code amps} = motor A's current, or NaN if it wasn't read this loop.
     */
    public void update(boolean intaking, double amps, long nowNanos) {
        if (!intaking) {
            if (fullArmed && intakingSinceNanos >= 0) endFull(); // the intake stopped: the known-load window is over
            intakingSinceNanos = -1;
            tareStartNanos = -1;
            filtered = Double.NaN;
            candidateSinceNanos = -1;
            lastNanos = nowNanos;
            return;
        }
        if (intakingSinceNanos < 0) intakingSinceNanos = nowNanos;
        double dt = lastNanos < 0 ? 0 : (nowNanos - lastNanos) / 1e9;
        lastNanos = nowNanos;
        if (Double.isNaN(amps) || !calibrated() || faulty) return;
        if ((nowNanos - intakingSinceNanos) / 1e9 < COUNT_SETTLE_SEC) return;
        double k = COUNT_FILTER_SEC <= 0 ? 1 : Math.min(1, dt / COUNT_FILTER_SEC);
        filtered = Double.isNaN(filtered) ? amps : filtered + (amps - filtered) * k;
        // A roller bed that is running can't draw (almost) nothing: the reading is broken, not "empty".
        if (filtered < FAULT_BELOW_SHARE * AMPS_WITH_BALLS[0]) {
            if (lowSinceNanos < 0) lowSinceNanos = nowNanos;
            if ((nowNanos - lowSinceNanos) / 1e9 >= FAULT_SEC) {
                faulty = true;
                count = -1;
                measured = false;
                fullArmed = false; // a known-load measurement (the preload) is over too: its caller stops the intake
                loadKnown = false;
                return;
            }
        } else {
            lowSinceNanos = -1;
        }
        if (fullArmed) {
            if (fullStartNanos < 0) fullStartNanos = nowNanos;
            fullSum += amps;
            fullSamples++;
            if ((nowNanos - fullStartNanos) / 1e9 >= SCALE_SAMPLE_SEC) endFull();
        }
        if (loadKnown) return; // the count is known (that's the point): don't read one off a scale that may be wrong
        if (tareArmed) tare(amps, nowNanos);
        int n = countNow();
        if (n != candidate) {
            candidate = n;
            candidateSinceNanos = nowNanos;
        }
        if ((nowNanos - candidateSinceNanos) / 1e9 >= COUNT_HOLD_SEC) {
            count = candidate;
            measured = true;
            confirmedAtNanos = nowNanos;
        }
    }

    private void tare(double amps, long nowNanos) {
        if (tareStartNanos < 0) {
            tareStartNanos = nowNanos;
            tareSum = 0;
            tareSamples = 0;
            tareMin = tareMax = filtered;
        }
        tareSum += amps;
        tareSamples++;
        tareMin = Math.min(tareMin, filtered);
        tareMax = Math.max(tareMax, filtered);
        if ((nowNanos - tareStartNanos) / 1e9 < TARE_SEC) return;
        tareArmed = false; // one try per empty run
        double step = (AMPS_WITH_BALLS[1] - AMPS_WITH_BALLS[0]) * scale;
        double empty = tareSum / tareSamples;
        double shift = empty - AMPS_WITH_BALLS[0];
        if (tareMax - tareMin < TARE_STEADY_STEPS * step && Math.abs(shift) < TARE_MAX_STEPS * step) {
            offset = shift;
            if (!Double.isNaN(fullAmps)) {
                double s = (fullAmps - empty) / (AMPS_WITH_BALLS[fullBalls] - AMPS_WITH_BALLS[0]);
                if (s >= SCALE_MIN && s <= SCALE_MAX) scale = s;
            }
        }
        // The known-load reading only pairs with the first empty reading after it: a later one may have drifted.
        fullAmps = Double.NaN;
    }

    /** The count the filtered current says, on today's empty level and step. */
    private int countNow() {
        double a0 = AMPS_WITH_BALLS[0];
        return countFor(a0 + (filtered - offset - a0) / scale);
    }

    /**
     * Self-scale: the robot holds {@code balls} (the preload) and the intake is about to run; average the current
     * once it settles. The count stays as set until the next {@link #set} / {@link #shot()}. Ends after SCALE_SAMPLE_SEC, when the intake stops, at the
     * next {@link #set} / {@link #shot()}, or {@link #endFull()}.
     */
    public void measureFull(int balls) {
        if (balls <= 0 || balls >= AMPS_WITH_BALLS.length) return;
        fullArmed = true;
        loadKnown = true;
        fullBalls = balls;
        fullStartNanos = -1;
        fullSum = 0;
        fullSamples = 0;
        fullAmps = Double.NaN;
    }

    /** True while {@link #measureFull} is still averaging (the intake runs with a full load on purpose). */
    public boolean measuringFull() {
        return fullArmed;
    }

    /** Stop measuring the known load; keeps the average if it ran at least SCALE_MIN_SEC. */
    public void endFull() {
        if (!fullArmed) return;
        fullArmed = false;
        if (fullStartNanos >= 0 && fullSamples > 0 && (lastNanos - fullStartNanos) / 1e9 >= SCALE_MIN_SEC)
            fullAmps = fullSum / fullSamples;
    }

    /**
     * True once the current has read below FAULT_BELOW_SHARE of the calibrated empty level for FAULT_SEC while the
     * intake ran (a running roller bed always draws some current): the sensor, port or motor config is wrong. Stays
     * true; the count is unknown (-1) from then on, so callers fall back to what they know without it.
     */
    public boolean faulty() {
        return faulty;
    }

    /** One ball's step now, as a share of the calibrated one (1 until a self-scale is believed). */
    public double scale() {
        return scale;
    }

    /**
     * True if the count is 0 but the intake current is already a little above empty (ARRIVING_STEPS): a ball is on
     * its way in and the reading hasn't caught up yet.
     */
    public boolean ballArriving() {
        if (count != 0 || Double.isNaN(filtered) || !calibrated()) return false;
        double a0 = AMPS_WITH_BALLS[0];
        return (filtered - offset - a0) / scale > ARRIVING_STEPS * (AMPS_WITH_BALLS[1] - a0);
    }

    /** Amps the empty level has moved from calibration (0 until the first self-zero). */
    public double offsetAmps() {
        return offset;
    }

    /** POLLEN in the robot, or -1 if unknown (never set, never measured). */
    public int count() {
        return faulty ? -1 : count;
    }

    /**
     * The count the current says right now, before it has held for COUNT_HOLD_SEC (the confirmed count while not
     * intaking). Good for "is it full yet?", where waiting for the hold only costs time; use {@link #count()} for
     * anything that acts on a shortfall.
     */
    public int reading() {
        if (faulty) return -1;
        return Double.isNaN(filtered) || !calibrated() || loadKnown ? count : Math.max(count, countNow());
    }

    /** True if the count comes from a current reading since the last {@link #set} / {@link #shot()}. */
    public boolean measured() {
        return measured && !faulty;
    }

    /**
     * Last time the count was confirmed by a steady reading (-1 never). A ball that went in less than about
     * COUNT_FILTER_SEC + COUNT_HOLD_SEC before this (or after it) may not be in the count yet: the intake stopped
     * before the reading caught up.
     */
    public long confirmedAtNanos() {
        return confirmedAtNanos;
    }

    /** Filtered motor A current while intaking (NaN otherwise), for telemetry and calibration. */
    public double filteredAmps() {
        return filtered;
    }

    /** A count known without measuring: the preload at the start of auto, say. */
    public void set(int balls) {
        endFull();
        loadKnown = false;
        count = balls;
        candidate = balls;
        measured = false;
        confirmedAtNanos = -1;
        tareArmed = balls == 0;
        tareStartNanos = -1;
    }

    /** A volley just ended: the robot is empty. */
    public void shot() {
        set(0);
    }
}
