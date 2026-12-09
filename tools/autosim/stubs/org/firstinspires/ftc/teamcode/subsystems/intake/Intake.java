package org.firstinspires.ftc.teamcode.subsystems.intake;
/**
 * Sim intake. {@code balls} is how many POLLEN are really in the robot (FastSim adds them during pickups); FEED
 * empties it at FEED_BALLS_PER_SEC. Motor A's current: AMPS_EMPTY + AMPS_PER_BALL per ball, plus noise, plus a
 * start-up spike, the way the real roller bed behaves against the stopped transfer.
 * -Dfault=zerocurrent: the current always reads 0 A (sensor or config fault).
 */
public class Intake { public enum Mode { STOP, INTAKE, FEED, EJECT } public Mode mode = Mode.STOP; public int feeds = 0;
 public int balls = 0; public double fedSec = 0;
 /** What-ifs: the real current per ball differs from calibration by this factor / offset (floor drag, worn rollers). */
 public static double ACTUAL_PER_BALL_SCALE = 1, ACTUAL_OFFSET = 0;
 public static double AMPS_EMPTY = 1.2, AMPS_PER_BALL = 0.6, NOISE_AMPS = 0.12, SPIKE_AMPS = 3.0, SPIKE_SEC = 0.15, FEED_BALLS_PER_SEC = 20;
 private final java.util.Random rnd = new java.util.Random(7); private long intakeSince = 0;
 public void update(){} public void intake(){ if (mode != Mode.INTAKE) intakeSince = System.nanoTime(); mode = Mode.INTAKE; }
 public void feed(){ mode = Mode.FEED; feeds++; } public void eject(){ mode = Mode.EJECT; } public void stop(){ mode = Mode.STOP; } public Mode mode(){ return mode; }
 public boolean unjamming(){ return false; }
 public double readCurrentA(){ if (simclock.Faults.on("zerocurrent")) return 0; if (mode != Mode.INTAKE) return 0.3 + 0.05 * rnd.nextGaussian();
  double since = (System.nanoTime() - intakeSince) / 1e9;
  return AMPS_EMPTY + ACTUAL_OFFSET + AMPS_PER_BALL * ACTUAL_PER_BALL_SCALE * Math.min(balls, 4) + NOISE_AMPS * rnd.nextGaussian() + (since < SPIKE_SEC ? SPIKE_AMPS * (1 - since / SPIKE_SEC) : 0); }
 /** Every sim loop: a volley empties the robot. */
 public void simStep(double dt){ if (mode == Mode.FEED && balls > 0) { fedSec += dt; while (balls > 0 && fedSec >= 1.0 / FEED_BALLS_PER_SEC) { balls--; fedSec -= 1.0 / FEED_BALLS_PER_SEC; } } else if (mode != Mode.FEED) fedSec = 0; }
}
