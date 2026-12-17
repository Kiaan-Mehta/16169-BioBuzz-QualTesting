package org.firstinspires.ftc.teamcode.subsystems.intake;
/**
 * Sim intake. {@code balls} is how many POLLEN are really in the robot (FastSim adds them during pickups); FEED
 * empties it at FEED_BALLS_PER_SEC. (No current model since the auto's current count was removed, 2026-12-16.)
 */
public class Intake { public enum Mode { STOP, INTAKE, FEED, EJECT } public Mode mode = Mode.STOP; public int feeds = 0;
 public int balls = 0; public double fedSec = 0;
 public static double FEED_BALLS_PER_SEC = 20;
 public void update(){} public void intake(){ mode = Mode.INTAKE; }
 public void feed(){ mode = Mode.FEED; feeds++; } public void eject(){ mode = Mode.EJECT; } public void stop(){ mode = Mode.STOP; } public Mode mode(){ return mode; }
 public boolean unjamming(){ return false; }
 /** Every sim loop: a volley empties the robot. */
 public void simStep(double dt){ if (mode == Mode.FEED && balls > 0) { fedSec += dt; while (balls > 0 && fedSec >= 1.0 / FEED_BALLS_PER_SEC) { balls--; fedSec -= 1.0 / FEED_BALLS_PER_SEC; } } else if (mode != Mode.FEED) fedSec = 0; }
}
