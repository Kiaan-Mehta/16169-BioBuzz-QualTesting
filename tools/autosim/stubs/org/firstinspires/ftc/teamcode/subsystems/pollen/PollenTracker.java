package org.firstinspires.ftc.teamcode.subsystems.pollen;
import com.pedropathing.math.Pose;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
/** Sim stub: sees fake balls (field x, y) in front of the robot like the PollenCam (about 60 deg wide, 12.6-72 in).
 * -Dfault=blindcam: sees nothing (not streaming, lens covered). */
public class PollenTracker {
 public static final class Sighting { public final double forward, left, range, bearing, fieldX, fieldY;
  Sighting(double fx, double fy, Pose p) { fieldX = fx; fieldY = fy; double dx = fx - p.x(), dy = fy - p.y(), c = Math.cos(p.heading()), s = Math.sin(p.heading());
   forward = dx * c + dy * s; left = -dx * s + dy * c; range = Math.hypot(dx, dy); bearing = Math.atan2(left, forward); } }
 public static final List<double[]> fakeBalls = new ArrayList<>();
 public static Supplier<Pose> pose = null;
 public List<Sighting> sightings() { List<Sighting> out = new ArrayList<>(); if (pose == null || simclock.Faults.on("blindcam")) return out; Pose p = pose.get();
  for (double[] b : fakeBalls) { Sighting s = new Sighting(b[0], b[1], p);
   if (s.forward < 12.6 || s.range > 72 || Math.abs(Math.toDegrees(s.bearing)) > 30) continue; out.add(s); }
  return out; }
 public Sighting nearest() { Sighting best = null; for (Sighting s : sightings()) if (best == null || s.range < best.range) best = s; return best; }
 public void close(){} }
