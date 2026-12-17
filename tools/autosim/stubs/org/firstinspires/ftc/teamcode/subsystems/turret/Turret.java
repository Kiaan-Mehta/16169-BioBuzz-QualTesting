package org.firstinspires.ftc.teamcode.subsystems.turret;
/**
 * Sim stand-in. Default: on target the moment it tracks. -Dshooter=real: swings at TurretConstants.SERVO_MAX_DEG_PER_SEC
 * to the angle the sim gives it (desiredDeg, the up CELL from the robot's pose), within MIN/MAX_ANGLE_DEG, and is on
 * target within ON_TARGET_TOLERANCE_DEG; targetDistance is the real distance to the CELL.
 * -Dfault=turretstuck: never on target (servo unplugged, or held against its stop). -Dfault=turretoff: settles 3 deg off.
 */
public class Turret { public static final boolean REAL = "real".equals(System.getProperty("shooter"));
 public static java.util.function.DoubleSupplier desiredDeg = () -> 0, distanceIn = () -> 60;
 public enum Mode { TRACK, FIXED }
 public boolean tracking; public double angle = 0, hold = 0; long last = 0;
 public Mode mode(){ return tracking ? Mode.TRACK : Mode.FIXED; }
 public void update(){ long now = System.nanoTime(); double dt = last == 0 ? 0 : (now - last) / 1e9; last = now; if (!REAL) return;
  double want = Math.max(TurretConstants.MIN_ANGLE_DEG, Math.min(TurretConstants.MAX_ANGLE_DEG, tracking ? desiredDeg.getAsDouble() : hold));
  // -Dfault=turretoff: the turret settles 3 deg off what it is told (servo load, feedback off), so never within 2 deg
  if (simclock.Faults.on("turretoff")) want += 3;
  double step = TurretConstants.SERVO_MAX_DEG_PER_SEC * dt; angle += Math.max(-step, Math.min(step, want - angle)); }
 public void track(){ tracking = true; } public void holdAngle(double deg){ tracking = false; hold = deg; }
 public boolean isOnTarget(){ if (simclock.Faults.on("turretstuck")) return false; return REAL ? tracking && Math.abs(desiredDeg.getAsDouble() - angle) < TurretConstants.ON_TARGET_TOLERANCE_DEG : tracking; }
 // as the real one: in any mode, the command inside the travel and the turret within ON_TARGET_TOLERANCE_DEG of it
 public boolean isSettled(){ return reachable() && (simclock.Faults.on("turretstuck") ? false : aimErrorDegrees() < TurretConstants.ON_TARGET_TOLERANCE_DEG); }
 public double aimErrorDegrees(){ return REAL ? Math.abs(Math.max(TurretConstants.MIN_ANGLE_DEG, Math.min(TurretConstants.MAX_ANGLE_DEG, tracking ? desiredDeg.getAsDouble() : hold)) - angle) : 0; }
 // as the real one: about the angle it is told (a FIXED hold inside the travel reads reachable, whatever the CELL)
 public boolean reachable(){ if (simclock.Faults.on("turretstuck")) return false; double a = tracking ? desiredDeg.getAsDouble() : hold; return !REAL || (a >= TurretConstants.MIN_ANGLE_DEG && a <= TurretConstants.MAX_ANGLE_DEG); }
 public double targetDistance(){ return REAL ? distanceIn.getAsDouble() : 60; } }
