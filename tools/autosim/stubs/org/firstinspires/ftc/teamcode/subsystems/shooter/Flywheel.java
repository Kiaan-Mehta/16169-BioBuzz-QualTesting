package org.firstinspires.ftc.teamcode.subsystems.shooter;
import static org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants.*;
/**
 * Sim stand-in. Default: ready 0.8 s after it starts spinning, whatever the target. -Dshooter=real: the real control
 * law (full power below FULL_POWER_BELOW_RPM, else KS + KV*target + KP*error, never backwards) on a motor that heads
 * for 6000 rpm x power with time constant TAU_SEC, and coasts down with COAST_TAU_SEC when the power is 0; the shot
 * table for rpm and hood angle, the hood at HOOD_MAX_DEG_PER_SEC, ready after READY_TIME_SEC within READY_TOLERANCE_RPM.
 * TAU_SEC and COAST_TAU_SEC are guesses: measure them on the robot.
 * -Dfault=nospin: never gets to speed (rpm 0, never ready), whatever it is told.
 * -Dfault=offspeed: settles 3% under its target and never reads ready (untuned KV / KP, a ready tolerance too tight).
 */
public class Flywheel { public static final boolean REAL = "real".equals(System.getProperty("shooter"));
 static final double BATT = Double.parseDouble(System.getProperty("battery", "NaN"));
 public static double FREE_RPM = 6000, TAU_SEC = Double.parseDouble(System.getProperty("flyTau", "0.6")), COAST_TAU_SEC = Double.parseDouble(System.getProperty("flyCoast", "4"));
 double target = 0; long since = 0; public double rpm = 0, hoodDeg = 70, hoodWant = 70; long last = 0, readySince = -1;
 public void update(){ long now = System.nanoTime(); double dt = last == 0 ? 0 : (now - last) / 1e9; last = now; if (!REAL) return;
  // -Dbattery=V: as the real one, the formula's power is scaled by NOMINAL_VOLTAGE / V (full power isn't), and the
  // motor heads for FREE_RPM x power x V / NOMINAL_VOLTAGE
  double vs = Double.isNaN(BATT) ? 1 : NOMINAL_VOLTAGE / BATT;
  double power = target <= 0 ? 0 : target - rpm > FULL_POWER_BELOW_RPM ? 1 : Math.max(0, Math.min(1, (KS + KV * target + KP * (target - rpm)) * vs));
  rpm += (power > 0 ? (FREE_RPM * power / vs - rpm) / TAU_SEC : -rpm / COAST_TAU_SEC) * dt;
  double step = HOOD_MAX_DEG_PER_SEC * dt; hoodDeg += Math.max(-step, Math.min(step, hoodWant - hoodDeg));
  boolean in = target > 0 && Math.abs(target - rpm) < READY_TOLERANCE_RPM; if (!in) readySince = -1; else if (readySince < 0) readySince = now; }
 public void setTargetRpm(double r){ if (target == 0 && r > 0) since = System.nanoTime(); target = Math.max(0, r); }
 public void setTargetForDistance(double d){ if (!REAL) { setTargetRpm(3000 + 10*d); return; } setTargetRpm(interp(TABLE_RPM, d)); hoodWant = interp(TABLE_SHOT_DEG, d); }
 static double interp(double[] v, double d){ double[] x = TABLE_DISTANCE_IN; if (d <= x[0]) return v[0]; for (int i = 1; i < x.length; i++) if (d <= x[i]) return v[i-1] + (v[i]-v[i-1]) * (d - x[i-1]) / (x[i] - x[i-1]); return v[v.length-1]; }
 public void stop(){ target = 0; }
 public boolean isReady(){ if (simclock.Faults.on("nospin") || simclock.Faults.on("offspeed")) return false; if (!REAL) return target > 0 && (System.nanoTime()-since)/1e9 > 0.8;
  return readySince >= 0 && (System.nanoTime() - readySince) / 1e9 >= READY_TIME_SEC && Math.abs(hoodDeg - hoodWant) < HOOD_READY_TOLERANCE_DEG; }
 public double targetRpm(){ return target; }
 public double hoodErrorDegrees(){ return REAL ? Math.abs(hoodDeg - hoodWant) : 0; }
 /** default mode: rises evenly to the target over the 0.8 s it takes to be ready */
 public double rpm(){ if (simclock.Faults.on("nospin")) return 0; double off = simclock.Faults.on("offspeed") ? 0.97 : 1; if (REAL) return rpm * off; if (target <= 0) return 0; double t = (System.nanoTime() - since) / 1e9; return off * target * Math.min(1, t / 0.8); }
 public static double rpmForDistance(double d){ return interp(TABLE_RPM, d); }
 // the team's shot boost and ball count (2026-12-12): not simulated (the offsets are 0 until tuned), only recorded
 // for the checks: how many boosts were started, and the ball count each volley is fed with (FastSim)
 public int boosts = 0; public void startShotBoost(){ boosts++; }
public void setNoReverse(boolean on){ } // FlywheelCommands.shoot keeps the real wheel from reversing; nothing to do here

}
