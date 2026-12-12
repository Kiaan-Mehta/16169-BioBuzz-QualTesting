package org.firstinspires.ftc.teamcode.subsystems.turret;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
public class HiveTracker { public enum Cell { SCORING, AUDIENCE }
 private final Alliance alliance; private Cell raised;
 public HiveTracker(Alliance a){ alliance = a; raised = startingRaisedCell(a); }
 public static Cell startingRaisedCell(Alliance a){ return a == Alliance.RED ? Cell.AUDIENCE : Cell.SCORING; }
 public Alliance alliance(){ return alliance; }
 // -Dhivecam=untipped: the camera keeps seeing the HIVE as it was at the start (PATHS ONLY: nothing is scored, so it never
 // tips) and, like the real one after FRAMES_TO_CONFIRM_TIP frames, puts that CELL back ~0.1 s after the plan changes it,
 // unless cameraSetsRaised is off.
 static final boolean UNTIPPED_CAM = "untipped".equals(System.getProperty("hivecam"));
 public boolean cameraSetsRaised = true; private Cell seen; private long setAt;
 public void setRaisedCell(Cell c){ if (seen == null) seen = raised; raised = c; setAt = System.nanoTime(); }
 public Cell raisedCell(){
  if (UNTIPPED_CAM && cameraSetsRaised && seen != null && raised != seen && System.nanoTime() - setAt > 100_000_000L) raised = seen;
  return raised; }
 public double[] aimPoint(){ return new double[]{ alliance == Alliance.RED ? 59.25 : 84.75, raised == Cell.AUDIENCE ? 63.2 : 80.8 }; } public double[] correction(){ return new double[]{0,0}; } public boolean hasSeenHive(){ return false; }
 public VisionPortal.CameraState cameraState(){ return VisionPortal.CameraState.STREAMING; } public void close(){} }
