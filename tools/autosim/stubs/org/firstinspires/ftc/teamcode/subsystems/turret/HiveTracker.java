package org.firstinspires.ftc.teamcode.subsystems.turret;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
public class HiveTracker { public enum Cell { SCORING, AUDIENCE }
 private final Alliance alliance; private Cell raised;
 public HiveTracker(Alliance a){ alliance = a; raised = startingRaisedCell(a); }
 public static Cell startingRaisedCell(Alliance a){ return a == Alliance.RED ? Cell.AUDIENCE : Cell.SCORING; }
 public Alliance alliance(){ return alliance; }
 public void setRaisedCell(Cell c){ raised = c; }
 public Cell raisedCell(){ return raised; }
 public double[] aimPoint(){ return new double[]{ alliance == Alliance.RED ? 59.25 : 84.75, raised == Cell.AUDIENCE ? 63.2 : 80.8 }; } public double[] correction(){ return new double[]{0,0}; } public boolean hasSeenHive(){ return false; }
 public VisionPortal.CameraState cameraState(){ return VisionPortal.CameraState.STREAMING; } public void close(){} }
