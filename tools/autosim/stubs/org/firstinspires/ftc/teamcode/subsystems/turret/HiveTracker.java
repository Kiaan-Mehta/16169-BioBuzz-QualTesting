package org.firstinspires.ftc.teamcode.subsystems.turret;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
/**
 * Stand-in for the turret camera's HIVE tracker. Its camera answers auto's TIP checks (expectTip) on a schedule:
 * <ul>
 *   <li>default: every expected TIP happens, seen TIPPED SEEN_SEC after the volley;</li>
 *   <li>-Dtipfail=1,3 (which expected TIPs, counting from 1) or -Dtipfail=all: those don't happen (misses); the camera
 *       sees the old CELL still up and says NOT_TIPPED TIP_SETTLE_SEC + 0.1 s after the volley, or -Dtiplate=s after it
 *       (a camera that only sees the HIVE later);</li>
 *   <li>-Dhivecam=blind: the camera never sees the HIVE (no answers);</li>
 *   <li>-Dhivecam=untipped: the HIVE never tips (PATHS ONLY scores nothing): every expected TIP fails, and a CELL set by
 *       hand is put back ~0.1 s later, as the real one did before expectTip.</li>
 * </ul>
 * Nothing happens while cameraSetsRaised is off (PATHS ONLY), like the real one.
 */
public class HiveTracker { public enum Cell { SCORING, AUDIENCE }
 public enum TipCheck { NONE, WAITING, TIPPED, NOT_TIPPED }
 private final Alliance alliance; private Cell raised;
 public HiveTracker(Alliance a){ alliance = a; raised = startingRaisedCell(a); }
 public static Cell startingRaisedCell(Alliance a){ return a == Alliance.RED ? Cell.AUDIENCE : Cell.SCORING; }
 public Alliance alliance(){ return alliance; }
 static final String CAM = System.getProperty("hivecam", ""), FAIL = System.getProperty("tipfail", "");
 static final boolean UNTIPPED_CAM = "untipped".equals(CAM), BLIND = "blind".equals(CAM);
 /** Seconds after an expected TIP that the camera sees it happened. */
 public static double SEEN_SEC = 1.2;
 public boolean cameraSetsRaised = true; private Cell seen; private long setAt;
 /** As the real one's; the sim's HIVE is at 72, 72 on its 144 in. field, so the aim leaves the shift out. */
 public boolean cameraAims = true; public double centerShiftX = 0, centerShiftY = 0;
 private TipCheck tipCheck = TipCheck.NONE; private Cell tipFrom; private long tipAt; private boolean willFail; private int expected = 0, failedTips = 0;
 public void setRaisedCell(Cell c){ if (seen == null) seen = raised; raised = c; setAt = System.nanoTime(); tipCheck = TipCheck.NONE; tipFrom = null; }
 public void expectTip(Cell c){ Cell from = raised; setRaisedCell(c); seen = null; if (from == c) return;
  expected++; tipFrom = from; tipAt = System.nanoTime(); tipCheck = TipCheck.WAITING;
  willFail = UNTIPPED_CAM || FAIL.equals("all") || java.util.Arrays.asList(FAIL.split(",")).contains(String.valueOf(expected)); }
 private double since(long t){ return (System.nanoTime() - t) / 1e9; }
 private void poll(){
  if (!cameraSetsRaised) return;
  if (UNTIPPED_CAM && tipCheck == TipCheck.NONE && seen != null && raised != seen && since(setAt) > 0.1) raised = seen;
  if (tipCheck != TipCheck.WAITING || BLIND) return;
  double late = Double.parseDouble(System.getProperty("tiplate", "0"));
  if (willFail && since(tipAt) > Math.max(TurretConstants.TIP_SETTLE_SEC + 0.1, late)) { raised = tipFrom; tipFrom = null; tipCheck = TipCheck.NOT_TIPPED; failedTips++; }
  else if (!willFail && since(tipAt) > SEEN_SEC) { tipFrom = null; tipCheck = TipCheck.TIPPED; } }
 public Cell raisedCell(){ poll(); return raised; }
 public TipCheck tipCheck(){ poll(); return tipCheck; }
 public int failedTips(){ poll(); return failedTips; }
 public boolean tipAnswerDue(){ poll(); return tipCheck == TipCheck.WAITING && since(tipAt) < TurretConstants.TIP_SETTLE_SEC + TurretConstants.TIP_ANSWER_SEC; }
 /** Expected TIPs so far (sim reports). */
 public int expectedTips(){ return expected; }
 public double[] aimPoint(){ poll(); return new double[]{ alliance == Alliance.RED ? 59.25 : 84.75, raised == Cell.AUDIENCE ? 63.2 : 80.8 }; } public double[] correction(){ return new double[]{0,0}; } public boolean hasSeenHive(){ return false; }
 public VisionPortal.CameraState cameraState(){ return VisionPortal.CameraState.STREAMING; } public void close(){} public void closeInBackground(){ close(); } }
