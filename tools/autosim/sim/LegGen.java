import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.auto.*;

/** Prints routed travel legs for every pair of pickup ends (red side), as Leg.java lines. */
public class LegGen {
    public static void main(String[] a) {
        // from PARK too: the HIVE tip check may leave PARK to shoot a CELL that didn't tip, then park again
        // SHOT = FieldPoses.TUNED_SHOT: from a pickup to it, and from it to every pickup and PARK (the preload volley
        // goes there first, AutoBlocks.FIRST_SHOT_TUNED; so do TUNED_LAST_SHOT and a missed TIP's retry)
        // FAR = FieldPoses.FAR_TUNED_SHOT, the tuned spot on the far side (AutoBlocks.FAR_TUNED_SHOTS): from the pickups
        // to it, and from it to the pickups and PARK (not the middle). Printed after the rest, so the old legs keep their lines.
        String[] from = {"START", "AF", "SF", "MID", "GDN", "PARK", "SHOT", "FAR"}, to = {"AF", "SF", "MID", "GDN", "PARK", "SHOT", "FAR"};
        java.util.List<String> farLines = new java.util.ArrayList<>();
        for (String f : from) for (String t : to) {
            if (f.equals(t)) continue;
            boolean far = f.equals("FAR") || t.equals("FAR");
            if (far && (f.equals("START") || f.equals("PARK") || f.equals("SHOT") || f.equals("MID")
                    || t.equals("MID") || t.equals("SHOT"))) continue;
            if (t.equals("SHOT") && (f.equals("START") || f.equals("PARK"))) continue;
            // drawn by hand in Leg.java (TUNED_SHOT_TO_SCORING_FLOWER): routed, it went up the middle under our HIVE right
            // after the preload's TIP and 8 in. over the middle line (G409, G402)
            if (f.equals("SHOT") && t.equals("SF")) continue;
            boolean free = f.equals("START") || f.equals("PARK") || f.equals("SHOT") || f.equals("FAR"); // starts standing still, any direction
            Pose fp = f.equals("START") ? FieldPoses.START : f.equals("PARK") ? FieldPoses.PARK : f.equals("SHOT") ? FieldPoses.TUNED_SHOT
                    : f.equals("FAR") ? FieldPoses.FAR_TUNED_SHOT : Pickup.valueOf(f).exit;
            double fd = free ? Double.NaN : Pickup.valueOf(f).exitDeg;
            double fs = free ? 0 : Pickup.valueOf(f).exitSpeed;
            boolean endFree = t.equals("PARK") || t.equals("SHOT") || t.equals("FAR");
            Pose tp = t.equals("PARK") ? FieldPoses.PARK : t.equals("SHOT") ? FieldPoses.TUNED_SHOT
                    : t.equals("FAR") ? FieldPoses.FAR_TUNED_SHOT : Pickup.valueOf(t).entry;
            double td = endFree ? Double.NaN : Pickup.valueOf(t).entryDeg;
            double ta = endFree ? Double.NaN : Pickup.valueOf(t).approachDeg;
            long t0 = System.nanoTime();
            Pose[] r = Router.route(fp, fd, tp, ta, fs, a.length > 0);
            double sec = Router.seconds(r, fs);
            StringBuilder sb = new StringBuilder();
            for (int i = 1; i < r.length - 1; i++) sb.append(String.format("ctrl(%.3f, %.3f), ", r[i].x(), r[i].y()));
            if (Double.isInfinite(sec)) { System.err.println("no route " + f + ">" + t); continue; }
            String[] nm = {"START", "ALLIANCE_FLOWER", "SCORING_FLOWER", "MIDDLE", "GARDEN", "PARK", "TUNED_SHOT", "FAR_TUNED_SHOT"};
            String[] ky = {"START", "AF", "SF", "MID", "GDN", "PARK", "SHOT", "FAR"};
            String fn = nm[java.util.Arrays.asList(ky).indexOf(f)], tn = nm[java.util.Arrays.asList(ky).indexOf(t)];
            String fpn = f.equals("START") || f.equals("PARK") ? f : f.equals("SHOT") ? "TUNED_SHOT" : f.equals("FAR") ? "FAR_TUNED_SHOT" : f.equals("MID") ? "MIDDLE_END" : f.equals("AF") ? "ALLIANCE_FLOWER_LEAVE" : fn + "_GRAB";
            String tpn = t.equals("PARK") ? "PARK" : t.equals("SHOT") ? "TUNED_SHOT" : t.equals("FAR") ? "FAR_TUNED_SHOT" : t.equals("MID") ? "MIDDLE_TOP" : tn + "_LINEUP";
            String h = endFree ? "Heading.faceHive()" : String.format("Heading.aim(%.0f)", td);
            // To the far tuned spot no volley is on the way (it is shot there): turn steadily from the pickup's heading
            // to the spot's 270 (facing the HIVE), not face the HIVE all the way (from the alliance FLOWER that swung
            // the robot 265 deg and stopped it 0.6 s). From the far FLOWER 91, not 90: the turn is 180 deg, so this
            // makes it counter-clockwise (toward our wall, away from the middle) on both alliances.
            if (t.equals("FAR")) h = f.equals("AF") ? "Heading.linear(180, 270)" : f.equals("SF") ? "Heading.linear(91, 270)" : "Heading.constant(270)";
            String line = String.format("    %s(%s, %s, %s%s), // ~%.1f s", fn + "_TO_" + tn, h, fpn, sb, tpn, sec);
            if (far) farLines.add(line); else System.out.println(line);
        }
        for (String l : farLines) System.out.println(l);
    }
}
