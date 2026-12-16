import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.auto.*;

/** Prints routed travel legs for every pair of pickup ends (red side), as Leg.java lines. */
public class LegGen {
    public static void main(String[] a) {
        // from PARK too: the HIVE tip check may leave PARK to shoot a CELL that didn't tip, then park again
        // SHOT = FieldPoses.TUNED_SHOT: from a pickup to it, and from it to every pickup and PARK (the preload volley
        // goes there first, AutoBlocks.FIRST_SHOT_TUNED; so do TUNED_LAST_SHOT and a missed TIP's retry)
        String[] from = {"START", "AF", "SF", "MID", "GDN", "PARK", "SHOT"}, to = {"AF", "SF", "MID", "GDN", "PARK", "SHOT"};
        for (String f : from) for (String t : to) {
            if (f.equals(t)) continue;
            if (t.equals("SHOT") && (f.equals("START") || f.equals("PARK"))) continue;
            // drawn by hand in Leg.java (TUNED_SHOT_TO_SCORING_FLOWER): routed, it went up the middle under our HIVE right
            // after the preload's TIP and 8 in. over the middle line (G409, G402)
            if (f.equals("SHOT") && t.equals("SF")) continue;
            boolean free = f.equals("START") || f.equals("PARK") || f.equals("SHOT"); // starts standing still, any direction
            Pose fp = f.equals("START") ? FieldPoses.START : f.equals("PARK") ? FieldPoses.PARK : f.equals("SHOT") ? FieldPoses.TUNED_SHOT : Pickup.valueOf(f).exit;
            double fd = free ? Double.NaN : Pickup.valueOf(f).exitDeg;
            double fs = free ? 0 : Pickup.valueOf(f).exitSpeed;
            boolean endFree = t.equals("PARK") || t.equals("SHOT");
            Pose tp = t.equals("PARK") ? FieldPoses.PARK : t.equals("SHOT") ? FieldPoses.TUNED_SHOT : Pickup.valueOf(t).entry;
            double td = endFree ? Double.NaN : Pickup.valueOf(t).entryDeg;
            double ta = endFree ? Double.NaN : Pickup.valueOf(t).approachDeg;
            long t0 = System.nanoTime();
            Pose[] r = Router.route(fp, fd, tp, ta, fs, a.length > 0);
            double sec = Router.seconds(r, fs);
            StringBuilder sb = new StringBuilder();
            for (int i = 1; i < r.length - 1; i++) sb.append(String.format("ctrl(%.3f, %.3f), ", r[i].x(), r[i].y()));
            if (Double.isInfinite(sec)) { System.err.println("no route " + f + ">" + t); continue; }
            String[] nm = {"START", "ALLIANCE_FLOWER", "SCORING_FLOWER", "MIDDLE", "GARDEN", "PARK", "TUNED_SHOT"};
            String[] ky = {"START", "AF", "SF", "MID", "GDN", "PARK", "SHOT"};
            String fn = nm[java.util.Arrays.asList(ky).indexOf(f)], tn = nm[java.util.Arrays.asList(ky).indexOf(t)];
            String fpn = f.equals("START") || f.equals("PARK") ? f : f.equals("SHOT") ? "TUNED_SHOT" : f.equals("MID") ? "MIDDLE_END" : f.equals("AF") ? "ALLIANCE_FLOWER_LEAVE" : fn + "_GRAB";
            String tpn = t.equals("PARK") ? "PARK" : t.equals("SHOT") ? "TUNED_SHOT" : t.equals("MID") ? "MIDDLE_TOP" : tn + "_LINEUP";
            String h = endFree ? "Heading.faceHive()" : String.format("Heading.aim(%.0f)", td);
            System.out.printf("    %s(%s, %s, %s%s), // ~%.1f s%n", fn + "_TO_" + tn, h, fpn, sb, tpn, sec);
        }
    }
}
