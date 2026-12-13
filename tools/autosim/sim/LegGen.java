import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.auto.*;

/** Prints routed travel legs for every pair of pickup ends (red side), as Leg.java lines. */
public class LegGen {
    public static void main(String[] a) {
        // from PARK too: the HIVE tip check may leave PARK to shoot a CELL that didn't tip, then park again
        String[] from = {"START", "AF", "SF", "MID", "GDN", "PARK"}, to = {"AF", "SF", "MID", "GDN", "PARK"};
        for (String f : from) for (String t : to) {
            if (f.equals(t)) continue;
            boolean free = f.equals("START") || f.equals("PARK"); // starts standing still, any direction
            Pose fp = f.equals("START") ? FieldPoses.START : f.equals("PARK") ? FieldPoses.PARK : Pickup.valueOf(f).exit;
            double fd = free ? Double.NaN : Pickup.valueOf(f).exitDeg;
            double fs = free ? 0 : Pickup.valueOf(f).exitSpeed;
            Pose tp = t.equals("PARK") ? FieldPoses.PARK : Pickup.valueOf(t).entry;
            double td = t.equals("PARK") ? Double.NaN : Pickup.valueOf(t).entryDeg;
            double ta = t.equals("PARK") ? Double.NaN : Pickup.valueOf(t).approachDeg;
            long t0 = System.nanoTime();
            Pose[] r = Router.route(fp, fd, tp, ta, fs, a.length > 0);
            double sec = Router.seconds(r, fs);
            StringBuilder sb = new StringBuilder();
            for (int i = 1; i < r.length - 1; i++) sb.append(String.format("ctrl(%.3f, %.3f), ", r[i].x(), r[i].y()));
            if (Double.isInfinite(sec)) { System.err.println("no route " + f + ">" + t); continue; }
            String[] nm = {"START", "ALLIANCE_FLOWER", "SCORING_FLOWER", "MIDDLE", "GARDEN", "PARK"};
            String[] ky = {"START", "AF", "SF", "MID", "GDN", "PARK"};
            String fn = nm[java.util.Arrays.asList(ky).indexOf(f)], tn = nm[java.util.Arrays.asList(ky).indexOf(t)];
            String fpn = f.equals("START") || f.equals("PARK") ? f : f.equals("MID") ? "MIDDLE_END" : fn + "_GRAB";
            String tpn = t.equals("PARK") ? "PARK" : t.equals("MID") ? "MIDDLE_TOP" : tn + "_LINEUP";
            String h = t.equals("PARK") ? "Heading.faceHive()" : String.format("Heading.aim(%.0f)", td);
            System.out.printf("    %s(%s, %s, %s%s), // ~%.1f s%n", fn + "_TO_" + tn, h, fpn, sb, tpn, sec);
        }
    }
}
