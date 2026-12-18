import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.*;
import com.pedropathing.ivy.Scheduler;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.lang.reflect.Field;
import java.util.*;

public class FastSim {
    // Foresight tuning from the qual repo (pedro/Constants.foresightConfig, commit 86fdb08).
    static ForesightConfig cfg = new ForesightConfig(c -> {
        Controller pf = Controller.proportional(0.30555661928341454), sf = Controller.proportional(0.1128950062019844);
        Controller pl = Controller.proportional(0.42770946350439965), sl = Controller.proportional(0.15802721815752716);
        c.forwardTranslational.set(Controller.piecewise(sf).put(2.5, pf));
        c.strafeTranslational.set(Controller.piecewise(sl).put(2.5, pl));
        c.coast.set(Controller.proportionalFeedforward(0.01759773276391592));
        c.brake.set(Controller.proportionalFeedforward(0.014958072849328532));
        c.headingFeedback.set(Controller.proportional(4.428924285052985));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03202331164561896, 0.006175732833979333));
        c.linearBrakeCoefficients.set(Matrix.diag(0.03771155307360848, 0.05082195782842475));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018087090512024008, 0.001300096378980068));
        c.maxAchievableForwardVelocity.set(75.52696669027048);
        c.maxAchievableStrafeVelocity.set(63.7438793435099);
        c.naturalForwardDeceleration.set(111.95248199583564);
        c.naturalStrafeDeceleration.set(142.62344322644535);
    });

    static class SimDrive implements Drivetrain {
        volatile DrivePowers p = DrivePowers.zero(); volatile boolean coast = true; static int nanPowers = 0;
        public void drive(DrivePowers q, boolean manual) {
            // a NaN power (from a NaN pose) reaches the hub as (int) NaN = 0: the wheels stop
            if (Double.isNaN(q.forward() + q.strafe() + q.turn())) { nanPowers++; stop(); return; }
            double[] w = w(q); double m = 1; for (double x : w) m = Math.max(m, Math.abs(x));
            p = new DrivePowers(q.forward()/m, q.strafe()/m, q.turn()/m);
            coast = Math.abs(p.forward())+Math.abs(p.strafe())+Math.abs(p.turn()) < 1e-6;
        }
        double[] w(DrivePowers q){ return new double[]{q.forward()-q.strafe()-q.turn(), q.forward()+q.strafe()+q.turn(), q.forward()+q.strafe()-q.turn(), q.forward()-q.strafe()+q.turn()}; }
        public double maxScaling(DrivePowers c, DrivePowers d) { double[] a=w(c), b=w(d); double l=1;
            for (int i=0;i<4;i++){ if (Math.abs(b[i])<1e-9) continue; double t1=(1-a[i])/b[i], t2=(-1-a[i])/b[i];
                if (t1>=0&&t1<l) l=t1; if (t2>=0&&t2<l) l=t2; } return Math.max(0, Math.min(1, l)); }
        public void stop(){ p = DrivePowers.zero(); coast = true; } public void stop(boolean b){ stop(); }
        public Map<String,Object> debug(){ return new HashMap<>(); }
        public double interpolateVelocity(double x, double y, double t){ return 1.0/(Math.abs(Math.cos(t))/x + Math.abs(Math.sin(t))/y); }
    }
    static class SimLoc implements Localizer {
        final SimDrive d; Pose pose = Pose.zero(); double vf, vs, w; long lastNs = 0;
        static double VF=75.5, VS=63.7; static final double WMAX=5.5, AF=170, AS=150, AW=25, NF=112.0, NS=142.6, NW=8;
        /**
         * -Dbattery=V: the battery's voltage at rest (none: the robot as tuned, as before). The motors push with
         * power x volts / TUNED_V, TUNED_V being the battery the Foresight tune (VF, AF ...) stands for (-DtunedV,
         * 13.0 = VoltageDrive.NOMINAL_VOLTAGE), and the battery dips by up to -Dsag volts (0.8) at full drive power.
         * The Control Hub's voltage reading (VoltageDrive) is the dipped voltage.
         */
        static final double BATT = Double.parseDouble(System.getProperty("battery", "NaN")),
                TUNED_V = Double.parseDouble(System.getProperty("tunedV", "13.0")), SAG = Double.parseDouble(System.getProperty("sag", "0.8"));
        static double boostMin = 1e9, boostMax = 0, voltsMin = 1e9;
        double volts(){ if (Double.isNaN(BATT)) return Double.NaN;
            double load = Math.min(1, Math.abs(d.p.forward()) + Math.abs(d.p.strafe()) + Math.abs(d.p.turn()));
            double v = BATT - SAG * load; voltsMin = Math.min(voltsMin, v); return v; }
        SimLoc(SimDrive d){ this.d = d; }
        public void setPose(Pose p){ pose = p; vf = vs = w = 0; }
        /** -Dfault=nanpose@t:dur: the Pinpoint reports NaN meanwhile (the robot itself keeps its real pose). */
        static int nanReads = 0;
        public MotionState state(){ if (simclock.Faults.on("nanpose")) { nanReads++; return MotionState.ofVelocity(new Pose(Double.NaN, Double.NaN, Double.NaN), new Velocity(Double.NaN, Double.NaN, Double.NaN)); }
            double c=Math.cos(pose.heading()), s=Math.sin(pose.heading());
            return MotionState.ofVelocity(pose, new Velocity(vf*c - vs*s, vf*s + vs*c, w)); }
        static double coast(double v, double a, double dt){ double dv=a*dt; return Math.abs(v)<=dv ? 0 : v-Math.signum(v)*dv; }
        public void update(){
            long now = simclock.Clock.nanoTime(); double dt = lastNs == 0 ? 0 : Math.min(0.05, (now-lastNs)/1e9); lastNs = now;
            if (simclock.Faults.on("pin")) { vf = vs = w = 0; return; } // pinned by another robot
            if (d.coast) { vf=coast(vf,NF,dt); vs=coast(vs,NS,dt); w=coast(w,NW,dt); }
            else { double k = Double.isNaN(BATT) ? 1 : volts() / TUNED_V; // -Dbattery: the motors push with power x volts
                vf += AF*(d.p.forward()*k-vf/VF)*dt; vs += AS*(d.p.strafe()*k-vs/VS)*dt; w += AW*(d.p.turn()*k-w/WMAX)*dt; }
            // -Dfault=slowturn: a robot that turns no faster than ~35 deg/s (still turning when a volley starts)
            if (simclock.Faults.on("slowturn")) w = Math.max(-0.6, Math.min(0.6, w));
            double c=Math.cos(pose.heading()), s=Math.sin(pose.heading()); double h = pose.heading()+w*dt;
            pose = new Pose(pose.x()+(vf*c-vs*s)*dt, pose.y()+(vf*s+vs*c)*dt, ((h%(2*Math.PI))+2*Math.PI)%(2*Math.PI));
            walls();
            if (SOLID_FLOWERS) flowers();
        }
        /**
         * -Dflowers=solid: the four FLOWERs (RobotShape's footprint, FLOWER_DEPTH x 2 FLOWER_HALF_WIDTH on the wall) stop
         * the robot's outline like a wall. The grab points are inside them on purpose, so a pickup leg ends short.
         */
        static final boolean SOLID_FLOWERS = "solid".equals(System.getProperty("flowers"));
        static double flowerImpact = 0; static String flowerImpactAt = "";
        void flowers(){
            double c=Math.cos(pose.heading()), s=Math.sin(pose.heading());
            Pose af = FieldPoses.ALLIANCE_FLOWER_GRAB, sf = FieldPoses.SCORING_FLOWER_GRAB;
            double D = RobotShape.FLOWER_DEPTH, W = RobotShape.FLOWER_HALF_WIDTH;
            // {x0, x1, y0, y1, normal x, normal y}
            double[][] boxes = {{0, D, af.y()-W, af.y()+W, 1, 0}, {144-D, 144, 144-af.y()-W, 144-af.y()+W, -1, 0},
                    {sf.x()-W, sf.x()+W, 144-D, 144, 0, -1}, {144-sf.x()-W, 144-sf.x()+W, 0, D, 0, 1}};
            java.util.List<double[]> pts = new java.util.ArrayList<>();
            for (double fa = -RobotShape.BACK; fa <= RobotShape.FRONT + 1e-9; fa += (RobotShape.FRONT + RobotShape.BACK) / 16)
                for (double la = -RobotShape.RIGHT; la <= RobotShape.LEFT + 1e-9; la += (RobotShape.LEFT + RobotShape.RIGHT) / 12)
                    if (fa <= -RobotShape.BACK + 0.01 || fa >= RobotShape.FRONT - 0.01 || la <= -RobotShape.RIGHT + 0.01 || la >= RobotShape.LEFT - 0.01) pts.add(new double[]{fa, la});
            pts.add(new double[]{dropdownReach, RobotShape.DROPDOWN_HALF_WIDTH}); pts.add(new double[]{dropdownReach, -RobotShape.DROPDOWN_HALF_WIDTH});
            for (double[] b : boxes) {
                double push = 0;
                for (double[] q : pts) { double x=pose.x()+q[0]*c-q[1]*s, y=pose.y()+q[0]*s+q[1]*c;
                    if (x > b[0] && x < b[1] && y > b[2] && y < b[3]) push = Math.max(push, b[4] > 0 ? b[1]-x : b[4] < 0 ? x-b[0] : b[5] > 0 ? b[3]-y : y-b[2]); }
                if (push <= 0) continue;
                double vx=vf*c-vs*s, vy=vf*s+vs*c, into = -(vx*b[4]+vy*b[5]);
                if (into > 0) { if (into > flowerImpact) { flowerImpact = into; flowerImpactAt = String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, pose.x(), pose.y(), Math.toDegrees(pose.heading())); }
                    vx += into*b[4]; vy += into*b[5]; }
                pose = new Pose(pose.x()+push*b[4], pose.y()+push*b[5], pose.heading());
                vf = vx*c+vy*s; vs = -vx*s+vy*c;
            }
        }
        /**
         * Field walls: the robot (its CAD footprint, RobotShape, plus the dropdown wherever it is in its swing) can't go
         * through them; record how fast it hits one.
         */
        static double impact = 0; static String impactAt = "";
        /** How far ahead the dropdown reaches right now (FastSim sets it every loop). */
        static double dropdownReach = RobotShape.dropdownReach(RobotShape.DROPDOWN_TRAVEL_DEG);
        void walls(){
            double c=Math.cos(pose.heading()), s=Math.sin(pose.heading());
            double minX=1e9,maxX=-1e9,minY=1e9,maxY=-1e9;
            double[][] pts = {{RobotShape.FRONT, RobotShape.LEFT}, {RobotShape.FRONT, -RobotShape.RIGHT}, {-RobotShape.BACK, RobotShape.LEFT},
                    {-RobotShape.BACK, -RobotShape.RIGHT}, {dropdownReach, RobotShape.DROPDOWN_HALF_WIDTH}, {dropdownReach, -RobotShape.DROPDOWN_HALF_WIDTH}};
            for (double[] q : pts){ double x=pose.x()+q[0]*c-q[1]*s, y=pose.y()+q[0]*s+q[1]*c;
                minX=Math.min(minX,x); maxX=Math.max(maxX,x); minY=Math.min(minY,y); maxY=Math.max(maxY,y); }
            double dx = minX < 0 ? -minX : maxX > 144 ? 144-maxX : 0, dy = minY < 0 ? -minY : maxY > 144 ? 144-maxY : 0;
            if (dx == 0 && dy == 0) return;
            double vx=vf*c-vs*s, vy=vf*s+vs*c;
            if (dx != 0 && vx*dx < 0) { double hit=Math.abs(vx); if (hit>impact){impact=hit; impactAt=String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, pose.x(), pose.y(), Math.toDegrees(pose.heading()));} vx=0; }
            if (dy != 0 && vy*dy < 0) { double hit=Math.abs(vy); if (hit>impact){impact=hit; impactAt=String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, pose.x(), pose.y(), Math.toDegrees(pose.heading()));} vy=0; }
            pose = new Pose(pose.x()+dx, pose.y()+dy, pose.heading());
            vf = vx*c+vy*s; vs = -vx*s+vy*c;
        }
        public void reset(){ setPose(Pose.zero()); }
    }

    static SimLoc SIMLOC;
    static final StringBuilder INIT_BALLS = new StringBuilder();
    static final List<String> stepQueue = new ArrayList<>();
    static String trim(StringBuilder b) { return b.length() == 0 ? "" : b.substring(0, b.length() - 1); }

    /** Points around the robot's outline (RobotShape, robot frame: +x forward, +y left), plus the dropdown's tips. */
    static List<double[]> footprint(double dropdownReach) {
        List<double[]> pts = new ArrayList<>();
        for (int i = 0; i <= 8; i++) { double fa = -RobotShape.BACK + i * (RobotShape.FRONT + RobotShape.BACK) / 8;
            pts.add(new double[] {fa, RobotShape.LEFT}); pts.add(new double[] {fa, -RobotShape.RIGHT}); }
        for (int i = 1; i < 6; i++) { double la = -RobotShape.RIGHT + i * (RobotShape.LEFT + RobotShape.RIGHT) / 6;
            pts.add(new double[] {RobotShape.FRONT, la}); pts.add(new double[] {-RobotShape.BACK, la}); }
        if (dropdownReach > RobotShape.FRONT) { pts.add(new double[] {dropdownReach, RobotShape.DROPDOWN_HALF_WIDTH}); pts.add(new double[] {dropdownReach, -RobotShape.DROPDOWN_HALF_WIDTH}); }
        return pts;
    }

    public static void main(String[] a) throws Exception {
        // -Dset.Aim.AIM_REACH_DEG=60 sets a public static in the auto package (or a full class name)
        for (String k : System.getProperties().stringPropertyNames()) if (k.startsWith("set.")) {
            String rest = k.substring(4); int dot = rest.lastIndexOf('.'); String cls = rest.substring(0, dot), fld = rest.substring(dot + 1);
            Class<?> c; try { c = Class.forName("org.firstinspires.ftc.teamcode.auto." + cls); } catch (ClassNotFoundException e) {
                try { c = Class.forName("org.firstinspires.ftc.teamcode.opmodes." + cls); } catch (ClassNotFoundException e2) { c = Class.forName(cls); } }
            Field f = c.getField(fld); String v = System.getProperty(k);
            if (f.getType() == double.class) f.setDouble(null, Double.parseDouble(v)); else if (f.getType() == boolean.class) f.setBoolean(null, Boolean.parseBoolean(v)); else if (f.getType() == int.class) f.setInt(null, Integer.parseInt(v));
        }
        // (the intake-current POLLEN count was removed from the auto on 2026-12-16: it counts by the plan)
        // -Dvmax=fwd,strafe: what-if top speeds (in/s) for both the robot and Foresight (a re-tune on a full battery, say).
        // 535 rpm on a 104 mm wheel is 114.7 in/s free; the tuned 75.5 / 63.7 are what this robot measured loaded.
        if (System.getProperty("vmax") != null) { String[] v = System.getProperty("vmax").split(",");
            SimLoc.VF = Double.parseDouble(v[0]); SimLoc.VS = Double.parseDouble(v[1]);
            cfg.maxAchievableForwardVelocity.set(SimLoc.VF); cfg.maxAchievableStrafeVelocity.set(SimLoc.VS); }
        String side = a[0]; String[] custom = a[1].startsWith("ORDER:") ? a[1].substring(6).split(",") : null;
        if (custom == null) BioBuzzAuto.routine = Routine.valueOf(a[1]);
        // -Ddelay=s: the menu's start delay (AUTO's 30 s still count from START)
        BioBuzzAuto.startDelaySec = Double.parseDouble(System.getProperty("delay", "0"));
        if (custom != null && custom.length == 1 && custom[0].isEmpty()) custom = new String[0];
        if (a.length > 2) AutoBlocks.SHOOT_WHILE_DRIVING = Boolean.parseBoolean(a[2]);
        AutoBlocks.CAMERA_SETS_RAISED = Boolean.getBoolean("camraised"); // -Dcamraised=true: the camera sets the raised CELL (off like the robot)
        AutoBlocks.CHECK_TIPS = Boolean.getBoolean("checktips"); // -Dchecktips=true: HIVE tip check on (tipcheck.sh); off by default like the robot
        double limit = a.length > 3 ? Double.parseDouble(a[3]) : 34;
        SimDrive drive = new SimDrive();
        SIMLOC = new SimLoc(drive);
        // the robot wraps its Pinpoint in CorrectedLocalizer (pedro/Constants.create): so does the sim
        // ...and its drivetrain in VoltageDrive (off unless the modular auto turns it on); the voltage it reads: -Dbattery
        org.firstinspires.ftc.teamcode.pedro.VoltageDrive vdrive = new org.firstinspires.ftc.teamcode.pedro.VoltageDrive(drive, SIMLOC::volts);
        Constants.simFollower = new Follower(new org.firstinspires.ftc.teamcode.pedro.CorrectedLocalizer(SIMLOC), vdrive, new Foresight(cfg));
        BioBuzzAuto op = side.equals("RED") ? new RedAuto() : new BlueAuto();
        op.telemetry = new Telemetry(){ public Object addLine(String s){return null;} public Object addData(String c, Object v){return null;} public Object addData(String c, String f, Object... x){return null;} };

        op.init(); for (int i = 0; i < 5; i++) { op.init_loop(); simclock.Clock.advanceMs(20); }
        // -Dinitnudge=dx,dy: the robot is slid into its start spot after INIT; the Pinpoint counts that move, so it
        // reads (dx, dy) in. off the real pose until something sets the pose again
        if (System.getProperty("initnudge") != null) { String[] n = System.getProperty("initnudge").split(",");
            ((org.firstinspires.ftc.teamcode.pedro.CorrectedLocalizer) Constants.simFollower.localizer).shift(Double.parseDouble(n[0]), Double.parseDouble(n[1])); }
        Field rf = BioBuzzAuto.class.getDeclaredField("robot"); rf.setAccessible(true); Robot robot = (Robot) rf.get(op);
        Follower f = Constants.simFollower;
        // optional 6th arg "camera": POLLEN camera on, with fake loose balls (red side, rotated for blue)
        int grabbed = 0; boolean cam = a.length > 5 && a[5].equals("camera"); boolean[] knocked = {false};
        cam = false; // the POLLEN camera was removed from the robot
        if (cam) {
            double[][] red = a.length > 6 && a[6].equals("mid4") ? new double[][] {{58.5, 98}, {58.5, 84}, {58.5, 62}, {58.5, 46}}
                    : a.length > 6 && a[6].equals("mid6")
                    ? new double[][] {{58.5, 112}, {58.5, 98}, {58.5, 84}, {58.5, 62}, {58.5, 46}, {58.5, 32}}   // a full lane
                    : new double[][] {{58.5, 62}};   // in the middle lane (a ball knocked off the alliance FLOWER is added at its backout)
            for (double[] b : red) { Pose q = side.equals("RED") ? new Pose(b[0], b[1], 0) : new Pose(144 - b[0], 144 - b[1], 0);
                INIT_BALLS.append(String.format("[0,\"ball\",%.1f,%.1f],", q.x(), q.y()));
                org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.fakeBalls.add(new double[]{q.x(), q.y()}); }
            Field ff = BioBuzzAuto.class.getDeclaredField("follower"); ff.setAccessible(true);
            com.pedropathing.follower.Follower fol = (com.pedropathing.follower.Follower) ff.get(op);
            org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.pose = fol::pose;
        }
        // Real POLLEN: 4 preloaded; each FLOWER / the GARDEN holds 4. -Dshort=AF:1,GDN:2 = the first take of that pickup
        // misses that many (they stay put, a retry can get them); -Dmid=N = POLLEN found in the middle lane (camera off).
        // -Dpreload=0: none loaded (PATHS ONLY and SHOOTING OFF say "load no POLLEN")
        org.firstinspires.ftc.teamcode.subsystems.intake.Intake in = robot.intake; in.balls = Integer.getInteger("preload", 4);
        Map<String, Integer> field = new HashMap<>(), hidden = new HashMap<>(), takes = new HashMap<>();
        Map<String, String> label = new HashMap<>(); label.put("ALLIANCE_FLOWER_INTAKE", "AF"); label.put("SCORING_FLOWER_INTAKE", "SF"); label.put("GARDEN_INTAKE", "GDN");
        if (!cam) label.put("MIDDLE_DOWN", "MID");
        for (String k : new String[]{"AF", "SF", "GDN"}) { field.put(k, 4); hidden.put(k, 0); takes.put(k, 0); }
        field.put("MID", Integer.parseInt(System.getProperty("mid", "0"))); hidden.put("MID", 0); takes.put("MID", 0);
        if (System.getProperty("short") != null) for (String kv : System.getProperty("short").split(",")) hidden.put(kv.split(":")[0], Integer.parseInt(kv.split(":")[1]));
        if (cam) field.put("AF", 3); // one falls off onto the floor (a fake ball, below)
        String taking = null; double takeStart = 0; int toCome = 0, came = 0; int fedTrue = 0, fedCounted = 0, countOff = 0, skipped = 0, retries = 0; List<String> volleyLog = new ArrayList<>();
        double endedAt = -1;
        long t0 = simclock.Clock.nanoTime();
        AutoCommands.stepListener = stepQueue::add; boolean volleyFed = true; double[] vWait = new double[3];
        // each volley: {start s, shortest, longest} real distance from the turret pivot to the up CELL while feeding
        List<double[]> shotDist = new ArrayList<>(); Field bfeed = BioBuzzAuto.class.getDeclaredField("blocks"); bfeed.setAccessible(true);
        simclock.Faults.startNanos = t0;
        // G407: loops where a POLLEN was there to take (a pickup, a loose ball in the intake's mouth) with 4 already
        // on board and the intake running; PARK and the load at the end of AUTO (30 s after START, the delay included)
        int over4 = 0; String over4At = ""; Pose atEnd = null; int heldAtEnd = -1;
        if (custom == null) op.start();
        else { // an order that isn't in Routine: build it the way Routine does
            Field cf = BioBuzzAuto.class.getDeclaredField("clock"); cf.setAccessible(true); AutoClock clk = (AutoClock) cf.get(op); clk.start();
            Field pf = BioBuzzAuto.class.getDeclaredField("paths"); pf.setAccessible(true);
            Field ff2 = BioBuzzAuto.class.getDeclaredField("follower"); ff2.setAccessible(true);
            AutoBlocks b = new AutoBlocks((Follower) ff2.get(op), robot, (AutoPaths) pf.get(op), clk);
            Field bf = BioBuzzAuto.class.getDeclaredField("blocks"); bf.setAccessible(true); bf.set(op, b);
            Pickup[] order = new Pickup[custom.length]; for (int i = 0; i < custom.length; i++) order[i] = Pickup.valueOf(custom[i]);
            double[] last = System.getProperty("last") == null ? null : Arrays.stream(System.getProperty("last").split(",")).mapToDouble(Double::parseDouble).toArray();
            double[] parkN = System.getProperty("park") == null ? null : Arrays.stream(System.getProperty("park").split(",")).mapToDouble(Double::parseDouble).toArray();
            // -Drest=s1,s2,..: seconds the plan needs after each pickup (both shooting modes); none = no camera grabs or retries
            double[] rest = System.getProperty("rest") == null ? null : Arrays.stream(System.getProperty("rest").split(",")).mapToDouble(Double::parseDouble).toArray();
            Scheduler.schedule(com.pedropathing.ivy.groups.Groups.sequential(
                AutoCommands.step("start delay", com.pedropathing.ivy.commands.Commands.waitMs(BioBuzzAuto.startDelaySec * 1000)),
                b.plan(last, parkN, rest == null ? null : new double[][] {rest, rest}, order)));
        }
        String bump = System.getProperty("bump"); boolean bumped = false;
        StringBuilder rec = new StringBuilder(), recSteps = new StringBuilder(), recEv = new StringBuilder(); int loopN = 0;
        String last = ""; List<String> tl = new ArrayList<>(); double doneAt = -1;
        HiveSide check = new HiveSide(robot.tracker); int badLoops = 0, shootLoops = 0, untracked = 0; double worst = 0, aimWorst = 0;
        // -Dshooter=real: the turret swings to the up CELL from where the robot is, the flywheel spins for the real distance
        org.firstinspires.ftc.teamcode.subsystems.turret.Turret.desiredDeg = () -> check.turretAngleFrom(f.pose());
        org.firstinspires.ftc.teamcode.subsystems.turret.Turret.distanceIn = () -> { double[] aim = robot.tracker.aimPoint(); return Math.hypot(aim[0] - f.pose().x(), aim[1] - f.pose().y()); };
        double wallMax = 0; String wallAt = "";
        double passGap = 1e9; String passAt = "";
        double otherSide = -1e9; String otherSideAt = ""; // G402: farthest any part of the robot gets past the middle (x 72)
        // G409: no catching what a TIPPED HIVE drops until it hits something else: soonest the robot is under our half
        // of the HIVE frame (HiveSide) with the intake running after a tip
        double tipAt = -1, underAfterTip = 1e9; int simFails = 0; String underAt = ""; Object raised0 = robot.tracker.raisedCell();
        double swingGap = 1e9, flowerTurn = 0, flowerFront = 1e9, flowerDrop = 1e9; int swingNear = 0; String swingAt = "", flowerTurnAt = ""; Map<String, Double> cat = new LinkedHashMap<>();
        for (String k : new String[]{"drive", "turn", "pickup", "count", "shoot", "wait"}) cat.put(k, 0.0);
        // "shoot" (a volley's step, until the next step) split: waiting for the turret, the flywheel (or hood), anything
        // else; feeding; after the volley, standing (driving on after it counts as "drive")
        Map<String, Double> shot = new LinkedHashMap<>(); for (String k : new String[]{"turret", "flywheel", "other", "feed", "after"}) shot.put(k, 0.0);
        // PATHS ONLY "Pause at each point": every path driven should end in a pause that holds the path's end. Per pause:
        // the point and Pedro's pose the PAUSED telemetry shows at its end, the real pose, how long it lasted
        com.pedropathing.paths.Path lastPath = null; int pathsStarted = 0, pauses = 0; double pauseFrom = -1, pauseWorst = 0, pauseWorstDeg = 0,
                pauseWorstReal = 0, pauseShortest = 1e9, pausePush = 0, pinnedPausedFrom = -1; String pauseLast = "", pauseWorstAt = ""; Pose pauseReal = null;
        java.util.regex.Pattern pausePat = java.util.regex.Pattern.compile(
                "after (.*) \\| point \\(([-\\d.]+), ([-\\d.]+), ([-\\d.]+) deg\\) \\| Pedro \\(([-\\d.]+), ([-\\d.]+), ([-\\d.]+) deg\\), ([-\\d.]+) in\\., ([-\\d.]+) deg off");
        while (true) {
            double t = (simclock.Clock.nanoTime()-t0)/1e9; if (t > limit) break;
            if (bump != null && !bumped && t >= Double.parseDouble(bump.split(",")[0])) { bumped = true; // pushed by another robot
                SimLoc sl = SIMLOC;
                sl.pose = new Pose(sl.pose.x() + Double.parseDouble(bump.split(",")[1]), sl.pose.y() + Double.parseDouble(bump.split(",")[2]), sl.pose.heading() + Math.toRadians(bump.split(",").length > 3 ? Double.parseDouble(bump.split(",")[3]) : 0));
                tl.add(String.format("   ** %5.2fs BUMPED by (%s) to (%.1f, %.1f)", t, bump.substring(bump.indexOf(',') + 1), sl.pose.x(), sl.pose.y()));
                recEv.append(String.format("[%.2f,\"bump\",%.1f,%.1f],", t, sl.pose.x(), sl.pose.y())); }
            op.loop();
            if (vdrive.enabled()) { double bb = vdrive.boost(); SimLoc.boostMin = Math.min(SimLoc.boostMin, bb); SimLoc.boostMax = Math.max(SimLoc.boostMax, bb); }
            Pose p = SIMLOC.pose; // the real pose (the localizer can report NaN: -Dfault=nanpose)
            if (Double.isNaN(p.x()) || Double.isNaN(f.pose().x()) && !simclock.Faults.on("nanpose")) {
                System.out.printf("Error: NaN pose at %.2fs in %s (real %s, follower %s)%n", t, AutoCommands.currentStep, p, f.pose()); System.exit(1); }
            if (atEnd == null && t >= 30.0) { atEnd = p; heldAtEnd = in.balls; }
            { // pauses (above)
                com.pedropathing.paths.Path cp = f.following() ? f.currentPath() : null;
                if (cp != null && cp != lastPath) { lastPath = cp; pathsStarted++; }
                String pi = AutoCommands.pauseInfo;
                if (!pi.isEmpty()) { if (pauseFrom < 0) { pauseFrom = t; pauses++; } pauseLast = pi; pauseReal = p;
                    // held in place by something (-Dfault=pin): how hard does the pause keep driving into it, once the
                    // stall guard (STALL_MS) has had time to see it?
                    if (!simclock.Faults.on("pin")) pinnedPausedFrom = -1;
                    else if (pinnedPausedFrom < 0) pinnedPausedFrom = t;
                    else if (t - pinnedPausedFrom > AutoCommands.STALL_MS / 1000 + 0.1)
                        pausePush = Math.max(pausePush, Math.hypot(SIMLOC.d.p.forward(), SIMLOC.d.p.strafe())); }
                else if (pauseFrom >= 0) {
                    pinnedPausedFrom = -1;
                    java.util.regex.Matcher m = pausePat.matcher(pauseLast);
                    if (m.find()) {
                        double px = Double.parseDouble(m.group(2)), py = Double.parseDouble(m.group(3)), miss = Double.parseDouble(m.group(8)),
                                off = Math.abs(Double.parseDouble(m.group(9))), real = Math.hypot(pauseReal.x() - px, pauseReal.y() - py);
                        if (miss > pauseWorst) { pauseWorst = miss; pauseWorstAt = String.format("%s (%.1f, %.1f)", m.group(1), px, py); }
                        pauseWorstDeg = Math.max(pauseWorstDeg, off); pauseWorstReal = Math.max(pauseWorstReal, real);
                        pauseShortest = Math.min(pauseShortest, t - pauseFrom);
                        tl.add(String.format("   || %5.2fs paused %.2f s after %s: point (%s, %s, %s deg), Pedro %.1f in. / %.0f deg off, real %.1f in. off",
                                pauseFrom, t - pauseFrom, m.group(1), m.group(2), m.group(3), m.group(4), miss, off, real));
                    } else tl.add(String.format("   || %5.2fs PAUSED line not understood: %s", pauseFrom, pauseLast));
                    pauseFrom = -1;
                }
            }
            { // geometry: the dropdown's swing, turning at a FLOWER, how close the front gets to a FLOWER's wall
                org.firstinspires.ftc.teamcode.subsystems.intake.Dropdown dd = robot.dropdown;
                double fromDown = dd.upness() * RobotShape.DROPDOWN_TRAVEL_DEG;
                SimLoc.dropdownReach = RobotShape.dropdownReach(fromDown);
                if (dd.moving()) {
                    double gap = RobotShape.pointsWallGap(p, SimLoc.dropdownReach, RobotShape.DROPDOWN_HALF_WIDTH);
                    if (gap < swingGap) { swingGap = gap; swingAt = String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, p.x(), p.y(), Math.toDegrees(p.heading())); }
                    if (gap < AutoBlocks.DROPDOWN_WALL_CLEAR) swingNear++;
                }
                { // passing a FLOWER (not taking it): how close does the footprint come to a FLOWER (RobotShape.FLOWER_DEPTH / HALF_WIDTH)?
                    double c = Math.cos(p.heading()), sn = Math.sin(p.heading());
                    double[][] FL = {{0, FieldPoses.ALLIANCE_FLOWER_GRAB.y()}, {FieldPoses.SCORING_FLOWER_GRAB.x(), 144}, {144, 144 - FieldPoses.ALLIANCE_FLOWER_GRAB.y()}, {144 - FieldPoses.SCORING_FLOWER_GRAB.x(), 0}};
                    for (double[] fl : FL) {
                        boolean onSide = fl[0] == 0 || fl[0] == 144;
                        double bx0 = onSide ? (fl[0] == 0 ? 0 : 144 - RobotShape.FLOWER_DEPTH) : fl[0] - RobotShape.FLOWER_HALF_WIDTH, bx1 = onSide ? (fl[0] == 0 ? RobotShape.FLOWER_DEPTH : 144) : fl[0] + RobotShape.FLOWER_HALF_WIDTH;
                        double by0 = onSide ? fl[1] - RobotShape.FLOWER_HALF_WIDTH : (fl[1] == 0 ? 0 : 144 - RobotShape.FLOWER_DEPTH), by1 = onSide ? fl[1] + RobotShape.FLOWER_HALF_WIDTH : (fl[1] == 0 ? RobotShape.FLOWER_DEPTH : 144);
                        boolean takingIt = Math.abs(onSide ? p.y() - fl[1] : p.x() - fl[0]) < 3
                                && Math.toDegrees(Math.abs(com.pedropathing.utils.Angle.normalizeSigned(p.heading() - (onSide ? (fl[0] == 0 ? Math.PI : 0) : (fl[1] == 144 ? Math.PI / 2 : -Math.PI / 2))))) < 8;
                        if (takingIt) continue;
                        for (double fa = -RobotShape.BACK; fa <= RobotShape.FRONT + 1e-9; fa += (RobotShape.FRONT + RobotShape.BACK) / 8)
                            for (double la = -RobotShape.RIGHT; la <= RobotShape.LEFT + 1e-9; la += (RobotShape.LEFT + RobotShape.RIGHT) / 6) {
                                if (fa > -RobotShape.BACK + 0.01 && fa < RobotShape.FRONT - 0.01 && la > -RobotShape.RIGHT + 0.01 && la < RobotShape.LEFT - 0.01) continue; // edges only
                                double x = p.x() + fa * c - la * sn, y = p.y() + fa * sn + la * c;
                                double gx = Math.max(0, Math.max(bx0 - x, x - bx1)), gy = Math.max(0, Math.max(by0 - y, y - by1));
                                double g = Math.hypot(gx, gy);
                                if (g < passGap) { passGap = g; passAt = String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, p.x(), p.y(), Math.toDegrees(p.heading())); }
                            }
                    }
                }
                // (a TIP the camera saw not happen puts the old CELL back: that isn't a TIP, nothing falls out)
                if (robot.tracker.raisedCell() != raised0) { raised0 = robot.tracker.raisedCell(); if (robot.tracker.failedTips() == simFails) tipAt = t; simFails = robot.tracker.failedTips(); }
                if (tipAt >= 0 && t - tipAt < underAfterTip && robot.intake.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.INTAKE) {
                    double c = Math.cos(p.heading()), sn = Math.sin(p.heading());
                    for (double[] q : footprint(SimLoc.dropdownReach)) {
                        double x = p.x() + q[0] * c - q[1] * sn, y = p.y() + q[0] * sn + q[1] * c;
                        if (!side.equals("RED")) { x = 144 - x; y = 144 - y; }
                        if (x > 72 - HiveSide.FRAME_HALF_X && x < 72 && Math.abs(y - 72) < HiveSide.FRAME_HALF_Y) {
                            underAfterTip = t - tipAt; underAt = String.format("%s (%.1f, %.1f)", AutoCommands.currentStep, p.x(), p.y()); break; }
                    }
                }
                { // G402: our side is x < 72 (red; blue mirrored). Corners and the dropdown's tips.
                    double c = Math.cos(p.heading()), sn = Math.sin(p.heading());
                    for (double[] q : footprint(SimLoc.dropdownReach)) {
                        double x = p.x() + q[0] * c - q[1] * sn, over = side.equals("RED") ? x - 72 : 72 - x;
                        if (over > otherSide) { otherSide = over; otherSideAt = String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, p.x(), p.y(), Math.toDegrees(p.heading())); }
                    }
                }
                double[] hold = RobotShape.flowerHold(p.x(), p.y());
                if (hold != null && hold[0] >= 1) { // close enough that turning would sweep a corner or the dropdown into it
                    double off = Math.toDegrees(Math.abs(com.pedropathing.utils.Angle.normalizeSigned(p.heading() - hold[1])));
                    if (off > flowerTurn) { flowerTurn = off; flowerTurnAt = String.format("%s (%.1f, %.1f, %.0f deg)", AutoCommands.currentStep, p.x(), p.y(), Math.toDegrees(p.heading())); }
                }
                if (RobotShape.inFlowerZone(p)) {
                    flowerFront = Math.min(flowerFront, RobotShape.pointsWallGap(p, RobotShape.FRONT, 6.7));
                    if (dd.down()) flowerDrop = Math.min(flowerDrop, RobotShape.pointsWallGap(p, SimLoc.dropdownReach, RobotShape.DROPDOWN_HALF_WIDTH));
                }
            }
            // every step label set since the last loop, in order (several can start in one loop)
            List<String> fresh = new ArrayList<>(stepQueue); stepQueue.clear();
            for (String cur : fresh) {
                if (cur.equals(last)) continue;
                // a note added to the step that is running ("shoot 4 ... (from 36.0 in.)", "(fed anyway: ...)"): not a new step
                if (!last.isEmpty() && cur.startsWith(last + " (")) { tl.add(String.format("%5.2fs    %s", t, cur.substring(last.length() + 1))); continue; }
                if (taking != null) { // pickup over: the rest roll in if there's room
                    while (came < toCome && in.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.INTAKE && in.balls < 4) { in.balls++; came++; field.put(taking, field.get(taking) - 1); }
                    tl.add(String.format("   ## %5.2fs %s take %d gave %d (robot holds %d)", t, taking, takes.get(taking), came, in.balls)); taking = null; }
                if (label.containsKey(cur)) {
                    taking = label.get(cur); takeStart = t; came = 0; endedAt = -1; takes.put(taking, takes.get(taking) + 1);
                    toCome = Math.max(0, field.get(taking) - (takes.get(taking) == 1 ? hidden.get(taking) : 0)); }
                if (cur.startsWith("short: take it again")) retries++;
                if (cur.startsWith("skip volley") || cur.startsWith("empty: no volley")) { skipped++; volleyLog.add(String.format("%.1fs skipped (robot really held %d)", t, in.balls)); }
                if (cur.startsWith("shoot ") && !cur.endsWith("(re-planned)") && !cur.endsWith("(STALLED)")) {
                    int n = Integer.parseInt(cur.split(" ")[1]); fedCounted += n; fedTrue += in.balls; if (n != in.balls) countOff++;
                    volleyLog.add(String.format("%.1fs counted %d, really %d", t, n, in.balls)); volleyFed = false; vWait[0] = vWait[1] = vWait[2] = 0;
                    shotDist.add(new double[] {t, 1e9, -1e9, 0, 0}); }
                recSteps.append(String.format("[%.2f,\"%s\",\"%s\"],", t, cur.replace("\"", "'"), robot.tracker.raisedCell()));
                last = cur;
                if (cam && last.equals("ALLIANCE_FLOWER_INTAKE") && !knocked[0]) { knocked[0] = true; // a ball falls off the FLOWER
                    Pose q = side.equals("RED") ? new Pose(10, 36, 0) : new Pose(134, 108, 0);
                    org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.fakeBalls.add(new double[]{q.x(), q.y()});
                    tl.add(String.format("   -- %5.2fs a POLLEN falls off the alliance FLOWER onto (%.0f, %.0f)", t, q.x(), q.y()));
                    recEv.append(String.format("[%.2f,\"knock\",%.1f,%.1f],", t, q.x(), q.y())); }
                tl.add(String.format("%5.2fs  %-36s (%.1f, %.1f, %.0f deg)  raised=%s", t, last, p.x(), p.y(), Math.toDegrees(p.heading()), robot.tracker.raisedCell()));
            }
            // balls coming in during a pickup: the i-th of n comes in at (i/n) x 95% of the pickup drive; any left
            // come in 0.08 s apart once it stops
            if (taking != null && !f.following() && endedAt < 0) endedAt = t;
            if (taking != null && came < toCome && in.balls >= 4 && in.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.INTAKE
                    && (f.following() && t > takeStart + 0.1 ? f.completion() >= 0.95 * (came + 1) / toCome : endedAt >= 0 && t >= endedAt + 0.08 * (came + 1))) {
                if (over4++ == 0) over4At = String.format("%.2fs %s (%.1f, %.1f)", t, taking, p.x(), p.y()); }
            if (taking != null) while (came < toCome && in.balls < 4 && in.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.INTAKE
                    && (f.following() && t > takeStart + 0.1 ? f.completion() >= 0.95 * (came + 1) / toCome : endedAt >= 0 && t >= endedAt + 0.08 * (came + 1))) {
                in.balls++; came++; field.put(taking, field.get(taking) - 1); }
            in.simStep(0.02);
            if (last.equals("done") && doneAt < 0) { doneAt = t; }
            if (System.getProperty("trace") != null && t >= Double.parseDouble(System.getProperty("trace").split(",")[0]) && t <= Double.parseDouble(System.getProperty("trace").split(",")[1]) && Math.round(t * 50) % 5 == 0) {
                Pose cp = null; try { cp = f.closestPose(); } catch (Exception e) {}
                java.lang.reflect.Field fa = Aim.class.getDeclaredField("aiming"); fa.setAccessible(true);
                java.lang.reflect.Field fr = Aim.class.getDeclaredField("releasedAt"); fr.setAccessible(true);
                tl.add(String.format("      %5.2fs (%.1f, %.1f) h=%.0f target=%s aiming=%s rel=%.2f v=%.0f %s", t, p.x(), p.y(), Math.toDegrees(p.heading()),
                    cp == null ? "-" : String.format("%.0f", Math.toDegrees(cp.heading())), fa.get(null), fr.getDouble(null), f.velocity().toVector2D().magnitude(), robot.intake.mode())
                    + String.format(" turret %.0f->%.0f fly %.0f/%.0f", robot.turret.angle, check.turretAngleFrom(p), robot.flywheel.rpm, robot.flywheel.targetRpm())); }
            if (doneAt < 0) {
                String k = last.startsWith("line up") || last.startsWith("face HIVE") || last.startsWith("turn back") || last.startsWith("pushed") ? "turn"
                        : last.startsWith("shoot") ? "shoot" : last.startsWith("count check") ? "count"
                        : last.contains("INTAKE") || last.startsWith("MIDDLE") || last.startsWith("camera") ? "pickup"
                        : last.startsWith("start delay") || last.startsWith("hold") || last.startsWith("pause") || last.startsWith("brake") || last.startsWith("tip check") ? "wait" : "drive";
                if (k.equals("shoot")) {
                    String w;
                    if (robot.intake.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.FEED) { w = "feed";
                        if (!volleyFed && !volleyLog.isEmpty()) { int li = volleyLog.size() - 1; // what this volley waited for
                            volleyLog.set(li, volleyLog.get(li) + String.format(" (waited turret %.2f, flywheel %.2f, other %.2f)", vWait[0], vWait[1], vWait[2])); }
                        volleyFed = true; }
                    else if (!volleyFed) { int wi = !robot.turret.isOnTarget() ? 0 : !robot.flywheel.isReady() ? 1 : 2; vWait[wi] += 0.02; w = new String[]{"turret", "flywheel", "other"}[wi]; }
                    else w = f.velocity().toVector2D().magnitude() > 3 ? null : "after";
                    if (w == null) k = "drive"; else shot.merge(w, 0.02, Double::sum);
                }
                cat.merge(k, 0.02, Double::sum);
                double c = Math.cos(p.heading()), sn = Math.sin(p.heading());
                for (int cx = -1; cx <= 1; cx += 2) for (int cy = -1; cy <= 1; cy += 2) {
                    double x = p.x() + cx * 8 * c - cy * 8 * sn, y = p.y() + cx * 8 * sn + cy * 8 * c;
                    double pen = Math.max(Math.max(-x, x - 144), Math.max(-y, y - 144));
                    if (pen > wallMax) { wallMax = pen; wallAt = String.format("%.1fs %s (%.1f, %.1f, %.0f deg)", t, last, p.x(), p.y(), Math.toDegrees(p.heading())); }
                }
            }
            if (cam && robot.intake.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.INTAKE) {
                java.util.Iterator<double[]> it = org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.fakeBalls.iterator();
                while (it.hasNext()) { double[] b = it.next(); double dx = b[0] - p.x(), dy = b[1] - p.y(), c = Math.cos(p.heading()), sn = Math.sin(p.heading());
                    double fwd = dx * c + dy * sn, lf = -dx * sn + dy * c;
                    if (fwd > -4 && fwd < 10 && Math.abs(lf) < 7 && in.balls >= 4 && over4++ == 0) over4At = String.format("%.2fs loose ball (%.1f, %.1f)", t, b[0], b[1]);
                    if (fwd > -4 && fwd < 10 && Math.abs(lf) < 7 && in.balls < 4) { it.remove(); grabbed++; in.balls++; tl.add(String.format("   ++ %5.2fs picked up a loose ball at (%.1f, %.1f)", t, b[0], b[1]));
                        recEv.append(String.format("[%.2f,\"pick\",%.1f,%.1f],", t, b[0], b[1])); } }
            }
            if (robot.intake.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.FEED && !shotDist.isEmpty()) {
                double[] aim = robot.tracker.aimPoint(), sd = shotDist.get(shotDist.size() - 1); double hh = p.heading();
                double px = p.x() + org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_X * Math.cos(hh) - org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_Y * Math.sin(hh);
                double py = p.y() + org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_X * Math.sin(hh) + org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_Y * Math.cos(hh);
                double dd = Math.hypot(aim[0] - px, aim[1] - py); sd[1] = Math.min(sd[1], dd); sd[2] = Math.max(sd[2], dd);
                AutoBlocks ab = (AutoBlocks) bfeed.get(op); // a tuned-spot volley (AutoBlocks.SPOT_EXACT): its guard was on
                if (ab != null && ab.atTunedSpot()) sd[3] = 1; if (ab != null && ab.tunedSpotGaveUp()) sd[4] = 1; }
            if (robot.intake.mode() == org.firstinspires.ftc.teamcode.subsystems.intake.Intake.Mode.FEED) { shootLoops++; worst = Math.max(worst, Math.abs(check.turretAngleFrom(p)));
                // where the turret really points vs the up CELL (-Dshooter=real), and feeding while not tracking it
                if (!robot.turret.tracking) untracked++;
                if (org.firstinspires.ftc.teamcode.subsystems.turret.Turret.REAL) aimWorst = Math.max(aimWorst, Math.abs(check.turretAngleFrom(p) - robot.turret.angle));
                if (!check.canShootFrom(p)) { badLoops++; if (a.length > 4 && a[4].equals("x")) tl.add(String.format("   !! %5.2fs %s at (%.1f, %.1f, %.0f deg) turret %.0f deg, side ok %b, raised %s",
                    t, last, p.x(), p.y(), Math.toDegrees(p.heading()), check.turretAngleFrom(p), check.onRaisedSide(p), robot.tracker.raisedCell())); } }
            // frame: t, x, y, heading, intake mode, then (for the video, render.py) dropdown up 0-1, turret deg (the up
            // CELL, within its travel), POLLEN on board, raised CELL; -Drecordevery=1 records every loop (default 5)
            if (loopN++ % Integer.getInteger("recordevery", 5) == 0 && (doneAt < 0 || t <= doneAt + 0.5))
                rec.append(String.format("[%.2f,%.2f,%.2f,%.1f,%d,%.2f,%.1f,%d,\"%s\"],", t, p.x(), p.y(), Math.toDegrees(p.heading()), robot.intake.mode().ordinal(),
                        robot.dropdown.upness(), Math.max(org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.MIN_ANGLE_DEG,
                                Math.min(org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.MAX_ANGLE_DEG, org.firstinspires.ftc.teamcode.subsystems.turret.Turret.desiredDeg.getAsDouble())),
                        in.balls, robot.tracker.raisedCell()));
            // a match ends at 30 s; PATHS ONLY runs with the Driver Station's 30 s timer off, Pedro holding the last point
            if (doneAt > 0 && t > (AutoBlocks.PATHS_ONLY ? doneAt + 3.0 : Math.max(doneAt + 0.3, 30.0))) break;
            simclock.Clock.advanceMs(20);
        }
        op.stop();
        Pose end = f.pose(); Pose park = new AutoPaths(side.equals("RED") ? org.firstinspires.ftc.teamcode.Alliance.RED : org.firstinspires.ftc.teamcode.Alliance.BLUE, f).pose(FieldPoses.PARK);
        Field apf = BioBuzzAuto.class.getDeclaredField("paths"); apf.setAccessible(true); int rr = ((AutoPaths) apf.get(op)).reroutes;
        if (rr > 0) System.out.println("re-planned legs: " + rr);
        Field bf2 = BioBuzzAuto.class.getDeclaredField("blocks"); bf2.setAccessible(true);
        System.out.println("hive: " + ((AutoBlocks) bf2.get(op)).hive().status() + " | refills=" + ((AutoBlocks) bf2.get(op)).refills()
            + " | expected tips=" + robot.tracker.expectedTips() + " | holds=" + tl.stream().filter(x -> x.contains("hold: up CELL")).count());
        System.out.printf("%-4s %-13s moving-shots=%-5s finished=%s at %.1fs  volleys=%d  dropdown=%d  distToPark=%.1f in  matchStatePose=%s%n",
            side, custom == null ? a[1] : String.join(">", custom), AutoBlocks.SHOOT_WHILE_DRIVING, doneAt > 0, doneAt, robot.intake.feeds, robot.dropdown.deploys, end.distance(park),
            org.firstinspires.ftc.teamcode.MatchState.pose != null);
        System.out.printf("POLLEN: %s count | shot %d, counted %d, volleys miscounted %d, skipped %d, retries %d | %s%n",
            cam ? "camera" : "planned",
            fedTrue, fedCounted, countOff, skipped, retries, String.join("; ", volleyLog));
        if (cam) System.out.printf("camera: loose balls picked up=%d, left on field=%d%n", grabbed, org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker.fakeBalls.size());
        System.out.printf("feeding loops=%d  off-side-or-out-of-reach=%d  widest turret angle=%.0f deg  shot boosts=%d%n", shootLoops, badLoops, worst, robot.flywheel.boosts);
        System.out.printf("turret while feeding: not tracking=%d loops  worst off the CELL=%.1f deg (-Dshooter=real)%n", untracked, aimWorst);
        { StringBuilder sb = new StringBuilder(); for (double[] sd : shotDist) sb.append(sb.length() == 0 ? "" : " | ")
            .append(sd[1] > 1e8 ? String.format("%.1fs not fed", sd[0]) : String.format("%.1fs %.2f-%.2f in", sd[0], sd[1], sd[2]))
            .append(sd[4] > 0 ? " (tuned spot, gave up)" : sd[3] > 0 ? " (tuned spot)" : "");
          System.out.println("shot from (turret pivot to the up CELL, real, while feeding): " + (sb.length() == 0 ? "-" : sb));
          // the two tuned spots by FieldPoses alone: the turret pivot to the near / far CELL, with the real tracker's aim points
          org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker ht = new org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker(org.firstinspires.ftc.teamcode.Alliance.RED);
          double[] near = ht.aimPoint(); ht.setRaisedCell(org.firstinspires.ftc.teamcode.subsystems.turret.HiveTracker.Cell.SCORING); double[] far = ht.aimPoint();
          double ox = org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants.TURRET_OFFSET_X; Pose ns = FieldPoses.TUNED_SHOT, fs = FieldPoses.FAR_TUNED_SHOT;
          System.out.printf("tuned spots by geometry: near %.3f in, far %.3f in (TUNED_SHOT_DISTANCE_IN %.1f)%n",
              Math.hypot(near[0] - (ns.x() + ox * Math.cos(ns.heading())), near[1] - (ns.y() + ox * Math.sin(ns.heading()))),
              Math.hypot(far[0] - (fs.x() + ox * Math.cos(fs.heading())), far[1] - (fs.y() + ox * Math.sin(fs.heading()))), FieldPoses.TUNED_SHOT_DISTANCE_IN); }
        if (!Double.isNaN(SimLoc.BATT)) System.out.printf("battery: %.2f V at rest, lowest under load %.2f V | drive boost %s%n", SimLoc.BATT, SimLoc.voltsMin,
            vdrive.enabled() ? String.format("on, %.3f-%.3f", SimLoc.boostMin, SimLoc.boostMax) : "off");
        if (((AutoBlocks) bf2.get(op)).countText().startsWith("by the plan:")) System.out.println("count: " + ((AutoBlocks) bf2.get(op)).countText());
        StringBuilder cs = new StringBuilder(); for (Map.Entry<String, Double> e : cat.entrySet()) cs.append(String.format("%s=%.1f ", e.getKey(), e.getValue()));
        cs.append("(shoot: "); for (Map.Entry<String, Double> e : shot.entrySet()) cs.append(String.format("%s=%.2f ", e.getKey(), e.getValue())); cs.append(") ");
        System.out.printf("time: %s| wall hit %.0f in/s at %s%n", cs, SimLoc.impact, SimLoc.impactAt);
        System.out.printf("geometry: dropdown swings near a wall=%d (closest %.1f in at %s) | widest turn at a FLOWER %.0f deg (%s) | at a FLOWER: front %.1f in, dropdown %.1f in from its wall | passing a FLOWER: %.1f in (%s)%n",
            swingNear, swingGap > 1e8 ? -1 : swingGap, swingAt, flowerTurn, flowerTurnAt, flowerFront > 1e8 ? -1 : flowerFront, flowerDrop > 1e8 ? -1 : flowerDrop, passGap > 1e8 ? -1 : passGap, passAt);
        { // PARK (10.5): any part of the robot in our LOADING ZONE; how deep its deepest point is (negative: outside)
            double c = Math.cos(end.heading()), sn = Math.sin(end.heading()), deepest = -1e9;
            for (double[] q : footprint(SimLoc.dropdownReach)) {
                double x = end.x() + q[0] * c - q[1] * sn, y = end.y() + q[0] * sn + q[1] * c;
                if (!side.equals("RED")) { x = 144 - x; y = 144 - y; }
                deepest = Math.max(deepest, Math.min(FieldPoses.LOADING_ZONE_DEPTH - x, Math.min(y - FieldPoses.LOADING_ZONE_Y0, FieldPoses.LOADING_ZONE_Y1 - y)));
            }
            // the same at the end of AUTO, 30 s after START (none: the run ended sooner, it was parked by then)
            Pose e30 = atEnd != null ? atEnd : end; double deep30 = -1e9; c = Math.cos(e30.heading()); sn = Math.sin(e30.heading());
            for (double[] q : footprint(SimLoc.dropdownReach)) {
                double x = e30.x() + q[0] * c - q[1] * sn, y = e30.y() + q[0] * sn + q[1] * c;
                if (!side.equals("RED")) { x = 144 - x; y = 144 - y; }
                deep30 = Math.max(deep30, Math.min(FieldPoses.LOADING_ZONE_DEPTH - x, Math.min(y - FieldPoses.LOADING_ZONE_Y0, FieldPoses.LOADING_ZONE_Y1 - y)));
            }
            System.out.printf("rules: past the middle %.1f in (%s) | in the LOADING ZONE at the end %.1f in | at 30 s %.1f in | under the HIVE, intake on, %s | G407 offered a 5th=%d%s%n",
                otherSide, otherSideAt, deepest, deep30, underAfterTip > 1e8 ? "never after a tip" : String.format("%.1f s after a tip (%s)", underAfterTip, underAt),
                over4, over4 > 0 ? " (first " + over4At + ")" : "");
            System.out.printf("end: POLLEN on board at 30 s=%d, at the end=%d | faults=%s | localizer NaN reads=%d, NaN drive powers=%d%n",
                heldAtEnd >= 0 ? heldAtEnd : in.balls, in.balls, System.getProperty("fault", "none"), SimLoc.nanReads, SimDrive.nanPowers);
        }
        if (SimLoc.SOLID_FLOWERS) System.out.printf("flowers: solid | hit one at %.0f in/s (%s)%n", SimLoc.flowerImpact, SimLoc.flowerImpactAt.isEmpty() ? "-" : SimLoc.flowerImpactAt);
        if (AutoCommands.PAUSE_AT_END_SEC > 0) {
            long stalls = tl.stream().filter(x -> x.contains("(STALLED)")).count(), replans = tl.stream().filter(x -> x.contains("(re-planned)")).count();
            System.out.printf("pauses: %d after %d paths (%d re-planned) | at the end of a pause: Pedro up to %.1f in. / %.0f deg from its point (%s), real up to %.1f in. | shortest %.2f s of %.1f | stalled legs %d | drive power into what pins it in a pause (after STALL_MS) %.2f%n",
                pauses, pathsStarted - replans, replans, pauseWorst, pauseWorstDeg, pauseWorstAt.isEmpty() ? "-" : pauseWorstAt, pauseWorstReal,
                pauses == 0 ? 0 : pauseShortest, AutoCommands.PAUSE_AT_END_SEC, stalls, pausePush);
        }
        if (a.length > 4 && a[4].equals("x")) tl.forEach(System.out::println);
        if (System.getProperty("record") != null) {
            recEv.insert(0, INIT_BALLS);
            String hv = ((AutoBlocks) bf2.get(op)).hive().status();
            try (java.io.PrintWriter w = new java.io.PrintWriter(System.getProperty("record"))) {
                w.printf("{\"done\":%.2f,\"parked\":%b,\"volleys\":%d,\"hive\":\"%s\",\"replans\":%d,\"frames\":[%s],\"steps\":[%s],\"events\":[%s]}",
                    doneAt, end.distance(park) < 2, robot.intake.feeds, hv, rr, trim(rec), trim(recSteps), trim(recEv));
            }
        }
    }
}
