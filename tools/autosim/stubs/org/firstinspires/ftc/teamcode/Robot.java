package org.firstinspires.ftc.teamcode;
import com.pedropathing.follower.Follower; import com.qualcomm.robotcore.hardware.HardwareMap; import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.intake.*; import org.firstinspires.ftc.teamcode.subsystems.pollen.PollenTracker;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel; import org.firstinspires.ftc.teamcode.subsystems.turret.*;
public class Robot { public boolean correctPose = true; public final HiveTracker tracker; public final Turret turret = new Turret(); public final Flywheel flywheel = new Flywheel();
 public final Intake intake = new Intake(); public final Dropdown dropdown = new Dropdown(); public final PollenTracker pollen = new PollenTracker();
 public Robot(HardwareMap h, Alliance a, Follower f){ tracker = new HiveTracker(a); } public void update(){ turret.update(); flywheel.update(); } public void addTelemetry(Telemetry t){} public void stop(){} }
