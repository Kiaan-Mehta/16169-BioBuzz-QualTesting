package org.firstinspires.ftc.teamcode.opmodes;
import com.pedropathing.math.Pose; import org.firstinspires.ftc.teamcode.Alliance;
public class BioBuzzTeleOp { public static final String NAME = "BioBuzzTeleOp";
 // the exact expression BioBuzzTeleOp.start() uses, to prove it still compiles
 static Pose fallback(Alliance alliance){ return alliance.fromRed(new Pose(BioBuzzAuto.START_X, BioBuzzAuto.START_Y, Math.toRadians(BioBuzzAuto.START_HEADING))); } }
