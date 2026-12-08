package com.qualcomm.robotcore.eventloop.opmode;
import com.qualcomm.robotcore.hardware.*; import org.firstinspires.ftc.robotcore.external.Telemetry;
public abstract class OpMode { public HardwareMap hardwareMap = new HardwareMap(); public Telemetry telemetry; public Gamepad gamepad1 = new Gamepad(), gamepad2 = new Gamepad();
 public abstract void init(); public void init_loop(){} public void start(){} public abstract void loop(); public void stop(){} }
