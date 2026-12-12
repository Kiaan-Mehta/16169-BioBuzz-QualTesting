package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeBallCounter;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeCountConstants;

import java.util.Arrays;
import java.util.Locale;

/**
 * Calibrates the POLLEN count from the roller bed's current ({@link IntakeBallCounter}). Needs only the intake.
 *
 * <ol>
 *   <li>Empty the robot. A: intake on (B: off). Wait for the reading to settle, then X records it as 0 POLLEN.</li>
 *   <li>Feed one POLLEN in by hand, D-pad up to "1", wait, X. Repeat up to 4.</li>
 *   <li>Y: use the recorded values now (until the app restarts). Copy the printed line into IntakeCountConstants.</li>
 * </ol>
 *
 * Check: each level must be clearly above the one before (the counter needs them rising), and the live count must
 * follow as you add and remove balls. Try it with the robot sitting still and while pushing it around: floor contact
 * also loads the rollers, which is why auto keeps the camera as a second opinion.
 */
@TeleOp(name = "Intake Current Test", group = "Test")
public class IntakeCurrentTest extends OpMode {
    /** Seconds of readings averaged for one level. */
    public static double RECORD_SEC = 1.0;

    private Intake intake;
    private final IntakeBallCounter counter = new IntakeBallCounter();
    private final double[] recorded = new double[5];
    private int level = 0;
    private double sum = 0;
    private int samples = 0;
    private long recordUntilNanos = 0;
    private double amps = Double.NaN;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        Arrays.fill(recorded, Double.NaN);
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) intake.intake();
        if (gamepad1.bWasPressed()) intake.stop();
        if (gamepad1.dpadUpWasPressed()) level = Math.min(4, level + 1);
        if (gamepad1.dpadDownWasPressed()) level = Math.max(0, level - 1);
        if (gamepad1.xWasPressed() && intake.mode() == Intake.Mode.INTAKE) {
            sum = 0;
            samples = 0;
            recordUntilNanos = System.nanoTime() + (long) (RECORD_SEC * 1e9);
        }
        if (gamepad1.yWasPressed() && allRecorded()) IntakeCountConstants.AMPS_WITH_BALLS = recorded.clone();

        intake.update();
        boolean intaking = intake.mode() == Intake.Mode.INTAKE && !intake.unjamming();
        amps = intaking ? intake.readCurrentA() : Double.NaN;
        counter.update(intaking, amps, System.nanoTime());
        if (recordUntilNanos > 0 && intaking) {
            sum += amps;
            samples++;
            if (System.nanoTime() >= recordUntilNanos) {
                recorded[level] = sum / Math.max(1, samples);
                recordUntilNanos = 0;
            }
        }

        telemetry.addLine("A intake on, B off, dpad up/down = POLLEN in the robot, X record, Y use");
        telemetry.addData("Intake", intake.mode());
        telemetry.addData("Motor A now / filtered", "%.2f A / %.2f A", amps, counter.filteredAmps());
        telemetry.addData("Recording", recordUntilNanos > 0 ? "..." : "-");
        telemetry.addData("Level", "%d POLLEN", level);
        for (int i = 0; i <= 4; i++)
            telemetry.addData(i + " POLLEN", Double.isNaN(recorded[i]) ? "-" : String.format(Locale.US, "%.2f A", recorded[i]));
        telemetry.addData("Counter", IntakeBallCounter.calibrated() ? counter.count() + " POLLEN" : "not calibrated (Y)");
        if (allRecorded()) {
            StringBuilder sb = new StringBuilder("AMPS_WITH_BALLS = {");
            for (int i = 0; i <= 4; i++) sb.append(String.format(Locale.US, "%s%.2f", i == 0 ? "" : ", ", recorded[i]));
            telemetry.addLine(sb.append("};").toString());
        }
        intake.addTelemetry(telemetry);
    }

    private boolean allRecorded() {
        for (double v : recorded) if (Double.isNaN(v)) return false;
        return true;
    }

    @Override
    public void stop() {
        intake.stop();
        intake.update();
    }
}
