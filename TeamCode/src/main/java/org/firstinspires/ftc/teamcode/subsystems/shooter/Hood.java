package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.firstinspires.ftc.teamcode.subsystems.shooter.FlywheelConstants.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.AxonServo;

/**
 * The adjustable hood under the flywheel: an Axon Mini turns it around the flywheel axle (48T:80T), which moves
 * where the ball leaves the wheel and so the launch angle. Angles here are shot angles (launch angle above level,
 * see {@link FlywheelConstants#HOOD_STEEP_SHOT_DEG}).
 *
 * Owned and updated by {@link Flywheel}.
 */
public class Hood {
    private final AxonServo servo;
    private double commandedDeg = MAX_SHOT_DEG;
    private double estimatedDeg = commandedDeg;

    public Hood(HardwareMap hardwareMap) {
        servo = new AxonServo(hardwareMap, HOOD_SERVO_NAME, HOOD_FEEDBACK_NAME);
        servo.setPosition(servoPosition(commandedDeg));
    }

    public void setShotAngle(double shotDeg) {
        commandedDeg = Range.clip(shotDeg, MIN_SHOT_DEG, MAX_SHOT_DEG);
        servo.setPosition(servoPosition(commandedDeg));
    }

    /** Advance the slew model (only matters without feedback). Call once per loop. */
    void update(double dt) {
        double maxStep = HOOD_MAX_DEG_PER_SEC * dt;
        estimatedDeg += Range.clip(commandedDeg - estimatedDeg, -maxStep, maxStep);
    }

    /**
     * Best guess of the real shot angle: the feedback wire if wired, calibrated and believable (see
     * HOOD_FEEDBACK_MAX_OFF), else the slew model.
     */
    public double shotAngle() {
        double position = servo.measuredPosition(HOOD_FEEDBACK_VOLTS_AT_ZERO, HOOD_FEEDBACK_VOLTS_AT_ONE);
        if (!believable(position)) return estimatedDeg;
        return HOOD_STEEP_SHOT_DEG - (position - HOOD_SERVO_STEEP) * HOOD_DIRECTION * AxonServo.RANGE_DEG
                / HOOD_GEAR_RATIO;
    }

    private boolean believable(double position) {
        return !Double.isNaN(position) && Math.abs(position - servoPosition(estimatedDeg)) <= HOOD_FEEDBACK_MAX_OFF;
    }

    /** The feedback wire is there but its reading is too far from the model to believe (telemetry). */
    public boolean feedbackIgnored() {
        double position = servo.measuredPosition(HOOD_FEEDBACK_VOLTS_AT_ZERO, HOOD_FEEDBACK_VOLTS_AT_ONE);
        return !Double.isNaN(position) && !believable(position);
    }

    public double commandedShotAngle() {
        return commandedDeg;
    }

    public boolean isReady() {
        return Math.abs(shotAngle() - commandedDeg) < HOOD_READY_TOLERANCE_DEG;
    }

    public double feedbackVolts() {
        return servo.feedbackVolts();
    }

    public boolean hasFeedback() {
        return servo.hasFeedback();
    }

    /** Servo position for a shot angle (same formula as ServoCalibration). */
    public static double servoPosition(double shotDeg) {
        return HOOD_SERVO_STEEP
                + (HOOD_STEEP_SHOT_DEG - shotDeg) * HOOD_GEAR_RATIO / (HOOD_DIRECTION * AxonServo.RANGE_DEG);
    }
}
