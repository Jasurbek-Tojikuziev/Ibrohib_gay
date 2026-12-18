package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Two servos turning one turret together. */
public class Turret {
    // Measured on this robot: 0.670 = 90 deg right, 0.335 = 90 deg left.
    public static final double CENTER_POS = (0.67 + 0.335) / 2;       // 0 degrees
    public static final double POS_PER_DEGREE = (0.67 - 0.335) / 180; // right = positive

    // Cable limits, degrees from straight ahead. Do not widen without checking the wires.
    public static final double MIN_ANGLE = -180.0;  // left
    public static final double MAX_ANGLE = 180.0;   // right

    // Neither servo is ever commanded outside these.
    public static final double SERVO_MIN = 0.1;
    public static final double SERVO_MAX = 0.9;
    // Gap between the two servo targets. 0 = both get the same position.
    public static final double PRELOAD = 0.0;
    // Shifts both servos to trim where the turret points. Positive = right (higher position).
    public static final double BIAS = 0.0;

    // Allowed turret position: the tighter of the cable limits and the servo limits.
    public static final double MIN_POS = Math.max(
            CENTER_POS + MIN_ANGLE * POS_PER_DEGREE, SERVO_MIN + PRELOAD / 2 - BIAS);
    public static final double MAX_POS = Math.min(
            CENTER_POS + MAX_ANGLE * POS_PER_DEGREE, SERVO_MAX - PRELOAD / 2 - BIAS);

    private final ServoImplEx servo1, servo2;
    private double position = CENTER_POS;

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(ServoImplEx.class, "turretServo1");
        servo2 = hardwareMap.get(ServoImplEx.class, "turretServo2");
        servo1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // The two servos run opposite to each other.
        servo1.setDirection(Servo.Direction.REVERSE);
        servo2.setDirection(Servo.Direction.FORWARD);
    }

    public void setPosition(double newPosition) {
        position = Math.max(MIN_POS, Math.min(MAX_POS, newPosition));
        servo1.setPosition(position + BIAS + PRELOAD / 2);
        servo2.setPosition(position + BIAS - PRELOAD / 2);
    }

    /** For the servo tuner only: ignores the cable and servo limits (full 0 to 1). */
    public void setPositionNoLimit(double newPosition) {
        position = Math.max(0.0, Math.min(1.0, newPosition));
        servo1.setPosition(position);
        servo2.setPosition(position);
    }

    /** Turns to an angle, stopping at the limits. Use for manual control. */
    public void setAngle(double degrees) {
        setPosition(CENTER_POS + degrees * POS_PER_DEGREE);
    }

    /**
     * Turns to face a direction. Past 180 both ways around can be within limits, so it takes
     * the one closer to where the turret is now and only swings around after passing a limit.
     * Use for auto-aim.
     */
    public void aimAt(double degrees) {
        double wrapped = Math.IEEEremainder(degrees, 360);   // -180..180
        double best = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, wrapped));
        double bestMove = Double.MAX_VALUE;
        for (double a = wrapped - 360; a <= wrapped + 360; a += 360) {
            double move = Math.abs(a - getAngle());
            if (a >= MIN_ANGLE && a <= MAX_ANGLE && move < bestMove) {
                best = a;
                bestMove = move;
            }
        }
        setAngle(best);
    }

    public double getPosition() {
        return position;
    }

    public double getAngle() {
        return (position - CENTER_POS) / POS_PER_DEGREE;
    }
}
