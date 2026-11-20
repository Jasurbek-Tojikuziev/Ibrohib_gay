package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Dual-Axon turret actuator — two servos, 1:1 with the turret, both same direction.
 * Position mode, open-loop. This replaces the old motor + encoder + PIDF actuation:
 * you give it a target angle in degrees and it commands both servos to the matching position.
 *
 * Calibration (measured on the robot, confirmed working):
 *   - center position 0.5  =  0°
 *   - 0.0025556 position per degree, right = increasing position
 *   - right = positive angle  (matches the existing turret convention)
 *
 * Soft limits ±185°.
 */
public class TurretServo {

    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    public static final double CENTER_POS     = 0.5;
    public static final double POS_PER_DEGREE = 0.0025556; // measured: 0.23 / 90°, right = increasing position
    public static final double MIN_ANGLE      = -185.0;
    public static final double MAX_ANGLE      =  185.0;
    // Physical zero calibration (deg). Applied ONLY on RED (blue uses no trim). 0 = no offset.
    public static double RED_CENTER_TRIM_DEG = 0.0;

    // Anti-backlash: the two servos are commanded ± this (deg) so they push against each other,
    // preloading the gear mesh and taking up backlash. 0 disables. Keep small.
    public static double BACKLASH_PRELOAD_DEG = 3.0;

    private double targetAngle   = 0.0;
    private double centerTrimDeg = 0.0;  // active zero trim; set by setAlliance()

    public TurretServo(HardwareMap hw) {
        servo1 = hw.get(ServoImplEx.class, "turretServo1");
        servo2 = hw.get(ServoImplEx.class, "turretServo2");

        // Full Axon pulse window for max travel.
        servo1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo2.setPwmRange(new PwmControl.PwmRange(500, 2500));

        // Both servos rotate the SAME direction → same position value.
        // (If one is mounted mirrored, set servo2.setDirection(Servo.Direction.REVERSE) here.)

        setTargetAngle(0.0); // start centered
    }

    /**
     * Apply the alliance-specific zero trim: RED uses RED_CENTER_TRIM_DEG, BLUE none (for now).
     * Re-commands the current target so the change takes effect immediately.
     */
    public void setAlliance(boolean isRed) {
        centerTrimDeg = isRed ? RED_CENTER_TRIM_DEG : 0.0;
        setTargetAngle(targetAngle);
    }

    /** Convert a turret angle (deg, right = +) to a clamped servo position 0..1, incl. zero trim. */
    public double angleToPosition(double angleDeg) {
        double pos = CENTER_POS + (angleDeg + centerTrimDeg) * POS_PER_DEGREE;
        return Math.max(0.0, Math.min(1.0, pos));
    }

    /** Command a turret angle in degrees (right = +). Clamped to soft limits, then to 0..1. */
    public void setTargetAngle(double angleDeg) {
        targetAngle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, angleDeg));
        double pos = angleToPosition(targetAngle);
        // Anti-backlash: push the two servos slightly apart so they fight and take up the slack.
        double preload = BACKLASH_PRELOAD_DEG * POS_PER_DEGREE;
        servo1.setPosition(Math.max(0.0, Math.min(1.0, pos + preload)));
        servo2.setPosition(Math.max(0.0, Math.min(1.0, pos - preload)));
    }

    public void   returnToCenter()        { setTargetAngle(0.0); }
    public double getTargetAngle()        { return targetAngle; }
    public double getCommandedPosition()  { return angleToPosition(targetAngle); }
    public boolean isCentered()           { return Math.abs(targetAngle) < 1.0; }
}
