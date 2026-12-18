package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Two servos (flowerL and flowerR) that always move together to the same position. */
public class Flower {
    public static final double OPEN = 0.12;
    public static final double CLOSE = 0.69;

    private final Servo left, right;

    public Flower(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, "flowerL");
        right = hardwareMap.get(Servo.class, "flowerR");
    }

    public void setPosition(double position) {
        double clamped = Math.max(0.0, Math.min(1.0, position));
        left.setPosition(clamped);
        right.setPosition(clamped);
    }

    public void setPositions(double leftPosition, double rightPosition) {
        left.setPosition(Math.max(0.0, Math.min(1.0, leftPosition)));
        right.setPosition(Math.max(0.0, Math.min(1.0, rightPosition)));
    }

    public void setLeftReversed(boolean reversed) {
        left.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public void setRightReversed(boolean reversed) {
        right.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }
}
