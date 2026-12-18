package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Move both turret servos together. Starts at 0.5.
 * GP1: dpad up/down = +/- 0.1, dpad right/left = +/- 0.01, right/left bumper = +/- 0.005
 */
@TeleOp(name = "turret_servo_tuner", group = "Tuning")
public class TurretServoTuner extends LinearOpMode {
    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap);
        double position = 0.5;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
        boolean prevRightBumper = false, prevLeftBumper = false;

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (up && !prevUp) position += 0.1;
            if (down && !prevDown) position -= 0.1;
            if (right && !prevRight) position += 0.01;
            if (left && !prevLeft) position -= 0.01;
            boolean rightBumper = gamepad1.right_bumper, leftBumper = gamepad1.left_bumper;
            if (rightBumper && !prevRightBumper) position += 0.005;
            if (leftBumper && !prevLeftBumper) position -= 0.005;
            position = Math.round(position * 1000) / 1000.0;
            position = Math.max(0, Math.min(1, position));

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;
            prevRightBumper = rightBumper;
            prevLeftBumper = leftBumper;

            turret.setPositionNoLimit(position);
            telemetry.addData("Servo position", "%.3f", position);
            telemetry.addData("Angle", "%.1f deg", turret.getAngle());
            telemetry.addLine("dpad up/down: 0.1    dpad left/right: 0.01    bumpers: 0.005");
            telemetry.update();
        }
    }
}
