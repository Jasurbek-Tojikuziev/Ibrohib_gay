package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Move the stopper servo. Starts at 0.
 * GP1: dpad up/down = +/- 0.1, dpad right/left = +/- 0.01
 */
@TeleOp(name = "stopper_tester", group = "Tuning")
public class StopperTester extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo stopper = Shooter.findStopper(hardwareMap);
        double position = 0;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (up && !prevUp) position += 0.1;
            if (down && !prevDown) position -= 0.1;
            if (right && !prevRight) position += 0.01;
            if (left && !prevLeft) position -= 0.01;
            position = Math.max(0, Math.min(1, Math.round(position * 100) / 100.0));

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;

            stopper.setPosition(position);
            telemetry.addData("Sending to", "port %d on %s", stopper.getPortNumber(),
                    stopper.getController().getConnectionInfo());
            telemetry.addData("Stopper position", "%.2f", position);
            telemetry.addData("In code now", "open %.2f   closed %.2f",
                    Shooter.STOP_OPEN, Shooter.STOP_CLOSE);
            telemetry.addLine("dpad up/down: 0.1    dpad left/right: 0.01");
            telemetry.update();
        }
    }
}
