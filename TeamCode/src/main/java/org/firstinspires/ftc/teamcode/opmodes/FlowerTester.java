package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Flower;

/**
 * Move flowerL and flowerR together or one at a time. Nothing is sent to the servos until the
 * first button press.
 *
 * GP1: A = control BOTH, X = control flowerL only, B = control flowerR only,
 *      Y = copy flowerL's position to flowerR,
 *      left trigger = OPEN (0.12) and right trigger = CLOSE (0.69), both servos,
 *      dpad up/down = +/- 0.1, dpad right/left = +/- 0.01 (on the selected servo(s)),
 *      left bumper = reverse flowerL, right bumper = reverse flowerR
 */
@TeleOp(name = "flower_tester", group = "Tuning")
public class FlowerTester extends LinearOpMode {

    private static double clamp(double v) {
        return Math.max(0, Math.min(1, Math.round(v * 100) / 100.0));
    }

    @Override
    public void runOpMode() {
        Flower flower = new Flower(hardwareMap);
        double leftPos = 0.5, rightPos = 0.5;
        boolean controlLeft = true, controlRight = true;
        boolean leftReversed = false, rightReversed = false, started = false;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
        boolean prevA = false, prevX = false, prevB = false, prevY = false;
        boolean prevLB = false, prevRB = false;
        boolean prevOpen = false, prevClose = false;

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean a = gamepad1.a, x = gamepad1.x, b = gamepad1.b, y = gamepad1.y;
            boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
            boolean open = gamepad1.left_trigger > 0.5, close = gamepad1.right_trigger > 0.5;

            boolean pressed = false;
            if (a && !prevA) { controlLeft = true; controlRight = true; }
            if (x && !prevX) { controlLeft = true; controlRight = false; }
            if (b && !prevB) { controlLeft = false; controlRight = true; }

            double delta = 0;
            if (up && !prevUp) delta = 0.1;
            if (down && !prevDown) delta = -0.1;
            if (right && !prevRight) delta = 0.01;
            if (left && !prevLeft) delta = -0.01;
            if (delta != 0) {
                if (controlLeft) leftPos = clamp(leftPos + delta);
                if (controlRight) rightPos = clamp(rightPos + delta);
                pressed = true;
            }

            if (y && !prevY) { rightPos = leftPos; pressed = true; }
            if (open && !prevOpen) { leftPos = Flower.OPEN; rightPos = Flower.OPEN; pressed = true; }
            if (close && !prevClose) { leftPos = Flower.CLOSE; rightPos = Flower.CLOSE; pressed = true; }
            if (lb && !prevLB) { leftReversed = !leftReversed; pressed = true; }
            if (rb && !prevRB) { rightReversed = !rightReversed; pressed = true; }

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;
            prevA = a;
            prevX = x;
            prevB = b;
            prevY = y;
            prevLB = lb;
            prevRB = rb;
            prevOpen = open;
            prevClose = close;

            if (pressed) started = true;
            if (started) {
                flower.setLeftReversed(leftReversed);
                flower.setRightReversed(rightReversed);
                flower.setPositions(leftPos, rightPos);
            }

            String selected = controlLeft && controlRight ? "BOTH"
                    : controlLeft ? "flowerL only" : "flowerR only";
            telemetry.addData("Controlling (A / X / B)", selected);
            telemetry.addData("flowerL", "%.2f  %s", leftPos, leftReversed ? "REVERSED" : "forward");
            telemetry.addData("flowerR", "%.2f  %s", rightPos, rightReversed ? "REVERSED" : "forward");
            if (!started) telemetry.addLine("(not sent to the servos yet)");
            telemetry.addLine("dpad up/down: 0.1   dpad left/right: 0.01");
            telemetry.addLine("Y: copy L to R   L bumper: reverse L   R bumper: reverse R\nL trigger: OPEN 0.12   R trigger: CLOSE 0.69");
            telemetry.update();
        }
    }
}
