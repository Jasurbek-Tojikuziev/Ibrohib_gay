package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Manual servo tester for the hood (shooterHood) and ball stopper (shooterStop).
 * Each dpad press nudges a position by one step (edge-triggered, no auto-repeat).
 *
 *   dpad UP / DOWN    → hood  ±
 *   dpad RIGHT / LEFT → stopper ±
 *   hold RIGHT BUMPER → coarse 0.1 step (default fine 0.01)
 *
 * Reference from the real Shooter: hood range ~[0.0, 0.8]; stopper closed 0.35 / open 0.65.
 */
@TeleOp(name = "[TEST] Hood + Stopper", group = "Testers")
public class HoodStopperTester extends LinearOpMode {

    private Servo hood, stop;

    private double hoodPos = 0.40;
    private double stopPos = 0.35;

    private boolean pUp, pDown, pRight, pLeft;

    @Override
    public void runOpMode() {
        hood = hardwareMap.get(Servo.class, "shooterHood");
        hood.setDirection(Servo.Direction.FORWARD);
        ((ServoImplEx) hood).setPwmRange(new PwmControl.PwmRange(500, 2500));

        stop = hardwareMap.get(Servo.class, "shooterStop");

        hood.setPosition(hoodPos);
        stop.setPosition(stopPos);

        telemetry.addLine("Hood + Stopper Tester — press Start");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double step = gamepad1.right_bumper ? 0.1 : 0.01;

            boolean up = gamepad1.dpad_up,    down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right, left = gamepad1.dpad_left;

            // Edge-triggered: one step per press.
            if (up    && !pUp)    hoodPos += step;
            if (down  && !pDown)  hoodPos -= step;
            if (right && !pRight) stopPos += step;
            if (left  && !pLeft)  stopPos -= step;
            pUp = up; pDown = down; pRight = right; pLeft = left;

            hoodPos = clamp01(hoodPos);
            stopPos = clamp01(stopPos);

            hood.setPosition(hoodPos);
            stop.setPosition(stopPos);

            telemetry.addLine("=== HOOD + STOPPER TESTER ===");
            telemetry.addData("Step", gamepad1.right_bumper ? "0.10 (coarse)" : "0.01 (fine)");
            telemetry.addLine();
            telemetry.addData("Hood (shooterHood)", "%.2f", hoodPos);
            telemetry.addData("Stop (shooterStop)", "%.2f", stopPos);
            telemetry.addLine();
            telemetry.addLine("dpad up/down   -> hood +/-");
            telemetry.addLine("dpad left/right -> stopper +/-");
            telemetry.addLine("hold RB        -> coarse 0.1 step");
            telemetry.update();
        }
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
