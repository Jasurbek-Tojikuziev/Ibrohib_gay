package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

/**
 * Simple TeleOp:
 *  - 2-motor tank drivetrain (arcade on gamepad1 sticks)
 *  - 1 intake motor on the triggers (right = in, left = eject)
 *  - Hang hex motor on the bumpers with P-controlled position hold (same idea as the sample)
 */
@TeleOp(name = "Hang TeleOp", group = "Test")
public class HangTeleOp extends LinearOpMode {

    private static final double HANG_HOLD_P = 0.003;        // proportional gain for position hold
    private static final double HANG_HOLD_MAX_POWER = 0.5;  // clip for hold power

    @Override
    public void runOpMode() {
        // --- Drivetrain: two motors ---
        DcMotor leftDrive = hardwareMap.get(DcMotor.class, "leftDrive");
        DcMotor rightDrive = hardwareMap.get(DcMotor.class, "rightDrive");
        // Left side mirrored so positive power drives both forward
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // --- Intake: one motor on the triggers ---
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");

        // --- Hang: hex motor with position hold (same approach as the sample) ---
        DcMotorEx hangHexMotor = hardwareMap.get(DcMotorEx.class, "hangHexMotor");
        hangHexMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        hangHexMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        hangHexMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        hangHexMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize target AFTER resetting mode
        int targetHangPosition = hangHexMotor.getCurrentPosition();

        waitForStart();

        while (opModeIsActive()) {
            // ===== Drivetrain (arcade) =====
            double drive = -gamepad1.left_stick_y;   // forward/back
            double turn  = gamepad1.right_stick_x;    // rotate
            double leftPower  = Range.clip(drive + turn, -1.0, 1.0);
            double rightPower = Range.clip(drive - turn, -1.0, 1.0);
            leftDrive.setPower(leftPower);
            rightDrive.setPower(rightPower);

            // ===== Intake (triggers) =====
            // Right trigger = intake in, left trigger = eject. Net value, variable power.
            double intakePower = Range.clip(gamepad1.right_trigger - gamepad1.left_trigger, -1.0, 1.0);
            intake.setPower(intakePower);

            // ===== Hang (bumpers, with position hold) =====
            int currentHangPosition = hangHexMotor.getCurrentPosition();
            double hangPower;

            if (gamepad1.left_bumper) {
                hangPower = 1.0;                       // up
                targetHangPosition = currentHangPosition;
            } else if (gamepad1.right_bumper) {
                hangPower = -1.0;                      // down
                targetHangPosition = currentHangPosition;
            } else {
                double hangError = targetHangPosition - currentHangPosition;
                hangPower = Range.clip(hangError * HANG_HOLD_P,
                        -HANG_HOLD_MAX_POWER, HANG_HOLD_MAX_POWER);
            }
            hangHexMotor.setPower(hangPower);

            // ===== Telemetry =====
            telemetry.addData("Drive L / R", "%.2f / %.2f", leftPower, rightPower);
            telemetry.addData("Intake Power", "%.2f", intakePower);
            telemetry.addData("Hang Power", "%.2f", hangPower);
            telemetry.addData("Hang Target", targetHangPosition);
            telemetry.addData("Hang Encoder", currentHangPosition);
            telemetry.update();
        }

        leftDrive.setPower(0);
        rightDrive.setPower(0);
        intake.setPower(0);
        hangHexMotor.setPower(0);
    }
}
