package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.TurretServo;

/**
 * Drives the dual-Axon turret servo in small steps (1° / 5°) to verify direction and
 * calibration near center. Starts centered at servo position 0.5 (0°).
 *
 * Controls (gamepad1):
 *   Dpad RIGHT / LEFT = +/- 1°
 *   Dpad UP / DOWN    = +/- 5°
 *   A                 = recenter (0° / position 0.5)
 */
@TeleOp(name = "[TEST] Turret Servo 1/5 Deg Step", group = "Testers")
public class TurretServoStepTester extends LinearOpMode {

    private TurretServo turret;
    private double angle = 0.0;
    private boolean pUp, pDown, pRight, pLeft, pA;

    @Override
    public void runOpMode() {
        turret = new TurretServo(hardwareMap); // starts centered at 0.5 (0°)

        telemetry.addLine("Ready — turret centered at position 0.5 (0°)");
        telemetry.addLine("Dpad R/L = +/-1°   Dpad UP/DN = +/-5°   A = center");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up,    dn = gamepad1.dpad_down;
            boolean ri = gamepad1.dpad_right, le = gamepad1.dpad_left;
            boolean a  = gamepad1.a;

            if (ri && !pRight) angle += 1.0;
            if (le && !pLeft)  angle -= 1.0;
            if (up && !pUp)    angle += 5.0;
            if (dn && !pDown)  angle -= 5.0;
            if (a  && !pA)     angle = 0.0;

            pUp = up; pDown = dn; pRight = ri; pLeft = le; pA = a;

            turret.setTargetAngle(angle);    // clamps internally
            angle = turret.getTargetAngle(); // keep our local copy clamped too

            telemetry.addLine("=== TURRET SERVO STEP TEST ===");
            telemetry.addData("Target angle", "%.1f°  (right = +)", turret.getTargetAngle());
            telemetry.addData("Servo position", "%.3f", turret.getCommandedPosition());
            telemetry.addLine();
            telemetry.addLine("R/L = +/-1°   UP/DN = +/-5°   A = center (0.5)");
            telemetry.update();
        }
    }
}
