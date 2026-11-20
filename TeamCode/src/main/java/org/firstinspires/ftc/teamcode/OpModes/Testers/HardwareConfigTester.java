package org.firstinspires.ftc.teamcode.OpModes.Testers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Config verification tester — one button per motor / servo. Hold a button to run that ONE device
 * (motor at test power, servo swept to its high position); release to stop / return.
 *
 * MOTORS (gamepad 1):                    SERVOS (gamepad 2):
 *   A            leftFront                 A            shooterHood
 *   B            rightFront                B            shooterStop
 *   X            leftRear                  X            intakeStop
 *   Y            rightRear                 Y            turretServo1
 *   dpad UP      Intake                    RIGHT BUMPER turretServo2
 *   dpad DOWN    Intake2
 *   RIGHT BUMPER shooterMotor1
 *   LEFT BUMPER  shooterMotor2
 *
 * Any device not found in the configuration is listed as MISSING instead of crashing init.
 */
@TeleOp(name = "[TEST] Hardware Config", group = "Testers")
public class HardwareConfigTester extends LinearOpMode {

    private static final double MOTOR_POWER = 0.4;
    private static final double SERVO_LOW   = 0.2;
    private static final double SERVO_HIGH  = 0.8;

    private static class MotorTest { String name; DcMotor m; BooleanSupplier btn; }
    private static class ServoTest { String name; Servo s;   BooleanSupplier btn; }

    private final List<MotorTest> motors  = new ArrayList<>();
    private final List<ServoTest> servos  = new ArrayList<>();
    private final List<String>    missing = new ArrayList<>();

    @Override
    public void runOpMode() {
        // ── Motors (gamepad 1) ────────────────────────────────────────────────
        addMotor("leftFront",     () -> gamepad1.a);
        addMotor("rightFront",    () -> gamepad1.b);
        addMotor("leftRear",      () -> gamepad1.x);
        addMotor("rightRear",     () -> gamepad1.y);
        addMotor("Intake",        () -> gamepad1.dpad_up);
        addMotor("Intake2",       () -> gamepad1.dpad_down);
        addMotor("shooterMotor1", () -> gamepad1.right_bumper);
        addMotor("shooterMotor2", () -> gamepad1.left_bumper);

        // ── Servos (gamepad 2) ────────────────────────────────────────────────
        addServo("shooterHood",   () -> gamepad2.a);
        addServo("shooterStop",   () -> gamepad2.b);
        addServo("intakeStop",    () -> gamepad2.x);
        addServo("turretServo1",  () -> gamepad2.y);
        addServo("turretServo2",  () -> gamepad2.right_bumper);

        telemetry.addLine("Hardware Config Tester — press Start");
        telemetry.addData("Motors found", motors.size());
        telemetry.addData("Servos found", servos.size());
        if (!missing.isEmpty()) telemetry.addData("MISSING", missing.toString());
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("=== HARDWARE CONFIG TESTER ===");
            telemetry.addData("Motor power", "%.2f", MOTOR_POWER);
            telemetry.addLine("--- MOTORS (gp1, hold to run) ---");
            for (MotorTest mt : motors) {
                boolean on = mt.btn.getAsBoolean();
                mt.m.setPower(on ? MOTOR_POWER : 0.0);
                telemetry.addData(mt.name, on ? ">>> RUN" : "stop");
            }
            telemetry.addLine("--- SERVOS (gp2, hold to sweep) ---");
            for (ServoTest st : servos) {
                boolean on = st.btn.getAsBoolean();
                st.s.setPosition(on ? SERVO_HIGH : SERVO_LOW);
                telemetry.addData(st.name, on ? "HIGH " + SERVO_HIGH : "low " + SERVO_LOW);
            }
            if (!missing.isEmpty()) telemetry.addData("MISSING", missing.toString());
            telemetry.update();
        }

        for (MotorTest mt : motors) mt.m.setPower(0.0);
    }

    private void addMotor(String name, BooleanSupplier btn) {
        try {
            MotorTest mt = new MotorTest();
            mt.name = name;
            mt.m    = hardwareMap.get(DcMotor.class, name);
            mt.m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            mt.btn  = btn;
            motors.add(mt);
        } catch (Exception e) {
            missing.add("motor:" + name);
        }
    }

    private void addServo(String name, BooleanSupplier btn) {
        try {
            ServoTest st = new ServoTest();
            st.name = name;
            st.s    = hardwareMap.get(Servo.class, name);
            st.btn  = btn;
            servos.add(st);
        } catch (Exception e) {
            missing.add("servo:" + name);
        }
    }
}
