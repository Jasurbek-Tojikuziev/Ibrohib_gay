package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two flywheel motors (encoder on shooterMotor2) plus the stopper servo.
 *
 * The PIDF runs here so both motors get exactly the same power. It uses the same units as the
 * hub's built-in velocity PIDF: power = (P*error + I*sum + D*change + F*target) / 32767.
 */
@Config
public class Shooter {
    public static double PIDF_P = 200.0;
    public static double PIDF_I = 0.0;
    public static double PIDF_D = 0.0;
    public static double PIDF_F = 13.0;
    /** Above target by this much (ticks/sec) drops F to 0 so the wheel slows faster. */
    public static double DECEL_THRESHOLD = 50.0;

    public static double STOP_OPEN = 0.22;
    public static double STOP_CLOSE = 0.11;
    public static double OPEN_STOP_TIME = 0.06;   // wait for the stopper to open
    public static double FEED_TIME = 1.0;         // intake runs this long per shot

    /** Intake power while feeding a shot. */
    public double feedPower = 1.0;

    private enum State { IDLE, OPENING, FEEDING }

    private final DcMotorEx motor1, motor2;
    private final Servo stopper;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private State state = State.IDLE;
    private double targetVelocity = 0;
    private double power = 0, errorSum = 0, lastError = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotorEx.class, "shooterMotor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");
        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[] {motor1, motor2}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        stopper = findStopper(hardwareMap);
        stopper.setPosition(STOP_CLOSE);
    }

    /** The stopper servo, configured as either "stopper" or "shooterStop". */
    public static Servo findStopper(HardwareMap hardwareMap) {
        Servo servo = hardwareMap.tryGet(Servo.class, "stopper");
        return servo != null ? servo : hardwareMap.get(Servo.class, "shooterStop");
    }

    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getCurrentVelocity() {
        // The encoder is on motor 2. Motor 1 gets the same power as motor 2.
        return Math.abs(motor2.getVelocity());
    }

    public double getPower() {
        return power;
    }

    public void startShot() {
        if (state != State.IDLE) return;
        state = State.OPENING;
        stopper.setPosition(STOP_OPEN);
        stateTimer.reset();
    }

    public boolean isShooting() {
        return state != State.IDLE;
    }

    /** Call every loop. Holds the flywheel speed and runs the shot sequence. */
    public void update(Intake intake) {
        updateFlywheel();

        if (state == State.OPENING && stateTimer.seconds() >= OPEN_STOP_TIME) {
            state = State.FEEDING;
            intake.setPower(feedPower);
            stateTimer.reset();
        } else if (state == State.FEEDING && stateTimer.seconds() >= FEED_TIME) {
            state = State.IDLE;
            intake.off();
            stopper.setPosition(STOP_CLOSE);
        }
    }

    private void updateFlywheel() {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        if (targetVelocity <= 0) {
            errorSum = 0;
            lastError = 0;
            setPower(0);
            return;
        }

        double velocity = getCurrentVelocity();
        double error = targetVelocity - velocity;
        errorSum = PIDF_I == 0 ? 0 : errorSum + error * dt;
        double change = dt > 0 ? (error - lastError) / dt : 0;
        lastError = error;
        double f = velocity > targetVelocity + DECEL_THRESHOLD ? 0 : PIDF_F;
        double output = (PIDF_P * error + PIDF_I * errorSum + PIDF_D * change
                + f * targetVelocity) / 32767.0;
        output = Math.max(0, Math.min(1, output));

        setPower(output);
    }

    private void setPower(double value) {
        power = value;
        motor1.setPower(value);
        motor2.setPower(value);
    }

    public void stop() {
        state = State.IDLE;
        targetVelocity = 0;
        setPower(0);
        stopper.setPosition(STOP_CLOSE);
    }
}
