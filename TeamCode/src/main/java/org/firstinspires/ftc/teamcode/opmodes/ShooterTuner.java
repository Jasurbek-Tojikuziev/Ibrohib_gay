package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Find the flywheel velocity for each distance. The turret is held straight ahead.
 *
 * GP1: dpad right/left = velocity +/- 10 (X switches to 100), A flywheel on/off (on at start),
 *      RT intake, RB shoot
 *      B picks P or F, dpad up/down changes it (P +/-10, F +/-0.5)
 */
@TeleOp(name = "shooter_tuner", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    /** Turret is held here while tuning. Positive = right, negative = left. */
    private static final double TURRET_ANGLE = 0;

    @Override
    public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        shooter.feedPower = 0.4;
        Telemetry out = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        double velocity = 1300;
        boolean coarse = false, flywheelOn = true;
        boolean prevLeft = false, prevRight = false;
        boolean prevX = false, prevA = false, prevShoot = false;
        boolean tuneP = true, prevB = false, prevUp = false, prevDown = false;

        waitForStart();
        turret.setAngle(TURRET_ANGLE);

        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (gamepad1.x && !prevX) coarse = !coarse;
            if (gamepad1.a && !prevA) flywheelOn = !flywheelOn;

            double step = coarse ? 100 : 10;
            if (right && !prevRight) velocity += step;
            if (left && !prevLeft) velocity = Math.max(0, velocity - step);

            if (gamepad1.right_bumper && !prevShoot) shooter.startShot();

            if (gamepad1.b && !prevB) tuneP = !tuneP;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            double dir = (up && !prevUp ? 1 : 0) - (down && !prevDown ? 1 : 0);
            if (dir != 0) {
                if (tuneP) Shooter.PIDF_P = Math.max(0, Shooter.PIDF_P + dir * 10);
                else Shooter.PIDF_F = Math.max(0, Shooter.PIDF_F + dir * 0.5);
            }
            prevB = gamepad1.b;
            prevUp = up;
            prevDown = down;

            prevLeft = left;
            prevRight = right;
            prevX = gamepad1.x;
            prevA = gamepad1.a;
            prevShoot = gamepad1.right_bumper;

            shooter.setTargetVelocity(flywheelOn ? velocity : 0);
            if (!shooter.isShooting()) {
                if (gamepad1.right_trigger > 0.5) intake.on();
                else intake.off();
            }
            shooter.update(intake);

            out.addData("Target velocity", shooter.getTargetVelocity());
            out.addData("Current velocity", shooter.getCurrentVelocity());
            out.addData("Set velocity", velocity);
            out.addData("Flywheel (A)", flywheelOn ? "ON" : "off");
            out.addData("Step (X)", step);
            out.addData("P", Shooter.PIDF_P + (tuneP ? "   <-- dpad up/down (+/-10)" : ""));
            out.addData("F", Shooter.PIDF_F + (tuneP ? "" : "   <-- dpad up/down (+/-0.5)"));
            out.addData("Selected (B)", tuneP ? "P" : "F");
            out.update();
        }

        intake.off();
        shooter.stop();
    }
}
