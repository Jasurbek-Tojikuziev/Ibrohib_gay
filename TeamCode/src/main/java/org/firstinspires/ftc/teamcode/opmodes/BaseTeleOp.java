package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Shared TeleOp for both alliances.
 *
 * GP1: drive, LT intake, LB outtake, RB hold = slow mode, RT = flower open/close,
 *      dpad left/right manual turret (fast after 0.7 s), dpad down position reset.
 * GP2: RT shoot, LT intake.
 * Init: dpad up = NORMAL, dpad down = EMERGENCY (manual turret only)
 *
 *
 *
 *
 */
public abstract class BaseTeleOp extends LinearOpMode {

    private static final double MANUAL_DEG_SLOW = 0.5;  // degrees per loop
    private static final double MANUAL_DEG_FAST = 2.0;
    private static final double MANUAL_FAST_AFTER_SEC = 0.7;
    private static final double SLOW_MODE_FACTOR = 0.3;

    private final boolean red;
    private final Pose startPose;

    /** startPose is set on play; dpad down returns to it for now. */
    protected BaseTeleOp(boolean red, Pose startPose) {
        this.red = red;
        this.startPose = startPose;
    }

    @Override
    public void runOpMode() {
        boolean emergency = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_up) emergency = false;
            if (gamepad1.dpad_down) emergency = true;
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("Mode (dpad up/down)", emergency ? "EMERGENCY" : "NORMAL");
            telemetry.update();
        }
        if (isStopRequested()) return;

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Mecanum drive = Constants.createDrivetrain(hardwareMap);
        PinpointLocalizer localizer = Constants.createLocalizer(hardwareMap);
        // Same device, used only to show its raw readings.
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        Intake intake = new Intake(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        Flower flower = new Flower(hardwareMap);
        turret.setAngle(0);

        telemetry.addData("Alliance", red ? "RED" : "BLUE");
        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();
        localizer.setPose(startPose);
        flower.setPosition(Flower.CLOSE);

        // The turret stays still until the driver first moves a stick or presses dpad down.
        boolean active = false;

        ElapsedTime manualTimer = new ElapsedTime();
        boolean wasManual = false;
        double trimDeg = 0;

        boolean prevShoot = false, prevReset = false, prevFlower = false;
        boolean flowerOpen = false;

        while (opModeIsActive()) {
            localizer.update();

            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;      // left = positive
            double turn = -gamepad1.right_stick_x / 1.25; // counter-clockwise = positive
            if (gamepad1.right_bumper) {   // slow mode while held
                forward *= SLOW_MODE_FACTOR;
                strafe *= SLOW_MODE_FACTOR;
                turn *= SLOW_MODE_FACTOR;
            }
            drive.drive(new DrivePowers(forward, strafe, turn), true);

            if (Math.abs(gamepad1.left_stick_x) > 0.1 || Math.abs(gamepad1.left_stick_y) > 0.1
                    || Math.abs(gamepad1.right_stick_x) > 0.1) {
                active = true;
            }

            // Position reset
            boolean reset = gamepad1.dpad_down;
            if (reset && !prevReset) {
                localizer.setPose(startPose);
                trimDeg = 0;
                active = true;
            }
            prevReset = reset;

            Pose pose = localizer.pose();
            Velocity velocity = localizer.velocity();
            Aimer.Solution aim = Aimer.solve(red, pose.x(), pose.y(), pose.heading(),
                    velocity.vx, velocity.vy);

            // Turret: manual while dpad left/right is held, otherwise auto aim plus the
            // correction left over from the last manual move.
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean manual = left || right;
            if (manual) {
                if (!wasManual) manualTimer.reset();
                double step = manualTimer.seconds() >= MANUAL_FAST_AFTER_SEC
                        ? MANUAL_DEG_FAST : MANUAL_DEG_SLOW;
                if (left) turret.setAngle(turret.getAngle() - step);
                if (right) turret.setAngle(turret.getAngle() + step);
            } else if (!emergency && active) {
                if (wasManual) trimDeg = wrapDegrees(turret.getAngle() - aim.turretDeg);
                turret.aimAt(aim.turretDeg + trimDeg);
            }
            wasManual = manual;

            if (active) shooter.setTargetVelocity(aim.velocity);

            // GP2 right trigger shoots. A camera tag check can be added to this condition later.
            boolean shoot = gamepad2.right_trigger > 0.5;
            if (shoot && !prevShoot) {
                shooter.startShot();
            }
            prevShoot = shoot;

            // GP1 right trigger opens or closes the flower on each press.
            boolean flowerPress = gamepad1.right_trigger > 0.5;
            if (flowerPress && !prevFlower) {
                flowerOpen = !flowerOpen;
                flower.setPosition(flowerOpen ? Flower.OPEN : Flower.CLOSE);
            }
            prevFlower = flowerPress;

            // The shot sequence owns the intake while it runs.
            if (!shooter.isShooting()) {
                if (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) intake.on();
                else if (gamepad1.left_bumper) intake.reverse();
                else intake.off();
            }
            shooter.update(intake);

            if (!active) telemetry.addLine(">>> Move a stick to start the turret <<<");
            if (emergency) telemetry.addLine("EMERGENCY: manual turret only");
            telemetry.addData("Robot", "x %.1f  y %.1f  heading %.0f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Target", aim.target);
            telemetry.addData("Aim point", "x %.1f  y %.1f", aim.aimFieldX, aim.aimFieldY);
            telemetry.addData("Distance", "%.1f in", aim.distanceIn);
            telemetry.addData("Aim wants", "%.1f deg   (trim %.1f)", aim.turretDeg, trimDeg);
            telemetry.addData("Turret", "%.1f deg (pos %.3f)", turret.getAngle(), turret.getPosition());
            telemetry.addData("Flower", flowerOpen ? "OPEN" : "closed");
            telemetry.addData("Slow mode", gamepad1.right_bumper ? "ON" : "off");
            telemetry.addData("Flywheel target", "%.0f", shooter.getTargetVelocity());
            telemetry.addData("Flywheel current", "%.0f", shooter.getCurrentVelocity());

            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("Raw pods (ticks)", "forward %d   strafe %d",
                    pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.update();
        }

        drive.stop();
        intake.off();
        shooter.stop();
    }

    private static double wrapDegrees(double degrees) {
        double r = Math.toRadians(degrees);
        return Math.toDegrees(Math.atan2(Math.sin(r), Math.cos(r)));
    }
}
