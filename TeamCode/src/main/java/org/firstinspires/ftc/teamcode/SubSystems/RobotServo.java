package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import org.firstinspires.ftc.teamcode.Controllers.IntakeController;
import org.firstinspires.ftc.teamcode.Controllers.ShooterController;
import org.firstinspires.ftc.teamcode.OpModes.TeleOpMode;

/**
 * Robot orchestrator for servo-based turret (TurretServo instead of Turret motor + PIDF).
 * Everything else (drive, intake, shooter, vision, localizer) is identical to Robot.java.
 *
 * Auto-aim is done inline: odometry field→robot transform + optional vision EMA nudge.
 * Manual control: gamepad1 dpad_left / dpad_right adjust servo angle directly.
 */
public class RobotServo {

    private List<LynxModule> allHubs;

    public Follower      follower;
    public Vision        vision;
    public Intake        intake;
    public Shooter       shooter;
    public TurretServo   turretServo;

    public IntakeController  intakeController;
    public ShooterController shooterController;

    public String distanceSource   = "N/A";
    public double effectiveDistance = 0;
    public boolean manualHoodMode  = false;

    private TeleOpMode teleOpMode;
    private boolean    isRedAlliance;
    private boolean    driverReady    = false;
    private boolean    prevFireButton = false;

    // ── Turret servo aim state ───────────────────────────────────────────────

    private Pose    goalPose              = null;
    private boolean autoAimEnabled        = true;
    private double  autoAimTrim           = 0.0;  // driver trim kept across auto→manual→auto
    private double  visionSmoothedTy      = 0.0;  // EMA of camera ty (sideways → left/right)
    private double  savedCloseRangeAngle  = Double.NaN;

    // ── Shoot-while-moving (physics virtual target) ──────────────────────────
    // Aiming at (target − robotVelocity·flightTime) makes the ball land on the
    // real target despite robot motion. At vel=0 it collapses to the static aim.
    private TurretBallistics ballistics;
    private boolean          physicsActive = false;  // valid physics solution this loop

    // Mirror constants from TurretAimer so they stay in sync
    private static final double AIM_TRIM_RED  =  1.0;
    private static final double AIM_TRIM_BLUE = -0.5;
    private static final double VISION_TX_EMA =  0.4;  // weight on new camera sample

    // Manual speed: degrees per update-loop tick
    private static final double MANUAL_DEG_SLOW = 0.5;
    private static final double MANUAL_DEG_FAST = 2.0;
    private static final double MANUAL_HOLD_SEC = 1.0;

    private boolean     wasManualActive = false;
    private ElapsedTime dpadHoldTimer   = new ElapsedTime();
    private double      manualAngle     = 0.0;

    // ── Spinning detection ───────────────────────────────────────────────────

    private static final double SPIN_THRESHOLD_DEG_PER_FRAME = 0.5;
    private double prevHeading = Double.NaN;

    // ── Left-bumper heading lock + field-aligned crab ────────────────────────
    // Hold LB → robot snaps to the alliance shooting heading and holds it, while
    // the left stick drives along FIELD axes (robot crabs, nose stays locked).
    private static final double LOCK_HEADING_RED_DEG  = 28.0;
    private static final double LOCK_HEADING_BLUE_DEG = 152.0;
    // PIDF controller copied from the Pedro heading coefficients (Constants.head* / head2*), error
    // in radians. Mirrors Pedro's primary/secondary switch: |error| > ~9° uses the PRIMARY set
    // (headP/headD/headF), |error| < ~9° uses the SECONDARY set (head2P/head2D/head2F). headI/head2I
    // are 0 in the constants so there is no integral term. F is a static feedforward in the error
    // direction (F*sign(error)). HEADING_LOCK_GAIN is a single overall knob (raise if too slow).
    private static final double HEADING_SWITCH_RAD    = Math.PI / 20.0; // ~9°, Pedro default switch
    private static final double HEADING_LOCK_GAIN     = 2.0;  // overall output multiplier (speed)
    private static final double HEADING_LOCK_D_BOOST  = 2.0;  // extra damping on D (kills slow hunt)
    private static final double HEADING_LOCK_MAX_POW   = 0.9;  // clamp on turn power
    private static final double HEADING_LOCK_ANGVEL_EMA = 0.25; // D-term input smoothing (lower = smoother)
    private static final double HEADING_LOCK_OUT_EMA    = 0.35; // OUTPUT smoothing on turn power (kills buzz)
    private static final double HEADING_LOCK_DEADBAND_DEG = 2.0; // stop correcting within this of target
    private boolean     headingLockActive       = false;       // telemetry flag / hold-in-progress
    private double      headingLockPrevHeading  = Double.NaN;  // rad, for the D term
    private double      headingLockAngVelEma    = 0.0;         // smoothed angular velocity (rad/s)
    private double      headingLockTurnEma      = 0.0;         // smoothed turn output
    private ElapsedTime headingLockTimer        = new ElapsedTime();

    // ── Loop timing ─────────────────────────────────────────────────────────

    private ElapsedTime loopTimer  = new ElapsedTime();
    private double      avgLoopMs  = 0;
    private int         loopCount  = 0;

    // ── Constructor ──────────────────────────────────────────────────────────

    public RobotServo(HardwareMap hardwareMap, Telemetry telemetry,
                      boolean isRedAlliance, TeleOpMode mode) {
        this.teleOpMode   = mode;
        this.isRedAlliance = isRedAlliance;

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.createFollower(hardwareMap);
        follower.update();

        Localizer.getInstance(hardwareMap);

        vision = new Vision(hardwareMap, isRedAlliance);

        intake  = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setFollower(follower);
        Shooter.FEED_TIME = 0.4; // TeleOp shot feed time (auto pins its own)

        ballistics = new TurretBallistics(follower); // shoot-while-moving physics

        turretServo = new TurretServo(hardwareMap); // centers servo at 0° on construction
        turretServo.setAlliance(isRedAlliance);     // zero trim applied on RED only (for now)

        // Consume the motor-turret handoff flag so it doesn't interfere if motor TeleOp
        // is run later in the same power cycle.
        Turret.consumeAutoHandoff();

        intakeController  = new IntakeController(null, intake);
        shooterController = new ShooterController(null, shooter);

        if (mode == TeleOpMode.EMERGENCY) autoAimEnabled = false;
    }

    // ── Goal setup ───────────────────────────────────────────────────────────

    public void setGoalPose(Pose goal) { this.goalPose = goal; }

    // ── Lifecycle ────────────────────────────────────────────────────────────

    public void start() {
        follower.startTeleopDrive();
        intake.off();
    }

    /** Called on first joystick input. Spins up shooter and fires first auto-aim command. */
    public void activateDriver() {
        if (driverReady) return;
        driverReady = true;

        if (teleOpMode == TeleOpMode.NORMAL || teleOpMode == TeleOpMode.NO_AUTO) {
            double aimTrim   = isRedAlliance ? AIM_TRIM_RED : AIM_TRIM_BLUE;
            double initAngle = calculateAimAngle() + autoAimTrim + aimTrim;
            turretServo.setTargetAngle(initAngle);
            manualAngle = turretServo.getTargetAngle();

            // Shooter spin-up at distance-appropriate velocity
            double tagX = FieldConstants.getTag(isRedAlliance).getX();
            double tagY = FieldConstants.getTag(isRedAlliance).getY();
            Pose   p    = follower.getPose();
            double dx   = tagX - p.getX(), dy = tagY - p.getY();
            double dist = Math.sqrt(dx * dx + dy * dy);
            if (dist > 0) { shooter.updateVelocity(dist); shooter.updateHood(dist); }
            else          { shooter.on(); }
        } else {
            shooter.on();
        }
    }

    public boolean isDriverReady() { return driverReady; }

    // ── Main loop ────────────────────────────────────────────────────────────

    public void update(Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry) {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if (loopCount > 0) avgLoopMs = avgLoopMs * 0.9 + loopMs * 0.1;
        loopCount++;

        for (LynxModule hub : allHubs) hub.clearBulkCache();

        follower.update();
        vision.update();

        if (!driverReady) {
            boolean driveInput = Math.abs(gamepad1.left_stick_x)  > 0.1
                              || Math.abs(gamepad1.left_stick_y)  > 0.1
                              || Math.abs(gamepad1.right_stick_x) > 0.1;
            if (driveInput) activateDriver();
        }

        if (!driverReady) {
            if (loopCount % 10 == 0)
                telemetry.addData("Loop", String.format("%.1fms", avgLoopMs));
            return;
        }

        // ── Drive: normal, or left-bumper heading-lock + field-aligned crab ──
        if (gamepad1.left_bumper) {
            headingLockDrive(gamepad1);
        } else {
            headingLockActive = false;
            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x / 1.25,
                    true);
        }

        // ── Distances ────────────────────────────────────────────────────────
        double tagX = FieldConstants.getTag(isRedAlliance).getX();
        double tagY = FieldConstants.getTag(isRedAlliance).getY();
        Pose   curPose = follower.getPose();
        double dx = tagX - curPose.getX(), dy = tagY - curPose.getY();
        double odometryDistance = Math.sqrt(dx * dx + dy * dy);

        // Spinning detection — prevent stale distance from thrashing shooter params
        double currentHeading = curPose.getHeading();
        boolean isSpinning = false;
        if (!Double.isNaN(prevHeading)) {
            double rawDelta     = Math.toDegrees(currentHeading - prevHeading);
            double headingDelta = Math.abs(rawDelta - Math.round(rawDelta / 360.0) * 360.0);
            isSpinning = headingDelta > SPIN_THRESHOLD_DEG_PER_FRAME;
        }
        prevHeading = currentHeading;

        double visionDistance = vision.hasTargetTag() ? vision.getTargetDistance() : 0;

        if (visionDistance > 0) {
            effectiveDistance = visionDistance;
            distanceSource    = "Vision";
        } else if (odometryDistance > 0) {
            effectiveDistance = odometryDistance;
            distanceSource    = "Odometry";
        } else {
            effectiveDistance = 0;
            distanceSource    = "No distance";
        }

        // ── Shoot-while-moving physics (virtual target) ──────────────────────
        // Recompute lead every loop; at vel=0 it equals the static solution. The
        // virtual distance replaces the static distance for velocity/hood so the
        // shot compensates for robot motion. Frozen while spinning (Pinpoint pods
        // off-center → bogus velocity), same as the motor Robot.java.
        ballistics.calculate(goalPose, tagX, tagY);
        physicsActive = ballistics.isValid();
        if (physicsActive && !isSpinning && ballistics.getVirtualDistanceInches() > 0) {
            effectiveDistance = ballistics.getVirtualDistanceInches();
            distanceSource   += " +physics";
        }

        // ── Shooter velocity / hood ──────────────────────────────────────────
        if (!manualHoodMode) {
            if (effectiveDistance <= 0) {
                if (!shooter.isShooting()) {
                    shooter.setTargetVelocity(1250.0);
                    shooter.setHoodPosition(0.0);
                    distanceSource = "No distance (fallback)";
                } else {
                    distanceSource += " (hold last)";
                }
            } else {
                shooter.updateVelocity(effectiveDistance);
                shooter.updateHood(effectiveDistance);
            }
        } else {
            if (effectiveDistance > 0) {
                shooter.updateVelocity(effectiveDistance);
                distanceSource += " (manual hood)";
            } else {
                if (!shooter.isShooting()) {
                    shooter.setTargetVelocity(1050.0);
                    distanceSource = "No distance (manual hood)";
                } else {
                    distanceSource += " (shooting, manual hood)";
                }
            }
        }
        shooter.updatePID();

        // ── Turret servo ─────────────────────────────────────────────────────
        updateServoTurret(gamepad1);

        // ── Intake + shooter controllers ─────────────────────────────────────
        updateControllers(gamepad1, gamepad2);

        if (loopCount % 10 == 0) {
            telemetry.addData("Loop", String.format("%.1fms (%.0f Hz)",
                    avgLoopMs, avgLoopMs > 0 ? 1000.0 / avgLoopMs : 0));
            telemetry.addData("Spinning",    isSpinning ? "YES (dist frozen)" : "no");
            telemetry.addData("Dist source", distanceSource);
            telemetry.addData("Vision",      vision.hasTargetTag()
                    ? String.format("LOCK  ty=%.1f°  dist=%.1f\"",
                            vision.getTargetPitch(), visionDistance)
                    : (vision.isConnected() ? "searching..." : "DISCONNECTED"));
            telemetry.addData("Physics",     physicsActive
                    ? String.format("LEAD %.1f°  vDist=%.1f\"",
                            ballistics.getTurretAngleDeg() - calculateAimAngle(),
                            ballistics.getVirtualDistanceInches())
                    : "off (stationary/close)");
            telemetry.addData("Heading lock", headingLockActive
                    ? String.format("HELD → %.0f°", isRedAlliance
                            ? LOCK_HEADING_RED_DEG : LOCK_HEADING_BLUE_DEG)
                    : "off (LB)");
        }

        if (gamepad2.a && !prevFireButton) { /* unused */ }
        prevFireButton = gamepad2.a;
    }

    // ── Left-bumper heading lock + field-aligned crab ─────────────────────────

    /**
     * While LB is held: hold the alliance shooting heading (28° red / 152° blue) with a PIDF
     * controller (gains copied from the Pedro heading constants, primary/secondary switched at
     * ~9°), and drive the LEFT STICK along FIELD axes so the robot crabs (its nose
     * stays at the locked angle). The desired field velocity is rotated into the robot frame
     * with the live heading, then fed via setTeleOpDrive in robot-centric mode (same frame as
     * the normal drive call), so it's independent of Pedro's field-centric convention.
     *
     * Axis mapping (field: +Y = up the field / 90°, +X = right side of field):
     *   RED : stick up → +X (right),  stick left  → +Y (up the field)
     *   BLUE: stick up → −X (left),   stick right → +Y (up the field)   [180° mirror of red]
     */
    private void headingLockDrive(Gamepad gamepad1) {
        boolean firstFrame = !headingLockActive;   // just pressed → reset the D term
        headingLockActive  = true;

        double lockDeg = isRedAlliance ? LOCK_HEADING_RED_DEG : LOCK_HEADING_BLUE_DEG;
        double h       = follower.getPose().getHeading();            // radians
        double errRad  = Math.toRadians(normalizeDeg(lockDeg - Math.toDegrees(h))); // shortest signed error

        // Angular velocity (rad/s) for the damping term, from heading change since last loop.
        // The raw per-loop rate is noisy (worse while the drivetrain vibrates), so smooth it with
        // an EMA before feeding the D term — otherwise the D term buzzes the heading.
        double dt = headingLockTimer.seconds();
        headingLockTimer.reset();
        if (firstFrame) {
            headingLockAngVelEma = 0.0;                 // fresh press → no stale rate
        } else if (!Double.isNaN(headingLockPrevHeading) && dt > 1e-4) {
            double dHeadDeg  = normalizeDeg(Math.toDegrees(h) - Math.toDegrees(headingLockPrevHeading));
            double angVelRaw = Math.toRadians(dHeadDeg) / dt;
            headingLockAngVelEma += HEADING_LOCK_ANGVEL_EMA * (angVelRaw - headingLockAngVelEma);
        }
        headingLockPrevHeading = h;

        // Pedro-style gain schedule: primary set far from target, secondary set near it (< ~9°).
        boolean near = Math.abs(errRad) < HEADING_SWITCH_RAD;
        double kP = near ? Constants.head2P : Constants.headP;
        double kD = near ? Constants.head2D : Constants.headD;
        double kF = near ? Constants.head2F : Constants.headF;

        // Deadband: once within a couple degrees, drop P and F so they don't buzz on tiny errors
        // (the D term still resists any drift/vibration). P+F drive toward 28°/152°; D opposes the spin.
        boolean inDeadband = Math.abs(Math.toDegrees(errRad)) < HEADING_LOCK_DEADBAND_DEG;
        double pTerm = inDeadband ? 0.0 : errRad * kP;
        // F only during the FAR approach (primary region). Near the target its sign-flip causes a
        // slow left/right hunt, so it's disabled there — P+D close the last few degrees.
        double fTerm = (inDeadband || near) ? 0.0 : Math.signum(errRad) * kF;
        double dTerm = -headingLockAngVelEma * kD * HEADING_LOCK_D_BOOST;
        double turnRaw = HEADING_LOCK_GAIN * (pTerm + dTerm + fTerm);
        turnRaw = Math.max(-HEADING_LOCK_MAX_POW, Math.min(HEADING_LOCK_MAX_POW, turnRaw));

        // Low-pass the OUTPUT so the turn power can't change abruptly loop-to-loop — this is what
        // actually stops the shaking (a stiff controller + drivetrain latency limit-cycles otherwise).
        if (firstFrame) headingLockTurnEma = 0.0;
        headingLockTurnEma += HEADING_LOCK_OUT_EMA * (turnRaw - headingLockTurnEma);
        double turn = headingLockTurnEma;

        // Desired FIELD velocity from the left stick (alliance-specific). Blue = red negated.
        double fieldVx, fieldVy;
        if (isRedAlliance) {
            fieldVx = -gamepad1.left_stick_y;  // stick up   → +X (right of field)
            fieldVy = -gamepad1.left_stick_x;  // stick left → +Y (up the field)
        } else {
            fieldVx =  gamepad1.left_stick_y;  // stick up    → −X (left of field)
            fieldVy =  gamepad1.left_stick_x;  // stick right → +Y (up the field)
        }

        // Field → robot frame (forward = along heading, lateral + = strafe left).
        double cos = Math.cos(h), sin = Math.sin(h);
        double forward = fieldVx * cos + fieldVy * sin;
        double left    = -fieldVx * sin + fieldVy * cos;

        follower.setTeleOpDrive(forward, left, turn, true);
    }

    /** Wrap an angle in degrees to (−180, 180]. */
    private static double normalizeDeg(double deg) {
        while (deg >  180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // ── Turret servo auto-aim / manual ───────────────────────────────────────

    /**
     * Called every loop. Gamepad1 dpad_left/right = manual angle trim (mirrors TurretController
     * behavior but in degrees instead of motor power). Auto-aim uses the same field→robot
     * coordinate transform as TurretAimer.calculateTargetAngle(), plus a vision EMA nudge.
     */
    private void updateServoTurret(Gamepad gamepad1) {
        boolean dpadLeft    = gamepad1.dpad_left;
        boolean dpadRight   = gamepad1.dpad_right;
        boolean manualActive = dpadLeft || dpadRight;

        if (manualActive) {
            if (!wasManualActive) {
                manualAngle = turretServo.getTargetAngle(); // latch current angle on first press
                dpadHoldTimer.reset();
                autoAimEnabled = false;
            }
            double degPerLoop = dpadHoldTimer.seconds() >= MANUAL_HOLD_SEC
                    ? MANUAL_DEG_FAST : MANUAL_DEG_SLOW;
            if (dpadLeft)  manualAngle -= degPerLoop;
            if (dpadRight) manualAngle += degPerLoop;
            turretServo.setTargetAngle(manualAngle);
            manualAngle = turretServo.getTargetAngle(); // keep clamped copy in sync

        } else if (wasManualActive) {
            // Dpad just released: store residual trim, re-enable auto-aim (except EMERGENCY)
            autoAimTrim = turretServo.getTargetAngle() - aimBaseAngle();
            if (teleOpMode != TeleOpMode.EMERGENCY) autoAimEnabled = true;
        }

        if (!manualActive && autoAimEnabled) {
            double aimTrim = isRedAlliance ? AIM_TRIM_RED : AIM_TRIM_BLUE;
            double angle   = aimBaseAngle() + autoAimTrim + aimTrim;

            // Camera ty → left/right angle (camera is 90° sideways)
            if (vision.hasTargetTag()) {
                visionSmoothedTy += VISION_TX_EMA * (vision.getTargetPitch() - visionSmoothedTy);
                angle += visionSmoothedTy;
            } else {
                visionSmoothedTy = 0.0;
            }

            turretServo.setTargetAngle(angle);
        }

        wasManualActive = manualActive;
    }

    /**
     * Base auto-aim angle before trims/vision. Uses the physics lead angle
     * (shoot-while-moving) when a valid solution exists this loop, otherwise the
     * static odometry aim. When stationary the two are identical; when too close
     * the physics solution is invalid so we fall back to the close-range handling
     * in calculateAimAngle().
     */
    private double aimBaseAngle() {
        return physicsActive ? ballistics.getTurretAngleDeg() : calculateAimAngle();
    }

    /**
     * Field→robot coordinate transform to the goal. Same math as TurretAimer.calculateTargetAngle().
     * Saves angle at 5–9" and holds it below 5" (odometry unreliable at very close range).
     */
    private double calculateAimAngle() {
        if (goalPose == null) return 0.0;
        Pose p = follower.getPose();
        if (p == null) return 0.0;

        double fieldDX = goalPose.getX() - p.getX();
        double fieldDY = goalPose.getY() - p.getY();
        double distance = Math.sqrt(fieldDX * fieldDX + fieldDY * fieldDY);

        if (distance >= 5.0 && distance <= 9.0) {
            double h  = p.getHeading();
            double rX =  fieldDX * Math.cos(h) + fieldDY * Math.sin(h);
            double rY = -fieldDX * Math.sin(h) + fieldDY * Math.cos(h);
            double ang = -Math.toDegrees(Math.atan2(rY, rX));
            savedCloseRangeAngle = Math.max(TurretServo.MIN_ANGLE, Math.min(TurretServo.MAX_ANGLE, ang));
        }

        if (distance < 5.0) {
            return Double.isNaN(savedCloseRangeAngle)
                    ? turretServo.getTargetAngle()
                    : savedCloseRangeAngle;
        }

        double h  = p.getHeading();
        double rX =  fieldDX * Math.cos(h) + fieldDY * Math.sin(h);
        double rY = -fieldDX * Math.sin(h) + fieldDY * Math.cos(h);
        double angle = -Math.toDegrees(Math.atan2(rY, rX));
        return Math.max(TurretServo.MIN_ANGLE, Math.min(TurretServo.MAX_ANGLE, angle));
    }

    /** Re-enable auto-aim and clear all manual trim. Call after a position reset. */
    public void enableAutoAim() {
        autoAimEnabled   = true;
        autoAimTrim      = 0.0;
        visionSmoothedTy = 0.0;
        savedCloseRangeAngle = Double.NaN;
    }

    public boolean isAutoAimEnabled() { return autoAimEnabled; }

    // ── Controllers (intake + shooter) ───────────────────────────────────────

    private void updateControllers(Gamepad gamepad1, Gamepad gamepad2) {
        if (gamepad2 == null) return;

        shooterController.gamepad  = gamepad2;
        shooterController.gamepad1 = gamepad1;
        shooterController.update(intake);

        intakeController.gamepad  = gamepad1;
        intakeController.gamepad1 = gamepad1;
        if (!shooterController.isShooting()) intakeController.update();

        // GP2 Options: emergency reset — shooter FSM + turret center + re-enable auto-aim
        if (gamepad2.options) {
            intake.off();
            shooter.reset();
            turretServo.returnToCenter();
            enableAutoAim();
            manualHoodMode = false;
            shooter.resetDeadzones();
        }
    }

    // ── Stop ─────────────────────────────────────────────────────────────────

    public void stop() {
        intake.off();
        shooter.off();
        vision.stop();
    }
}
