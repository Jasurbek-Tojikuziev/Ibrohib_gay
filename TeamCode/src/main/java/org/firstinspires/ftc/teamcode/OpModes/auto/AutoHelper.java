package org.firstinspires.ftc.teamcode.OpModes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;

import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Shooter;
import org.firstinspires.ftc.teamcode.SubSystems.TurretServo;

public class AutoHelper {
    private final Follower    follower;
    private final Shooter     shooter;
    private final Intake      intake;
    private final TurretServo turretServo;
    private final Timer       pathTimer;

    public AutoHelper(Follower follower, Shooter shooter,
                      Intake intake, TurretServo turretServo, Timer pathTimer) {
        this.follower    = follower;
        this.shooter     = shooter;
        this.intake      = intake;
        this.turretServo = turretServo;
        this.pathTimer   = pathTimer;
    }

    /** Fraction of a path's parametric T-value at which it counts as "done" (top-team 95% practice). */
    public static double PATH_DONE_T = 0.95;

    /**
     * Path is "done" at PATH_DONE_T (95%) of the parametric T-value, not full completion.
     * getCurrentTValue() returns the closest-point T while following, or 1.0 when the follower is
     * idle/done — so this also fires on completion and on a stuck-detect that ends the path.
     */
    public boolean pathDone(double minTime) {
        return follower.getCurrentTValue() > PATH_DONE_T && pathTimer.getElapsedTimeSeconds() >= minTime;
    }

    public boolean pathDoneAndIdle(double minTime) {
        return pathDone(minTime) && shooter.isIdle();
    }

    public boolean timePassed(double seconds) {
        return pathTimer.getElapsedTimeSeconds() >= seconds;
    }

    public void goToShootAtHeading(Pose shootPose, double turretAngle, double customHeading) {
        turretServo.setTargetAngle(turretAngle);
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), shootPose))
                        .setConstantHeadingInterpolation(customHeading)
                        .build(),
                true);
    }

    public void goToShoot(Pose shootPose, double turretAngle) {
        turretServo.setTargetAngle(turretAngle);
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), shootPose))
                        .setConstantHeadingInterpolation(shootPose.getHeading())
                        .build(),
                true);
    }

    public void goToShoot(Pose shootPose, double speed, double turretAngle) {
        turretServo.setTargetAngle(turretAngle);
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), shootPose))
                        .setConstantHeadingInterpolation(shootPose.getHeading())
                        .build(),
                speed, true);
    }

    public void goToShoot(Pose shootPose, double speed, double endTime, double turretAngle) {
        turretServo.setTargetAngle(turretAngle);
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), shootPose))
                        .setLinearHeadingInterpolation(follower.getPose().getHeading(), shootPose.getHeading(), endTime)
                        .build(),
                speed, true);
    }

    public void startCollect(PathChain path, double speed) {
        intake.on();
        follower.followPath(path, speed, true);
    }

    public void startCollect(PathChain path, double speed, double turretAngle) {
        turretServo.setTargetAngle(turretAngle);
        intake.on();
        follower.followPath(path, speed, true);
    }

    public void startCollect(Pose collectPose, double speed) {
        intake.on();
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), collectPose))
                        .setConstantHeadingInterpolation(collectPose.getHeading())
                        .build(),
                speed, true);
    }

    public void startCollect(Pose collectPose, double speed, double endTime) {
        intake.on();
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), collectPose))
                        .setLinearHeadingInterpolation(follower.getPose().getHeading(), collectPose.getHeading(), endTime)
                        .build(),
                speed, true);
    }

    public void startCollect(Pose collectPose, double speed, double endTime, double turretAngle) {
        turretServo.setTargetAngle(turretAngle);
        intake.on();
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), collectPose))
                        .setLinearHeadingInterpolation(follower.getPose().getHeading(), collectPose.getHeading(), endTime)
                        .build(),
                speed, true);
    }

    public void fireShot() {
        intake.off();
        shooter.startShoot();
    }
}
