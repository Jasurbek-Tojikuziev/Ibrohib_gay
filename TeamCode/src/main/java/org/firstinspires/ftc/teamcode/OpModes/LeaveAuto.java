package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.OpModes.auto.AutoBase;

/**
 * Minimal "leave" auto — drives straight forward 30 cm (~11.81") to clear the start line, then stops.
 * Shooter/turret stay idle (updateShooter overridden to a no-op) so nothing spins up.
 */
@Autonomous(name = "Leave (30cm)", group = "Autonomous")
public class LeaveAuto extends AutoBase {

    private static final double LEAVE_INCHES = 30.0 / 2.54; // 30 cm ≈ 11.81"

    private PathChain leavePath;

    @Override protected Pose getStartPose() { return new Pose(0, 0, 0); }

    /** Keep the flywheel/hood idle for a pure leave. */
    @Override protected void updateShooter() { /* no-op */ }

    @Override
    protected void buildPaths() {
        Pose start = getStartPose();
        // Forward = +X at heading 0.
        Pose end = new Pose(start.getX() + LEAVE_INCHES, start.getY(), start.getHeading());
        leavePath = follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setConstantHeadingInterpolation(start.getHeading())
                .build();
    }

    @Override
    protected void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(leavePath, true);
                setPathState(1);
                break;
            case 1:
                if (h.pathDone(0)) setPathState(-1); // done
                break;
            default:
                break;
        }
    }
}
