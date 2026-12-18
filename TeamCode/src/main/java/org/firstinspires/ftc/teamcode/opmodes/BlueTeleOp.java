package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue", group = "TeleOp")
public class BlueTeleOp extends BaseTeleOp {
    // Set on play. Dpad down also returns here until a separate reset position is chosen.
    private static final Pose START_POSE = new Pose(78.8, 8.0, Math.toRadians(90));

    public BlueTeleOp() {
        super(false, START_POSE);
    }
}
