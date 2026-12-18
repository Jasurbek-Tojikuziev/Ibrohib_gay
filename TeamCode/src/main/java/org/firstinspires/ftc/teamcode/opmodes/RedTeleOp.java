package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red", group = "TeleOp")
public class RedTeleOp extends BaseTeleOp {
    // Set on play. Dpad down also returns here until a separate reset position is chosen.
    private static final Pose START_POSE = new Pose(54.9, 8.0, Math.toRadians(90));

    public RedTeleOp() {
        super(true, START_POSE);
    }
}
