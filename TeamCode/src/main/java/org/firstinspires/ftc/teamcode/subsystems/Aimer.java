package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Turret aiming and shooting while moving, ported from WoEN 17517
 * (https://github.com/WoEN239/Biobuzz17517, modules/turret/Turret.kt).
 *
 * FIELD FRAME (Pedro): inches, (0,0) = corner on the audience's left, +x to the right,
 * +y away from the audience, heading 0 = +x, counter-clockwise positive.
 * Red is the left half (x &lt; 72), blue is the right half.
 *
 * Each alliance's hive has two cells. The one facing the far wall or the audience is picked by
 * which half (y above or below 72) the robot is in. "Flower" cell = the one facing a flower:
 * red flower cell is on the far side (+y), blue flower cell is on the audience side.
 *
 * The math runs in WoEN's own frame (origin at field center, cells along X, hive at negative Y),
 * so both alliances share it. Only rotation is applied going in, so angles stay correct.
 */
public class Aimer {

    public enum Target { RED_CELL, RED_FLOWER_CELL, BLUE_CELL, BLUE_FLOWER_CELL }

    private static final double CENTER = 72.0;
    private static final double IN_PER_M = 39.3701;

    // WoEN's field geometry (they use meters). X is mirrored to pick the cell.
    private static final double AIM_X  =  0.25   * IN_PER_M;
    private static final double AIM_Y  = -0.3548 * IN_PER_M;
    private static final double FACE_X =  0.475  * IN_PER_M;
    private static final double FACE_Y = -0.34   * IN_PER_M;
    private static final double FACE_HALF_WIDTH = 0.17 * IN_PER_M;
    private static final double OFFSET_ALPHA = Math.toRadians(30);

    /** Turret pivot distance forward of the robot's center, in inches (negative = behind). */
    public static double TURRET_FORWARD_OFFSET_IN = 0.0;
    /** How strongly robot velocity shifts the aim point. 0 turns shooting-on-the-move off. */
    public static double LEAD_GAIN = 1.0;

    public static class Solution {
        public Target target;
        public double turretDeg;          // relative to robot front, right = positive
        public double velocity;           // flywheel ticks/sec
        public double distanceIn;         // to the (lead-compensated) aim point
        public double aimFieldX, aimFieldY;
    }

    public static Solution solve(boolean red, double x, double y, double heading,
                                 double vx, double vy) {
        // Field frame -> WoEN frame
        double rx = red ? -(y - CENTER) : (y - CENTER);
        double ry = red ? (x - CENTER) : -(x - CENTER);
        double h = heading + (red ? Math.PI / 2 : -Math.PI / 2);
        double velX = red ? -vy : vy;
        double velY = red ? vx : -vx;

        double turretX = rx + TURRET_FORWARD_OFFSET_IN * Math.cos(h);
        double turretY = ry + TURRET_FORWARD_OFFSET_IN * Math.sin(h);

        double side = turretX > 0 ? 1 : -1;
        double aimX = AIM_X * side, aimY = AIM_Y;
        double faceCenterX = FACE_X * side;
        double faceX = faceCenterX;
        double faceY = FACE_Y + (turretY > aimY ? FACE_HALF_WIDTH : -FACE_HALF_WIDTH);

        // Between the two cell faces there is no shot; aim as if level with the face.
        boolean between = Math.abs(turretX) <= FACE_X;
        double calcX = between ? faceX : turretX;
        double calcY = turretY;

        // If the robot sees the cell at too sharp an angle, move the aim point toward the opening.
        double alpha = wrap(Math.atan2(calcY - faceY, calcX - faceX)
                - Math.atan2(calcY - aimY, calcX - aimX))
                * (calcY > aimY ? 1 : -1) * -side;

        double shootX = aimX, shootY = aimY;
        if (alpha <= 0) {
            double a = Math.PI / 2 - OFFSET_ALPHA * (calcY > aimY ? 1 : -1);
            double k = Math.tan(Math.PI / 2 + (calcX > 0 ? a : -a));
            double p2x = faceCenterX;
            double p2y = k * faceCenterX + (aimY - aimX * k);

            // Intersection of line (p2 -> aim) with line (robot -> face point)
            double delta = (aimX - p2x) * (faceY - calcY) - (aimY - p2y) * (faceX - calcX);
            if (Math.abs(delta) < 0.0001) delta += 0.0001;
            double t = ((calcX - p2x) * (faceY - calcY) - (calcY - p2y) * (faceX - calcX)) / delta;

            shootX = clamp(p2x + t * (aimX - p2x), Math.min(p2x, aimX), Math.max(p2x, aimX));
            shootY = clamp(p2y + t * (aimY - p2y), Math.min(aimY, p2y), Math.max(aimY, p2y));
        }

        // Shooting while moving: shift the aim point against the robot's velocity by the
        // ball's flight time. The time depends on the distance, so refine a few times.
        double pointX = shootX, pointY = shootY;
        for (int i = 0; i < 3; i++) {
            double time = ShooterTable.flightTime(Math.hypot(pointX - calcX, pointY - calcY));
            pointX = shootX - velX * LEAD_GAIN * time;
            pointY = shootY - velY * LEAD_GAIN * time;
        }

        double dx = pointX - calcX, dy = pointY - calcY;

        Solution s = new Solution();
        boolean flower = side < 0;
        s.target = red ? (flower ? Target.RED_FLOWER_CELL : Target.RED_CELL)
                       : (flower ? Target.BLUE_FLOWER_CELL : Target.BLUE_CELL);
        s.distanceIn = Math.hypot(dx, dy);
        s.velocity = ShooterTable.velocity(s.distanceIn);
        s.turretDeg = -Math.toDegrees(wrap(Math.atan2(dy, dx) - h));
        s.aimFieldX = CENTER + (red ? pointY : -pointY);
        s.aimFieldY = CENTER + (red ? -pointX : pointX);
        return s;
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
