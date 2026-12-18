package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * Flywheel speed and ball flight time by distance to the cell.
 *
 * Values are WoEN 17517's (converted from meters to inches). They were measured on
 * THEIR robot, with a hood.
 */
@Config
public class ShooterTable {
    /** Added to every speed from the table (ticks/sec). */
    public static double VELOCITY_BIAS = 35;

    public static double[] DISTANCE_IN = {29.33, 49.49, 71.02};
    public static double[] VELOCITY    = {1360, 1400, 1520};   // ticks/sec
    public static double[] FLIGHT_SEC  = {0.67, 0.58, 0.80};   // used to lead the shot while moving

    public static double velocity(double distance)   { return lookup(VELOCITY, distance) + VELOCITY_BIAS; }
    public static double flightTime(double distance) { return lookup(FLIGHT_SEC, distance); }

    /** Linear interpolation; holds the end values outside the table. */
    private static double lookup(double[] values, double distance) {
        int last = DISTANCE_IN.length - 1;
        if (distance <= DISTANCE_IN[0]) return values[0];
        if (distance >= DISTANCE_IN[last]) return values[last];
        int i = 0;
        while (distance > DISTANCE_IN[i + 1]) i++;
        double t = (distance - DISTANCE_IN[i]) / (DISTANCE_IN[i + 1] - DISTANCE_IN[i]);
        return values[i] + t * (values[i + 1] - values[i]);
    }
}
