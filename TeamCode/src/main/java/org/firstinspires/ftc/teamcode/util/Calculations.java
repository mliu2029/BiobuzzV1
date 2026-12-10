package org.firstinspires.ftc.teamcode.util;

public final class Calculations {
    private Calculations() { }

    public static double bearing(double x, double y, double headingRadians, HiveTarget target) {
        return normalize(Math.toDegrees(Math.atan2(target.y - y, target.x - x) - headingRadians));
    }

    // Wrap to [-180, 180).
    public static double normalize(double degrees) {
        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }


    public static double reachableAngle(double angle, double current, double min, double max) {
        double low = Math.ceil((min - angle) / 360);
        double high = Math.floor((max - angle) / 360);
        if (low > high) return Double.NaN;
        double turns = Math.max(low, Math.min(high, Math.rint((current - angle) / 360)));
        return angle + turns * 360;
    }

    public static double velocity(double distance) {
        return 6.29805 * distance + 3128.9;
    }

    public static double teleOpFlywheelRPM(double distance) {
        double d = Math.max(48.0, Math.min(83.0, distance));
        return ((0.00523697 * d - 0.511554) * d + 15.20947) * d + 3760.15672;
    }
}
