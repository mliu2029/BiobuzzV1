package org.firstinspires.ftc.teamcode.util;

public final class Calculations {
    private Calculations() { }

    public static double bearing(double x, double y, double headingRadians, HiveTarget target) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingRadians)) {
            return Double.NaN;
        }
        if (Math.hypot(target.x - x, target.y - y) < 1e-6) return Double.NaN;
        return normalize(Math.toDegrees(Math.atan2(target.y - y, target.x - x)
                - headingRadians));
    }

    public static double normalize(double degrees) {
        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }

    public static double reachableAngle(double angle, double current, double min, double max) {
        if (!Double.isFinite(angle) || !Double.isFinite(current)
                || !Double.isFinite(min) || !Double.isFinite(max) || min >= max) {
            return Double.NaN;
        }
        double low = Math.ceil((min - angle) / 360);
        double high = Math.floor((max - angle) / 360);
        if (low > high) return Double.NaN;
        double turns = Math.max(low, Math.min(high, Math.rint((current - angle) / 360)));
        return angle + turns * 360;
    }
    public static double velocity(double distance){
        return 6.29805 * distance + 3128.9;
    }

    public static double teleOpFlywheelRPM(double distance) {
        double clampedDistance = Math.max(48.0, Math.min(83.0, distance));
        return ((0.00523697 * clampedDistance - 0.511554) * clampedDistance + 15.20947)
                * clampedDistance + 3475.15672;
    }
}
