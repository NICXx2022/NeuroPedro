package org.firstinspires.ftc.teamcode.utility;

public final class MathUtil {
    private MathUtil() {}

    public static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    /** Unghi in grade adus in (-180, 180]. */
    public static double wrapDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    /** Unghi in radiani adus in (-PI, PI]. */
    public static double wrapRad(double rad) {
        rad %= 2.0 * Math.PI;
        if (rad > Math.PI) rad -= 2.0 * Math.PI;
        if (rad <= -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }
}