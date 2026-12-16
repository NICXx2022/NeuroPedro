package org.firstinspires.ftc.teamcode.utility;

import com.pedropathing.math.Vector2D;

public class MathUtil {
    public static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
    public static double max(double[] arr) {
        double max = Double.NEGATIVE_INFINITY;
        for (double v : arr) max = Math.max(max, v);
        return max;
    }
    public static double min(double[] arr) {
        double min = Double.POSITIVE_INFINITY;
        for (double v : arr) min = Math.min(min, v);
        return min;
    }
    /** Unghi in grade adus in (-180, 180]. */
    public static double wrapDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
    public static double dotProduct(Vector2D v1, Vector2D v2) /* PRODUS SCALAR */ {
        return v1.x() * v2.x() + v1.y() * v2.y();
    }
    public static Vector2D rotateVec(Vector2D v, double degrees) {
        double rad = Math.toRadians(degrees);
        double cos = Math.cos(rad);
        double sin = Math.sin(rad);
        return Vector2D.cartesian(
                v.x() * cos - v.y() * sin,
                v.x() * sin + v.y() * cos
        );
    }
}