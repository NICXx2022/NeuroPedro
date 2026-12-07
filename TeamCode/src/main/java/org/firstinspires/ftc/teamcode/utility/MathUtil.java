package org.firstinspires.ftc.teamcode.utility;

public class MathUtil {
    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
