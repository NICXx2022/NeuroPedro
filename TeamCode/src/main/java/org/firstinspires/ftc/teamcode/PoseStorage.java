package org.firstinspires.ftc.teamcode;

/** Pozitia de la finalul autonomiei, preluata de TeleOp. Static => supravietuieste intre OpMode-uri. */
public final class PoseStorage {
    private PoseStorage() {}

    private static double[] last = null;   // { x in, y in, heading grade }

    public static void save(double xIn, double yIn, double headingDeg) {
        last = new double[]{ xIn, yIn, headingDeg };
    }

    /** Returneaza si sterge. null = nu exista. */
    public static double[] take() {
        double[] p = last;
        last = null;
        return p;
    }
}