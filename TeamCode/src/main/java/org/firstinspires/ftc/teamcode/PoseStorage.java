package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Pozitia de la finalul autonomiei, pentru TeleOp. Static => ramane intre OpMode-uri. */
public final class PoseStorage {
    private PoseStorage() {}
    private static Pose last = null;

    public static void save(Pose p) { last = p; }

    /** Returneaza si sterge. null = autonomia n-a rulat. */
    public static Pose take() {
        Pose p = last;
        last = null;
        return p;
    }
}