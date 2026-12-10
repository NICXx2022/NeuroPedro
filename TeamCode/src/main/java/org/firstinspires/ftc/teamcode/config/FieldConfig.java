package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class FieldConfig {
    public static Pose2D START_POSE = new Pose2D(DistanceUnit.INCH, 0.0, 0.0, AngleUnit.DEGREES, 0.0); // TODO: SET START POSE
    public static Vector2D LEFT_WALL_VEC = Vector2D.cartesian(1.0, 0.0);
    public static Vector2D RIGHT_WALL_VEC = Vector2D.cartesian(-1.0, 0.0);
    public static Vector2D FRONT_WALL_VEC = Vector2D.cartesian(0.0, 1.0);
    public static Vector2D BACK_WALL_VEC = Vector2D.cartesian(0.0, -1.0);
    public static double WALL_EDGE_LEN = 144; // INCHES
    public enum EDGES {
        LEFT,
        RIGHT,
        FRONT,
        BACK
    }
    public static Vector2D CLOSE_HIVE_POS = Vector2D.cartesian(-60.0, 48.0); //TODO: adjust
    public static Vector2D FAR_HIVE_POS = Vector2D.cartesian(-60.0, 96.0); //TODO: adjust
    public enum TARGET_HIVE {
        CLOSE_HIVE,
        FAR_HIVE
    }
}
