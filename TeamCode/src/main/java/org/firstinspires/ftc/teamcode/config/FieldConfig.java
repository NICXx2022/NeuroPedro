package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Teren oficial 6x6 tile-uri, 141 x 141 in. Origine (0, 0) = coltul din STANGA-JOS.
 * +X = dreapta, +Y = sus. Heading: 0 = spre +X, pozitiv = trigonometric (conventia Pedro).
 */
public class FieldConfig {
    public static double WALL_EDGE_LEN = 141.5; // INCH

    // Pozitia CENTRULUI robotului la start: lipit de coltul STANGA-JOS, cu fata spre peretele din dreapta (+X).
    // Lungimea robotului e pe X, latimea pe Y (RobotConfig.ROBOT_LEN / ROBOT_WIDTH - pune dimensiunile reale!).
    public static Pose2D START_POSE = new Pose2D(DistanceUnit.INCH,
            RobotConfig.ROBOT_LEN / 2.0, RobotConfig.ROBOT_WIDTH / 2.0, AngleUnit.DEGREES, 0.0);

    public static Vector2D LEFT_WALL_VEC  = Vector2D.cartesian(1.0, 0.0);
    public static Vector2D RIGHT_WALL_VEC = Vector2D.cartesian(-1.0, 0.0);
    public static Vector2D FRONT_WALL_VEC = Vector2D.cartesian(0.0, 1.0);
    public static Vector2D BACK_WALL_VEC  = Vector2D.cartesian(0.0, -1.0);

    public enum EDGES { LEFT, RIGHT, FRONT, BACK }

    // Cosurile ALBASTRE, masurate fata de coltul stanga-jos (punctul in care trebuie sa intre bila).
    public static Vector2D BLUE_LOW_HIVE_POS  = Vector2D.cartesian(74.0, 43.0);   // jos  (PATRAT)
    public static Vector2D BLUE_HIGH_HIVE_POS = Vector2D.cartesian(74.0, 84.0);   // sus  (CERC)

    // Cosurile ROSII (folosite de autonomie; TODO: remasoara ca pe cele albastre).
    public static Vector2D CLOSE_HIVE_POS = Vector2D.cartesian(56.0, 58.0);   // cosul de jos
    public static Vector2D FAR_HIVE_POS   = Vector2D.cartesian(56.0, 85.0);   // cosul de sus
    public enum TARGET_HIVE { CLOSE_HIVE, FAR_HIVE }
}