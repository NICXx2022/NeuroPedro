package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.HashMap;
import java.util.Map;

/**
 - pt debug wallahi — TOATE DISTANTELE DE TEREN SUNT IN INCH (exceptand offset-urile Pinpoint in mm).
 - Originea (0, 0) = coltul din stanga-jos al diagramei (+X dreapta, +Y sus).
 */
public final class RobotConfig {
    private RobotConfig() {}
    public static final String TRANSFER    = "turret";
    public static final String FLOWER_RAMP = "flowerRamp";
    public static final String PINPOINT    = "pinpoint";

    // =====================================================================
    // el pinpoint (offset-uri in mm fata de centrul robotului: stanga = +X, fata = +Y)
    // =====================================================================
    public static final double POD_X_OFFSET_MM = 0;
    public static final double POD_Y_OFFSET_MM = 0;
    public static final boolean POD_X_REVERSED  = true;    // la test, X mergea negativ inainte
    public static final boolean POD_Y_REVERSED  = false;

    // =====================================================================
    // TEREN & ZONE (INCH) — origine (0, 0) in coltul din STANGA-JOS
    // =====================================================================
    // Teren oficial 6x6 tile-uri, origine in coltul din stanga-jos.
    public static final double TILE_IN         = 23.5;   // TODO: masoara (de la o imbinare la urmatoarea)
    public static final double FIELD_WIDTH_IN  = 141.0;  // TODO: masoara perete-perete
    public static final double FIELD_HEIGHT_IN = 141.0;  // TODO: masoara perete-perete

    // Parcarea ALBASTRA (dreapta-jos: 590 x 590 mm)
    public static final double BLUE_PARK_X_MIN_IN    = 92.44;   // 2348 mm
    public static final double BLUE_PARK_X_MAX_IN    = 115.67;  // 2938 mm
    public static final double BLUE_PARK_Y_MIN_IN    = 0.0;     // 0 mm
    public static final double BLUE_PARK_Y_MAX_IN    = 23.23;   // 590 mm
    public static final double BLUE_PARK_CENTER_X_IN = 104.06;  // 2643 mm
    public static final double BLUE_PARK_CENTER_Y_IN = 11.61;   // 295 mm

    // Parcarea ROSIE (dreapta-sus: X 92.44..115.67, Y 69.49..92.72, centru 104.06, 81.10)

    // Pozitia de start (centrul parcarii albastre)
    // Dimensiuni robot (INCH). Lungime = fata-spate (intake -> spate), latime = stanga-dreapta.
    public static final double ROBOT_LENGTH_IN = 18.0;   // TODO: masoara
    public static final double ROBOT_WIDTH_IN  = 18.0;   // TODO: masoara

    // Start: spatele lipit de peretele din dreapta, muchia STANGA a robotului pe marginea de sus
    // a parcarii albastre, intake-ul spre peretele din stanga (heading 180).
    public static final double START_X_IN        = FIELD_WIDTH_IN - ROBOT_LENGTH_IN / 2.0;
    public static final double START_Y_IN        = BLUE_PARK_Y_MAX_IN + ROBOT_WIDTH_IN / 2.0;
    public static final double START_HEADING_DEG = 180.0;                  // 0 = orientat spre +X (dreapta)

    // =====================================================================
    // Stupuri (INCH, relativ la coltul din stanga-jos).
    // Index 0 = stupul de jos (patrat), Index 1 = stupul de sus (cerc).
    // =====================================================================
    public static final double[] TARGET_X = { 5.81,  5.81  };   // 147.5 mm (centrul stupului)
    public static final double[] TARGET_Y = { 24.33, 67.83 };   // jos = 618 mm, sus = 1723 mm

    // =====================================================================
    // AUTO-AIM
    // =====================================================================
    // 0 = fata, 180 = spate, 90 = st, -90 = dr
    public static final double SHOOTER_ANGLE_OFFSET_DEG = 0.0;
    public static final double KD_AIM = 0.01;   // amortizare, creste daca depaseste tinta
    public static final double KP_AIM = 0.02;
    public static final double MIN_AIM_POWER       = 0.12;
    public static final double MAX_AIM_POWER       = 0.6;
    public static final double AIM_TOLERANCE_DEG   = 1.5;
    public static final double AIM_STABLE_SECONDS  = 0.15;  // cd inainte de tragere
    public static final double MIN_AIM_DISTANCE_IN = 2.0;   // lim angle (~5 cm)
    // fara pinpoint (shoot and pray)
    public static final double DEFAULT_SHOT_DISTANCE_IN = 45.0; // ~114.3 cm

    // =====================================================================
    // RAMPA DE LA FLOARE
    // =====================================================================
    public static final boolean RAMP_REVERSED          = false;
    public static final double  RAMP_STOWED_POS        = 0.0;  // ridicat
    public static final double  RAMP_DEPLOYED_POS      = 0.5;  // sub bile
    public static final double  RAMP_SPEED_PER_SECOND  = 2.0;
    public static final boolean RAMP_STOW_ON_SHOT      = false; // ridica la tragere

    // =====================================================================
    // SECVENTA DE TRAGERE
    // =====================================================================
    public static final double PREPARE_TIMEOUT_SECONDS = 3.5;  // delta t gen
    public static final double FEED_SECONDS            = 1.5;  // el feedo transfer
    public static final double RECOVER_SECONDS         = 0.3;
    // true dupa ce fac tabelul
    public static final boolean SHOT_TABLE_CALIBRATED  = false;

    // =====================================================================
    // AUTONOMIE (INCH — remasoara punctele fata de noua origine din stanga-jos!)
    // =====================================================================
    public static final double AUTO_SCORE_X = 50.0, AUTO_SCORE_Y = 24.0, AUTO_SCORE_H = 0.0;
    public static final double AUTO_FLOWER_APPROACH_X = 82.0, AUTO_FLOWER_APPROACH_Y = 12.0, AUTO_FLOWER_APPROACH_H = 90.0;
    public static final double AUTO_FLOWER_COLLECT_X  = 83.0, AUTO_FLOWER_COLLECT_Y  = 28.0, AUTO_FLOWER_COLLECT_H  = 90.0;
    public static final int     AUTO_TARGET_INDEX     = 0;      // care hive
    public static final boolean AUTO_SHOOT_COLLECTED  = true;   // go back
    public static final double  AUTO_INTAKE_EXTRA_SECONDS = 1.0;
    public static final double  AUTO_MOVE_TIMEOUT_SECONDS = 5.0;

    // Controlerul de pozitie (in INCH)
    public static final double KP_DRIVE        = 0.08;  // rescalat pt inch (0.05 in cm ~= 0.12 in inch)
    public static final double KP_TURN         = 0.03;
    public static final double MAX_DRIVE_POWER = 0.4;
    public static final double COLLECT_POWER   = 0.2;   // slow la polen
    public static final double MAX_TURN_POWER  = 0.5;
    public static final double MIN_DRIVE_POWER = 0.15;
    public static final double MIN_TURN_POWER  = 0.15;
    public static final double POS_TOLERANCE_IN      = 1.0;
    public static final double HEADING_TOLERANCE_DEG = 3.0;
}