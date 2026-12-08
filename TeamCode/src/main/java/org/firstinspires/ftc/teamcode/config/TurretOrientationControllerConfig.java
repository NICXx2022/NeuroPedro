package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

/** Unghiurile turetei: GRADE, relativ la fata robotului, + = trigonometric (spre stanga). */
public class TurretOrientationControllerConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    public static final String LEFT_SENSOR_NAME  = "leftMagneticSensor";
    public static final String RIGHT_SENSOR_NAME = "rightMagneticSensor";

    // TODO: TEST — putere POZITIVA trebuie sa roteasca tureta spre STANGA. Daca nu, inverseaza.
    public static final DcMotor.Direction TURRET_ORIENTATION_DIR = DcMotor.Direction.FORWARD;

    // TODO: raportul motor -> tureta (ex. pinion 20 dinti, coroana 100 dinti => 5.0)
    public static final double GEAR_RATIO = 1.0;

    public enum CALIBRATION_STATE { CALIBRATING, CALIBRATED, FAILED }
    public enum TURRET_ORIENTATION_STATE { INITIALIZING, ADJUSTING, UNWINDING, READY, FAILED }

    // TODO: TUNE (putere / grad)
    public static final PIDFCoefficients PD_COEFFICIENTS = new PIDFCoefficients(0.01, 0.0, 0.0005, 0.0);
    public static final double MAX_POWER = 0.6;
    public static final double TURRET_ORIENTATION_TOLERANCE = 2.0;   // grade

    public static final double RANGE_OF_MOTION = 420.0;       // TOTAL, jumatate in fiecare parte. TODO: masoara
    public static final double UNWIND_THRESHOLD_DEG = 90.0;   // eroare peste asta = unwind, nu trage

    // Calibrare: cat se poate abate de la pozitia de PORNIRE, in fiecare parte.
    // SIGURANTA: tureta trebuie pornita la cel mult (RANGE/2 - CALIBRATION_SEARCH_DEG) de zero,
    // adica la 150 de grade cu valorile astea. In practica: porneste-o cu fata aproximativ inainte.
    public static final double MAX_CALIBRATION_POWER = 0.15;
    public static final double CALIBRATION_SEARCH_DEG = 60.0;

    // Pozitiile senzorilor (nefolosite inca — depind de cum sunt montati)
    public static final double LEFT_SENSOR_OFFSET  = 30.0;  // TODO
    public static final double RIGHT_SENSOR_OFFSET = 30.0;  // TODO
}