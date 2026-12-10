package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

/** Unghiurile turetei: GRADE, relativ la fata robotului, + = trigonometric (spre stanga). */
public class TurretOrientationConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    public static final String LEFT_SENSOR_NAME  = "leftMagneticSensor";
    public static final String RIGHT_SENSOR_NAME = "rightMagneticSensor";
    // false = zero-ul e pozitia turetei cand s-a pus bateria (tureta INAINTE la pornire!)
    // true  = cauta zero-ul cu senzorii magnetici la fiecare pornire
    public static final boolean USE_MAGNETIC_SENSORS = false;

    // TODO: TEST - putere POZITIVA trebuie sa roteasca tureta spre STANGA. Daca nu, inverseaza.
    public static final DcMotor.Direction TURRET_ORIENTATION_DIR = DcMotor.Direction.FORWARD;

    // TODO: raportul motor -> tureta (1.0 daca motorul e direct pe tureta)
    // Ticks pentru o tura COMPLETA a turetei. Calculat: 537.7 (motor 312 RPM) * 176 / 9 = ~10515.
    // TODO: masoara exact - roteste tureta 360 de grade si citeste "ticks" din telemetrie.
    public static final double TURRET_TICKS_PER_REV = 537.7 * 176.0 / 9.0;

    public enum CALIBRATION_STATE { CALIBRATING, CALIBRATED, FAILED }
    public enum TURRET_ORIENTATION_STATE { INITIALIZING, ADJUSTING, UNWINDING, READY, FAILED }

    // TODO: TUNE (putere / grad)
    public static final PIDFCoefficients PD_COEFFICIENTS = new PIDFCoefficients(0.02, 0.0, 0.001, 0.0); // TODO: TUNE
    public static final double MAX_POWER = 1.0;
    public static final double TURRET_ORIENTATION_TOLERANCE = 1.0;   // ~29 ticks/grad, se poate mai precis
    public static final double LIMIT_SLOWDOWN_DEG = 15.0;

    public static final double RANGE_OF_MOTION = 420.0;       // TOTAL, jumatate in fiecare parte
    public static final double UNWIND_THRESHOLD_DEG = 90.0;   // eroare peste asta = unwind, nu trage

    // Calibrare: cat se poate abate de la pozitia de PORNIRE, in fiecare parte.
    // SIGURANTA: porneste tureta cu fata aproximativ inainte.
    public static final double MAX_CALIBRATION_POWER = 0.15;
    public static final double CALIBRATION_SEARCH_DEG = 60.0;

    // Pozitiile senzorilor (nefolosite inca)
    public static final double LEFT_SENSOR_OFFSET  = 30.0;  // TODO
    public static final double RIGHT_SENSOR_OFFSET = 30.0;  // TODO
}