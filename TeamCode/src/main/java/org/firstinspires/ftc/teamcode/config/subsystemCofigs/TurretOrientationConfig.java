package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFSCoefficients;

/**
 * Tureta. Unghiuri in GRADE, relativ la robot, + = trigonometric (spre STANGA, vazut de sus).
 * Zero = pozitia turetei cand s-a pus bateria -> tureta la 0 INAINTE de alimentare.
 * TODO: inlocuieste cu versiunea colegului cand o pune pe master (valorile de aici sunt din config-ul vechi).
 */
public class TurretOrientationConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    public static final String LEFT_SENSOR_NAME  = "leftMagneticSensor";
    public static final String RIGHT_SENSOR_NAME = "rightMagneticSensor";
    public static final boolean USE_MAGNETIC_SENSORS = false;   // true doar daca sunt in configuratia hardware

    // Verificat: rotita antiorar (spre stanga) => unghiul creste. Puterea pozitiva => spre STANGA.
    public static final DcMotor.Direction TURRET_ORIENTATION_DIR = DcMotor.Direction.FORWARD;

    // ---------------- encoder (folosite de TurretOrientation)
    public static final double MOTOR_TPR  = 28.0;          // ticks pe tura de motor (6000 RPM)
    public static final double GEAR_RATIO = 176.0 / 9.0;   // coroana 176 / pinion 9
    // Ticks pentru o tura COMPLETA a turetei (~547.6)
    public static final double TURRET_TICKS_PER_REV = MOTOR_TPR * GEAR_RATIO;

    // Unde arata tureta (shooter-ul) la 0, fata de FATA robotului (+ = spre stanga):
    //   0 = in fata, 90 = spre stanga, 180 = in spate, -90 = spre dreapta.
    public static final double TURRET_ZERO_OFFSET_DEG = 90.0;

    // ---------------- starea turetei (folosita de TurretOrientationController)
    public enum TURRET_ORIENTATION_STATE { TRACKING, MANUAL }
    public static final TURRET_ORIENTATION_STATE DEFAULT_TURRET_ORIENTATION_STATE = TURRET_ORIENTATION_STATE.TRACKING;

    // ---------------- range si siguranta
    public static final double RANGE_OF_MOTION       = 420.0;  // total, jumatate in fiecare parte
    public static final double SOFT_LIMIT_MARGIN_DEG = 5.0;
    public static final double LIMIT_SLOWDOWN_DEG    = 20.0;
    public static final boolean ENABLE_PREUNWIND     = true;
    public static final double PREUNWIND_START_DEG   = 190.0;
    public static final double UNWIND_THRESHOLD_DEG  = 90.0;

    public static final double STALL_POWER            = 0.25;
    public static final double STALL_MIN_MOVE_DEG     = 2.0;
    public static final double STALL_SECONDS          = 0.5;
    public static final double STALL_COOLDOWN_SECONDS = 1.0;

    // ---------------- control (TODO: tune pe robot)
    public static final PIDFSCoefficients PIDFS = new PIDFSCoefficients(0.03, 0.0, 0.002, 0.0, 0.06);
    public static final double TURRET_KV           = 1.0 / 1800.0;
    public static final double MAX_POWER           = 0.3;   // pt teste: tureta e foarte rapida
    public static final double TOLERANCE_DEG       = 1.5;
    public static final double STATIC_DEADBAND_DEG = 0.75;
    public static final double AIM_STABLE_SECONDS  = 0.1;

    // ---------------- aceleasi valori, cu numele folosite de TurretOrientationController
    public static final PIDFSCoefficients PD_COEFFICIENTS       = PIDFS;
    public static final double TURRET_ORIENTATION_TOLERANCE     = TOLERANCE_DEG;
    public static final double TURRET_ORIENTATION_DEADBAND      = STATIC_DEADBAND_DEG;
    public static final double MAX_ORIENTATION_POWER            = MAX_POWER;
}