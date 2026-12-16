package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFSCoefficients;

/**
 * Tureta. Unghiuri in GRADE, relativ la robot, + = trigonometric (spre STANGA, vazut de sus).
 * Zero = pozitia turetei cand s-a pus bateria -> tureta la 0 INAINTE de alimentare.
 */
public class TurretOrientationConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    public static final String LEFT_SENSOR_NAME  = "leftMagneticSensor";
    public static final String RIGHT_SENSOR_NAME = "rightMagneticSensor";
    public static final boolean USE_MAGNETIC_SENSORS = false;   // true doar daca sunt in configuratia hardware

    // Verificat: rotita antiorar (spre stanga) => unghiul creste. Puter
    // e pozitiva => spre STANGA.
    public static final DcMotor.Direction TURRET_ORIENTATION_DIR = DcMotor.Direction.FORWARD;

    // Ticks pentru o tura COMPLETA a turetei: motor 6000 RPM (28 ticks/tura), pinion 9 / coroana 176.
    public static final double TURRET_TICKS_PER_REV = 28.0 * 176.0 / 9.0;   // ~547.6

    // Unde arata tureta (shooter-ul) la 0, fata de FATA robotului (+ = spre stanga):
    //   0 = in fata, 90 = spre stanga, 180 = in spate, -90 = spre dreapta.
    // TODO: verifica pe robot. Daca tracking-ul rateaza mereu cu acelasi unghi, corecteaza aici cu el.
    public static final double TURRET_ZERO_OFFSET_DEG = 90.0;

    // ---------------- range si siguranta
    public static final double RANGE_OF_MOTION       = 420.0;  // total, jumatate in fiecare parte
    public static final double SOFT_LIMIT_MARGIN_DEG = 5.0;    // nu se apropie la mai putin de atat de capatul real
    public static final double LIMIT_SLOWDOWN_DEG    = 20.0;   // spre capat, puterea scade la 0 pe ultimele 20 de grade
    public static final boolean ENABLE_PREUNWIND     = true;   // unwind din timp cand nu se trage
    public static final double PREUNWIND_START_DEG   = 190.0;  // peste atat, daca exista alternativa, trece pe partea cealalta
    public static final double UNWIND_THRESHOLD_DEG  = 90.0;   // eroare peste atat = UNWINDING (nu e gata de tras)

    public static final double STALL_POWER            = 0.25;  // peste puterea asta... (sub MAX_POWER, altfel nu s-ar detecta)
    public static final double STALL_MIN_MOVE_DEG     = 2.0;   // ...daca nu s-a miscat nici atat...
    public static final double STALL_SECONDS          = 0.5;   // ...in atat timp => blocaj, motorul se opreste
    public static final double STALL_COOLDOWN_SECONDS = 1.0;

    // ---------------- control (TODO: tune pe robot)
    public static final PIDFSCoefficients PIDFS = new PIDFSCoefficients(0.03, 0.0, 0.002, 0.0, 0.06);
    // feedforward: putere pe (grad/s) de rotatie a robotului. ~1800 grad/s = viteza turetei la putere 1
    // (6000 RPM / (176/9) ~ 307 RPM). Daca ramane in urma la rotiri, creste; daca o ia inainte, scade.
    public static final double TURRET_KV           = 1.0 / 1800.0;
    public static final double MAX_POWER           = 0.3;   // pt teste: tureta e foarte rapida. Creste dupa ce merge bine.
    public static final double TOLERANCE_DEG       = 1.5;
    public static final double STATIC_DEADBAND_DEG = 0.75;
    public static final double AIM_STABLE_SECONDS  = 0.1;
}