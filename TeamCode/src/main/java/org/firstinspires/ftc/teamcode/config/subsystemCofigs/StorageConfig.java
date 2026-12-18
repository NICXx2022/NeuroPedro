package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

/**
 * Senzorii de elemente + state machine-ul intake / gate / transfer.
 * Drum: intake (distance) -> GATE -> polen 1 (distance) -> [sortare nectar -> cutie N1/N2]
 *       -> polen 2 -> polen 3 -> polen 4 (color, doar prezenta) -> flywheel.
 * G407 = max 4 elemente controlate. Nectarul advers (G408) e treaba soferului; cutia doar avertizeaza.
 */
public class StorageConfig {
    // ---------------- nume in configuratia hardware (TODO: pune numele reale)
    public static final String   INTAKE_DIST_NAME   = "intakeDistance";   // gura intake-ului, INAINTE de gate
    public static final String   POLLEN1_DIST_NAME  = "pollen1";          // distance, imediat dupa gate
    public static final String[] POLLEN_COLOR_NAMES = { "pollen2", "pollen3", "pollen4" };  // dupa sortare, spre flywheel
    public static final String[] NECTAR_NAMES       = { "nectar1", "nectar2" };              // cutia de nectar
    public static final boolean USE_NECTAR_SENSORS = false;   // false = senzorii din cutie nu sunt folositi (nici in configuratie)
    public static final int MAX_CONTROLLED = 4;   // G407

    // ---------------- prezenta (TODO: calibreaza cu "Test Senzori")
    public static final double INTAKE_DIST_THRESHOLD_CM  = 8.0;   // sub atat = element la gura intake-ului
    public static final double POLLEN1_DIST_THRESHOLD_CM = 8.0;   // sub atat = polen la pozitia 1
    public static final double SLOT_DIST_THRESHOLD_CM    = 4.0;   // color sensor (REV V3): sub atat = loc ocupat
    public static final double SLOT_ALPHA_THRESHOLD      = 0.15;  // doar daca color sensorul NU are distanta
    public static final double PRESENT_CONFIRM_SECONDS   = 0.03;
    public static final double ABSENT_CONFIRM_SECONDS    = 0.15;  // acopera golurile dintre senzori
    public static final double POLLEN1_ABSENT_SECONDS    = 0.05;  // scurt: nectarul trece pe aici si cade in cutie
    public static final double PARKED_SECONDS            = 0.35;  // la intake atat timp => e tinut acolo, nu doar trece
    public static final double FULL_SPIT_SECONDS = 3.0;   // la 4 elemente: intake invers atat timp, apoi oprit

    // ---------------- culoare (doar cutia), HUE in grade 0..360 (TODO: calibreaza)
    public static final int    COLOR_CONFIRM_READS = 2;
    public static final float  COLOR_GAIN     = 4.0f;
    public static final double MIN_SATURATION = 0.25;
    public static final double YELLOW_HUE_MIN = 40.0,  YELLOW_HUE_MAX = 110.0;
    public static final double BLUE_HUE_MIN   = 190.0, BLUE_HUE_MAX   = 260.0;
    public static final double RED_HUE_BELOW  = 25.0,  RED_HUE_ABOVE  = 330.0;   // rosu: hue < 25 sau > 330

    // ---------------- al 5-lea element
    public static final double FIFTH_CONFIRM_SECONDS = 0.25;  // plin + ceva la intake atat timp => e al 5-lea
    public static final double EJECT_OUT_MIN_SECONDS = 0.3;   // intake invers, gate inchis
    public static final double EJECT_OUT_MAX_SECONDS = 1.0;
    public static final double AFTER_EJECT_PAUSE_SECONDS = 0.5;
}