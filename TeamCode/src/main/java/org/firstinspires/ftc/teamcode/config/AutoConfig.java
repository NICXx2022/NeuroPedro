package org.firstinspires.ftc.teamcode.config;

/**
 * Punctele autonomiei pentru ROSU. Coordonate ca in visualizer: origine stanga-jos, INCH,
 * heading in GRADE (0 = spre +X, 90 = sus). Fata robotului = intake-ul.
 * ALBASTRU = automat, prin simetrie fata de centrul terenului: (x, y, h) -> (L - x, L - y, h + 180).
 * La start celula de JOS a hive-ului rosu e sus (are cele 3 nectar) -> primul tip acolo, apoi celula de SUS.
 * Punctele = CENTRUL robotului (nu poate fi mai aproape de perete de ~jumatate din robot).
 */
public final class AutoConfig {
    private AutoConfig() {}

    // { x, y, heading }
    public static final double[] START_BOTTOM = { 56.0,   9.0,  90.0 };   // spatele lipit de peretele de jos, sub celula cu 3 nectar
    public static final double[] START_TOP    = { 60.0, 132.5, 270.0 };   // spatele lipit de peretele de sus

    // ---------------- scenariul 3A (traseul din visualizer)
    public static final double[] SHOOT_BOTTOM = { 55.75, 19.75, 180.0 };  // dezlipit de perete; trage -> tip 1
    public static final double[] SHOOT_2      = { 40.75, 118.75, 90.0 };  // shot position 2: trage in celula de sus
    public static final double[] FLOWER_LEFT_APPROACH = { 22.75, 46.75, 180.0 };   // in fata florii de pe peretele stang
    public static final double[] FLOWER_LEFT_COLLECT  = { 11.0,  46.75, 180.0 };
    public static final double[] SHOOT_MID    = { 22.75, 46.75, 180.0 };  // iese din floare (si trage, daca e in build)
    public static final double[] WAYPOINT_TOP = { 40.75, 118.75, 90.0 };  // ocoleste hive-ul pe stanga
    public static final double[] FLOWER_TOP_APPROACH  = { 46.75, 118.75, 90.0 };   // sub floarea de pe peretele de sus
    public static final double[] FLOWER_TOP_COLLECT   = { 46.75, 130.0,  90.0 };
    public static final double[] SHOOT_HIGH   = { 46.75, 118.75, 90.0 };  // iese din floare si trage -> tip 2
    public static final double[] PARK         = { 10.0, 107.0,  90.0 };   // zona rosie de la peretele din stanga

    // ---------------- folosite de celelalte scenarii
    public static final double[] SHOOT_TOP    = { 56.0, 106.0, 270.0 };   // deasupra cosului rosu, cu fata in jos (start sus)
    public static final double[] SHOOT_LEFT   = { 30.0,  75.0,   0.0 };   // in stanga cosului rosu

    // ---------------- deplasare
    public static final double PARK_BY_SECONDS         = 25.0;   // dupa atat lasa tot si parcheaza
    public static final double MOVE_TIMEOUT_SECONDS    = 2.5;    // un pas de deplasare dureaza maxim atat
    public static final double DRIVE_DONE_TOLERANCE_IN = 1.5;    // la atat de tinta, pasul de deplasare e gata

    // ---------------- colectare din floare
    public static final double COLLECT_POWER           = 0.3;    // inaintarea in floare
    public static final double COLLECT_TIMEOUT_SECONDS = 2.5;    // cat incearca sa ajunga in punctul de colectare
    public static final double COLLECT_EXTRA_SECONDS   = 1.0;    // cat mai sta in floare (se termina mai devreme, vezi jos)
    public static final double COLLECT_IDLE_SECONDS    = 0.6;    // fara bila noua atat timp (dupa macar una) => gata
    public static final double COLLECT_PUSH_POWER      = 0.15;   // cat impinge in floare cat sta acolo
    public static final double WIGGLE_DEG          = 12.0;       // cat se roteste stanga-dreapta (grade)
    public static final double WIGGLE_HZ           = 2.0;        // de cate ori pe secunda
    public static final double WIGGLE_KP           = 0.03;       // cat de tare urmareste rotirea
    public static final double WIGGLE_MAX_TURN     = 0.4;
    public static final double WIGGLE_STRAFE_POWER = 0.0;        // > 0 = si stanga-dreapta lateral (ex. 0.15)

    // ---------------- tragere
    public static final double  SHOT_PREPARE_TIMEOUT     = 1.0;   // asteapta tureta (si flywheel-ul, daca e cerut); apoi trage oricum
    public static final boolean REQUIRE_FLYWHEEL_READY   = false; // true dupa ce flywheel-ul are kF si ajunge la viteza
    public static final double  SHOT_GATE_OPEN_SECONDS   = 0.15;  // gate-ul turetei se deschide, apoi porneste transferul
    public static final double  SHOT_FEED_SECONDS        = 2.0;   // limita maxima de alimentare la o tragere
    public static final double  SHOT_EMPTY_EXTRA_SECONDS = 0.3;   // dupa ce senzorii arata robotul gol, mai alimenteaza atat

    public static final double DEFAULT_WAIT_SECONDS    = 8.0;    // scenariul 2: secunda la care pleaca
}