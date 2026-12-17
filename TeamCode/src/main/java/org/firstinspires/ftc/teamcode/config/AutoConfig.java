package org.firstinspires.ftc.teamcode.config;

/**
 * Punctele autonomiei pentru ROSU. Coordonate ca in visualizer: origine stanga-jos, INCH,
 * heading in GRADE (0 = spre +X, 90 = sus). Fata robotului = intake-ul.
 * ALBASTRU = automat, prin simetrie fata de centrul terenului: (x, y, h) -> (L - x, L - y, h + 180).
 * La start celula de JOS a hive-ului rosu e sus (are cele 3 nectar) -> primul tip acolo, apoi celula de SUS.
 * TODO: toate punctele sunt estimate din desen - verifica in visualizer / pe teren.
 */
public final class AutoConfig {
    private AutoConfig() {}

    // { x, y, heading }
    public static final double[] START_BOTTOM = { 53.0,   9.0,  90.0 };   // spatele lipit de peretele de jos
    public static final double[] START_TOP    = { 60.0, 132.5, 270.0 };   // spatele lipit de peretele de sus

    public static final double[] SHOOT_BOTTOM = { 53.0,  16.0,  90.0 };   // 7 in in fata startului: dezlipit de perete, trage tip 1
    public static final double[] SHOOT_HIGH   = { 50.0, 108.0,  90.0 };   // sub floarea de sus, cu fata in sus: trage in celula de sus
    public static final double[] SHOOT_TOP    = { 56.0, 106.0, 270.0 };   // deasupra cosului rosu, cu fata in jos (start sus)
    public static final double[] SHOOT_LEFT   = { 30.0,  75.0,   0.0 };   // in stanga cosului rosu

    public static final double[] FLOWER_LEFT_APPROACH = { 26.0,  47.0, 180.0 };   // in fata florii de pe peretele stang
    public static final double[] FLOWER_LEFT_COLLECT  = { 11.0,  47.0, 180.0 };
    public static final double[] FLOWER_TOP_APPROACH  = { 46.0, 114.0,  90.0 };   // sub floarea de pe peretele de sus
    public static final double[] FLOWER_TOP_COLLECT   = { 46.0, 130.0,  90.0 };

    public static final double[] PARK = { 10.0, 105.0, 90.0 };   // zona rosie de la peretele din stanga

    // ---------------- timpi si puteri
    public static final double PARK_BY_SECONDS         = 25.0;   // dupa atat lasa tot si parcheaza (poti muta la ~27 daca tip 2 nu incape)
    public static final double MOVE_TIMEOUT_SECONDS    = 4.0;
    public static final double COLLECT_POWER           = 0.3;    // inaintarea in floare
    public static final double COLLECT_TIMEOUT_SECONDS = 2.5;
    public static final double COLLECT_EXTRA_SECONDS   = 1.0;    // sta pe loc cu intake-ul pornit
    public static final double SHOT_PREPARE_TIMEOUT    = 2.5;    // asteapta aim + flywheel; dupa atat trage oricum
    public static final double SHOT_FEED_SECONDS       = 2.0;    // cat merge transferul (scade dupa calibrare, ~1-1.2)
    public static final double DEFAULT_WAIT_SECONDS    = 8.0;    // scenariul 2: secunda la care pleaca
}