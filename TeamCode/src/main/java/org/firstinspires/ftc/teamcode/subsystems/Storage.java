package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.StorageConfig;
import org.firstinspires.ftc.teamcode.utility.Debouncer;

/** Toti senzorii de elemente. read() o data pe bucla, apoi doar se interogheaza. */
public class Storage {
    private static final String[] POLLEN_LABELS = { "2", "3", "4 (flywheel)" };
    private static final String[] NECTAR_LABELS = { "N1", "N2" };

    private final DistanceSensor intakeDist, pollen1Dist;
    private final Debouncer atIntake = new Debouncer(
            StorageConfig.PRESENT_CONFIRM_SECONDS, StorageConfig.ABSENT_CONFIRM_SECONDS);
    private final Debouncer atPollen1 = new Debouncer(
            StorageConfig.PRESENT_CONFIRM_SECONDS, StorageConfig.POLLEN1_ABSENT_SECONDS);
    private final ColorSlot[] pollen;   // [0] = polen 2, [1] = polen 3, [2] = polen 4 (langa flywheel)
    private final ColorSlot[] box;      // cutia de nectar: [0] = N1, [1] = N2 (gol daca USE_NECTAR_SENSORS = false)
    private double intakeDistCm = Double.NaN, pollen1DistCm = Double.NaN;

    public Storage(HardwareMap hw) {
        intakeDist  = hw.get(DistanceSensor.class, StorageConfig.INTAKE_DIST_NAME);
        pollen1Dist = hw.get(DistanceSensor.class, StorageConfig.POLLEN1_DIST_NAME);
        pollen = new ColorSlot[StorageConfig.POLLEN_COLOR_NAMES.length];
        for (int i = 0; i < pollen.length; i++)
            pollen[i] = new ColorSlot(hw, StorageConfig.POLLEN_COLOR_NAMES[i], false);   // doar prezenta

        if (StorageConfig.USE_NECTAR_SENSORS) {
            box = new ColorSlot[StorageConfig.NECTAR_NAMES.length];
            for (int i = 0; i < box.length; i++)
                box[i] = new ColorSlot(hw, StorageConfig.NECTAR_NAMES[i], true);         // si culoarea
        } else {
            box = new ColorSlot[0];
        }
    }

    public void read() {
        intakeDistCm = intakeDist.getDistance(DistanceUnit.CM);
        atIntake.update(intakeDistCm < StorageConfig.INTAKE_DIST_THRESHOLD_CM);
        pollen1DistCm = pollen1Dist.getDistance(DistanceUnit.CM);
        atPollen1.update(pollen1DistCm < StorageConfig.POLLEN1_DIST_THRESHOLD_CM);
        for (ColorSlot s : pollen) s.read();
        for (ColorSlot s : box)    s.read();
    }

    // ---------------- gura intake-ului (in fata gate-ului)
    /** Ceva la gura intake-ului (si ce doar trece). */
    public boolean atIntake()       { return atIntake.get(); }
    /** Element TINUT la gura intake-ului (sta acolo, nu doar trece). */
    public boolean parkedAtIntake() { return atIntake.get() && atIntake.stableSeconds() >= StorageConfig.PARKED_SECONDS; }

    // ---------------- numarare (G407)
    public int pollenCount() {
        int n = atPollen1.get() ? 1 : 0;
        for (ColorSlot s : pollen) if (s.present()) n++;
        return n;
    }
    public int boxCount()    { int n = 0; for (ColorSlot s : box) if (s.present()) n++; return n; }
    /** Ce e dupa gate (sigur in robot). */
    public int insideCount() { return pollenCount() + boxCount(); }
    /** Tot ce controleaza robotul: inauntru + cel tinut la gura intake-ului. */
    public int heldCount()   { return insideCount() + (parkedAtIntake() ? 1 : 0); }

    // ---------------- nectar advers (doar avertizare)
    public boolean opponentNectarInBox(boolean blueAlliance) {
        ColorSlot.Element opp = blueAlliance ? ColorSlot.Element.RED_NECTAR : ColorSlot.Element.BLUE_NECTAR;
        for (ColorSlot s : box) if (s.element() == opp) return true;
        return false;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Intake (dist)", "%s  %.1f cm%s", atIntake() ? "ELEMENT" : "gol", intakeDistCm,
                parkedAtIntake() ? "  (tinut)" : "");
        t.addData("Polen 1 (dist)", "%s  %.1f cm", atPollen1.get() ? "POLEN" : "gol", pollen1DistCm);
        for (int i = 0; i < pollen.length; i++) t.addData("Polen " + POLLEN_LABELS[i], pollen[i].describe());
        for (int i = 0; i < box.length; i++)    t.addData("Cutie " + NECTAR_LABELS[i], box[i].describe());
        if (box.length == 0) t.addLine("Cutie: senzori dezactivati (USE_NECTAR_SENSORS = false)");
        t.addData("Numar", "polen %d  cutie %d  intake %d  =>  %d / %d",
                pollenCount(), boxCount(), parkedAtIntake() ? 1 : 0, heldCount(), StorageConfig.MAX_CONTROLLED);
    }
}