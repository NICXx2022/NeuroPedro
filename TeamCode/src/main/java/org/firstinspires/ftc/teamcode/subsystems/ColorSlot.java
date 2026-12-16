package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.StorageConfig;
import org.firstinspires.ftc.teamcode.utility.Debouncer;

import java.util.Locale;

/** Un loc pentru un element, vazut de un color sensor: e ocupat? si ce e acolo? */
public class ColorSlot {
    public enum Element { NONE, POLLEN, RED_NECTAR, BLUE_NECTAR, UNKNOWN }

    private final NormalizedColorSensor color;
    private final DistanceSensor dist;   // REV Color Sensor V3 are si distanta; null daca nu
    private final boolean readColor;     // false => orice element prezent e POLEN
    private final Debouncer present = new Debouncer(
            StorageConfig.PRESENT_CONFIRM_SECONDS, StorageConfig.ABSENT_CONFIRM_SECONDS);

    private double distCm = Double.NaN, hue = 0.0, sat = 0.0;
    private Element lastRead = Element.NONE;    // clasificarea din bucla asta (NONE daca nu e nimic)
    private Element confirmed = Element.NONE;   // aceeasi de COLOR_CONFIRM_READS ori la rand
    private int sameReads = 0;

    public ColorSlot(HardwareMap hw, String name, boolean readColor) {
        this.readColor = readColor;
        color = hw.get(NormalizedColorSensor.class, name);
        color.setGain(StorageConfig.COLOR_GAIN);
        if (color instanceof SwitchableLight) ((SwitchableLight) color).enableLight(true);
        dist = (color instanceof DistanceSensor) ? (DistanceSensor) color : null;
    }

    /** O data pe bucla. Culoarea se citeste doar cand e ceva acolo (I2C e lent). */
    public void read() {
        NormalizedRGBA c = null;
        boolean raw;
        if (dist != null) {
            distCm = dist.getDistance(DistanceUnit.CM);
            raw = distCm < StorageConfig.SLOT_DIST_THRESHOLD_CM;
        } else {
            c = color.getNormalizedColors();
            raw = c.alpha > StorageConfig.SLOT_ALPHA_THRESHOLD;
        }
        present.update(raw);
        if (!readColor) return;

        if (raw) {
            if (c == null) c = color.getNormalizedColors();
            computeHsv(c.red, c.green, c.blue);
            Element now = classify();
            sameReads = (now == lastRead) ? sameReads + 1 : 1;
            lastRead = now;
            if (sameReads >= StorageConfig.COLOR_CONFIRM_READS) confirmed = now;
        } else {
            lastRead = Element.NONE;
            sameReads = 0;
        }
        if (!present.get()) confirmed = Element.NONE;
    }

    public boolean present() { return present.get(); }

    /** Elementul confirmat (filtrat). */
    public Element element() {
        if (!present.get()) return Element.NONE;
        if (!readColor) return Element.POLLEN;
        return confirmed == Element.NONE ? Element.UNKNOWN : confirmed;
    }

    /** Ce vede ACUM, fara filtrare (pt a sti exact cand a plecat un element). */
    public boolean seesNow(Element e) { return lastRead == e; }

    public double distCm()     { return distCm; }
    public double hue()        { return hue; }
    public double saturation() { return sat; }

    public String describe() {
        String d = dist != null ? String.format(Locale.US, "%.1f cm", distCm) : "fara dist";
        if (!readColor) return String.format(Locale.US, "%s  %s", present() ? "POLEN" : "gol", d);
        return String.format(Locale.US, "%s  %s  H %.0f  S %.2f", element(), d, hue, sat);
    }

    private void computeHsv(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        double d = max - min;
        sat = max > 1e-9 ? d / max : 0.0;
        if (d < 1e-9) { hue = 0.0; return; }
        double h;
        if (max == r)      h = 60.0 * (((g - b) / d) % 6.0);
        else if (max == g) h = 60.0 * ((b - r) / d + 2.0);
        else               h = 60.0 * ((r - g) / d + 4.0);
        hue = h < 0 ? h + 360.0 : h;
    }

    private Element classify() {
        if (sat < StorageConfig.MIN_SATURATION) return Element.UNKNOWN;
        if (hue >= StorageConfig.YELLOW_HUE_MIN && hue <= StorageConfig.YELLOW_HUE_MAX) return Element.POLLEN;
        if (hue >= StorageConfig.BLUE_HUE_MIN && hue <= StorageConfig.BLUE_HUE_MAX)     return Element.BLUE_NECTAR;
        if (hue <= StorageConfig.RED_HUE_BELOW || hue >= StorageConfig.RED_HUE_ABOVE)    return Element.RED_NECTAR;
        return Element.UNKNOWN;
    }
}