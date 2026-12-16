package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.robotcore.util.ElapsedTime;

/** Boolean filtrat: devine true dupa riseSec continue de true, false dupa fallSec continue de false. */
public class Debouncer {
    private final double riseSec, fallSec;
    private boolean state = false, lastRaw = false;
    private final ElapsedTime sinceRawChange = new ElapsedTime();
    private final ElapsedTime sinceStateChange = new ElapsedTime();

    public Debouncer(double riseSec, double fallSec) {
        this.riseSec = riseSec;
        this.fallSec = fallSec;
    }

    public boolean update(boolean raw) {
        if (raw != lastRaw) {
            lastRaw = raw;
            sinceRawChange.reset();
        }
        if (raw != state && sinceRawChange.seconds() >= (raw ? riseSec : fallSec)) {
            state = raw;
            sinceStateChange.reset();
        }
        return state;
    }

    public boolean get()          { return state; }
    /** De cat timp e in starea curenta (secunde). */
    public double stableSeconds() { return sinceStateChange.seconds(); }
}