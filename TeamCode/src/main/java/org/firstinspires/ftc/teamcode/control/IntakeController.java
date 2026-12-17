package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.StorageConfig;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Storage;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * State machine intake + gate + transfer, pe baza senzorilor din Storage.
 * GATE: deschis mereu cat sunt sub 4 elemente inauntru; inchis doar la 4 (G407).
 *   IDLE         - intake + transfer oprite
 *   INTAKING     - intake + transfer inainte
 *   FULL         - 4 elemente inauntru => gate inchis, oprit, cererile ignorate
 *   FEEDING      - se trage: transfer inainte; intake doar daca mai e loc
 *   EJECT_OUT    - plin si un element sta la gura intake-ului: gate inchis, intake invers
 *   EJECT_MANUAL - gate deschis, tot invers cat tine soferul
 * Prioritate: eject manual > al 5-lea element > tragere > FULL > intake.
 */
public class IntakeController {
    public enum State { IDLE, INTAKING, FULL, FEEDING, EJECT_OUT, EJECT_MANUAL }

    private static final int MAX = StorageConfig.MAX_CONTROLLED;

    private final Intake intake;
    private final Transfer transfer;
    private final Stopper gate;
    private final Storage storage;
    private final ElapsedTime clock = new ElapsedTime();

    private boolean blueAlliance = false;
    private boolean wantIntake = false, wantEject = false, feeding = false;

    private State state = State.IDLE;
    private double stateStart = 0.0, pauseUntil = 0.0;
    private boolean wasFull = false;
    private double fullSince = 0.0;
    private int ejectCount = 0;
    private String lastEvent = "-";

    public IntakeController(Intake intake, Transfer transfer, Stopper gate, Storage storage) {
        this.intake = intake;
        this.transfer = transfer;
        this.gate = gate;
        this.storage = storage;
    }

    // ---------------- comenzi
    public void setAlliance(boolean blue) { blueAlliance = blue; }
    public void requestIntake(boolean on) { wantIntake = on; }
    public void requestEject(boolean on)  { wantEject = on; }
    /** Cat se trage: transferul duce bilele in flywheel. */
    public void setFeeding(boolean on)    { feeding = on; }

    /** O data pe bucla, DUPA storage.read(). */
    public void update() {
        double now = clock.seconds();
        double t = now - stateStart;

        boolean full = storage.insideCount() >= MAX;
        if (full && !wasFull) fullSince = now;
        wasFull = full;
        boolean at = storage.atIntake();

        // 1. eject in curs
        switch (state) {
            case EJECT_OUT: {
                if ((!at && t >= StorageConfig.EJECT_OUT_MIN_SECONDS) || t >= StorageConfig.EJECT_OUT_MAX_SECONDS) {
                    endEject(now);
                    break;
                }
                output(-1, 0, false);
                return;
            }
            case EJECT_MANUAL: {
                if (!wantEject) {
                    endEject(now);
                    break;
                }
                output(-1, -1, true);
                return;
            }
            default:
                break;
        }

        // 2. ce trebuie scos
        if (wantEject) {
            startEject(State.EJECT_MANUAL, "eject manual", now);
            return;
        }
        // al 5-lea: plin de ceva timp si totusi ceva sta la gura intake-ului (in fata gate-ului inchis)
        if (full && at && now - fullSince >= StorageConfig.FIFTH_CONFIRM_SECONDS) {
            startEject(State.EJECT_OUT, "plin + element la intake -> afara", now);
            return;
        }

        // 3. normal
        if (feeding)                                setState(State.FEEDING, now);
        else if (full)                              setState(State.FULL, now);
        else if (wantIntake && now >= pauseUntil)   setState(State.INTAKING, now);
        else                                        setState(State.IDLE, now);

        // gate: deschis cat mai e loc, inchis la 4
        switch (state) {
            case INTAKING: output(1, 1, !full);             break;
            case FEEDING:  output(full ? 0 : 1, 1, !full);  break;   // intra altele doar daca mai e loc
            default:       output(0, 0, !full);             break;   // IDLE: deschis, FULL: inchis
        }
    }

    /** intake / transfer: -1 = invers, 0 = oprit, 1 = inainte. gateOpen: true = lasa elementele sa intre. */
    private void output(int intakeDir, int transferDir, boolean gateOpen) {
        if (intakeDir > 0) intake.in(); else if (intakeDir < 0) intake.eject(); else intake.turnOff();
        if (transferDir > 0) transfer.feed(); else if (transferDir < 0) transfer.eject(); else transfer.idle();
        if (gate != null) { if (gateOpen) gate.open(); else gate.close(); }
    }

    private void startEject(State s, String why, double now) {
        ejectCount++;
        lastEvent = why;
        setState(s, now);
        if (s == State.EJECT_OUT) output(-1, 0, false);
        else                      output(-1, -1, true);
    }

    private void endEject(double now) {
        pauseUntil = now + StorageConfig.AFTER_EJECT_PAUSE_SECONDS;
        setState(State.IDLE, now);
    }

    private void setState(State s, double now) {
        if (s != state) { state = s; stateStart = now; }
    }

    // ---------------- stare
    public State state()        { return state; }
    public boolean isFull()     { return state == State.FULL; }
    public boolean isEjecting() { return state == State.EJECT_OUT || state == State.EJECT_MANUAL; }
    public int ejectCount()     { return ejectCount; }

    public void addTelemetry(Telemetry t) {
        t.addData("Intake SM", "%s  (%.1f s)", state, clock.seconds() - stateStart);
        t.addData("Controlate", "%d / %d", storage.heldCount(), MAX);
        t.addData("Gate", gate == null ? "lipsa" : gate.isOpen() ? "DESCHIS" : "inchis");
        t.addData("Alianta", blueAlliance ? "ALBASTRU" : "ROSU");
        t.addData("Ultimul eveniment", lastEvent);
        if (storage.opponentNectarInBox(blueAlliance))
            t.addLine("!!! NECTAR ADVERS IN CUTIE !!!");
    }
}