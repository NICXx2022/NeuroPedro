package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.TurretOrientation;
import org.firstinspires.ftc.teamcode.utility.MathUtil;
import org.firstinspires.ftc.teamcode.utility.PIDFSController;

/**
 * Tureta: urmareste un punct de pe teren (tracking) sau un unghi fix (manual).
 *  - feedforward din rotatia robotului, ca sa nu ramana in urma
 *  - alege unghiul in range-ul de +-RANGE/2; unwind din timp cand nu se trage
 *  - in timpul tragerii (holdForShot) nu face unwind niciodata
 *  - blocaj (putere mare, fara miscare) => opreste motorul, apoi reincearca
 */
public class TurretOrientationController {
    public enum State { ADJUSTING, READY, UNWINDING, STALLED }

    private final TurretOrientation turret;
    private final PinpointLocalizerEx localizer;
    private final PIDFSController pidfs;

    private State state = State.ADJUSTING;
    private boolean tracking = false;
    private boolean holdForShot = false;
    private Vector2D targetPos = Vector2D.cartesian(0.0, 0.0);
    private double manualDeg = 0.0;

    private double desiredDeg = 0.0;   // directia ceruta fata de robot, (-180, 180]
    private double targetDeg = 0.0;    // unghiul ales, in range
    private boolean havePose = false;

    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private double stallRefDeg = 0.0;

    public TurretOrientationController(HardwareMap hw, PinpointLocalizerEx localizer) {
        this.localizer = localizer;
        this.turret = new TurretOrientation(hw);
        this.pidfs = new PIDFSController(TurretOrientationConfig.PIDFS)
                .setTolerance(TurretOrientationConfig.TOLERANCE_DEG)
                .setStaticDeadband(TurretOrientationConfig.STATIC_DEADBAND_DEG)
                .setOutputLimits(-TurretOrientationConfig.MAX_POWER, TurretOrientationConfig.MAX_POWER);
    }

    // ---------------- comenzi
    public void setTargetPos(Vector2D pos)  { targetPos = pos; }
    public void setTracking(boolean on)     { tracking = on; }
    public void setManualAngle(double deg)  { manualDeg = deg; }
    public void setHoldForShot(boolean on)  { holdForShot = on; }
    /** DOAR cu tureta fizic la 0. */
    public void resetEncoder() { turret.resetEncoder(); pidfs.reset(); }
    /** Doar citeste encoderul (pt telemetrie in INIT, fara sa miste tureta). */
    public void readEncoder()  { turret.read(); }

    public void update() {
        turret.read();
        double current = turret.angle();
        havePose = localizer.isAvailable();

        // 1. directia dorita, fata de fata robotului
        if (tracking && havePose) {
            Pose p = localizer.pose();
            double bearing = Math.toDegrees(Math.atan2(targetPos.y() - p.y(), targetPos.x() - p.x()));
            desiredDeg = MathUtil.wrapDeg(bearing - Math.toDegrees(p.heading())
                    - TurretOrientationConfig.TURRET_ZERO_OFFSET_DEG);
        } else if (!tracking) {
            desiredDeg = MathUtil.wrapDeg(manualDeg);
        }
        // tracking fara pozitie valida: ramane pe ultima directie buna

        // 2. unghiul efectiv, in range
        targetDeg = chooseTarget(desiredDeg, current);

        // 3. dupa un blocaj: pauza, apoi reincearca
        if (state == State.STALLED) {
            if (stallTimer.seconds() < TurretOrientationConfig.STALL_COOLDOWN_SECONDS) {
                turret.stop();
                return;
            }
            pidfs.reset();
            stallRefDeg = current;
            stallTimer.reset();
            state = State.ADJUSTING;
        }

        // 4. PIDFS + feedforward: cand robotul se roteste cu omega, tureta trebuie sa mearga cu -omega
        double ff = 0.0;
        if (tracking && havePose) {
            ff = -Math.toDegrees(localizer.velocity().omega) * TurretOrientationConfig.TURRET_KV;
        }
        turret.setPower(pidfs.calculate(targetDeg, current) + ff);

        // 5. detectare blocaj
        if (Math.abs(turret.appliedPower()) >= TurretOrientationConfig.STALL_POWER) {
            if (Math.abs(current - stallRefDeg) >= TurretOrientationConfig.STALL_MIN_MOVE_DEG) {
                stallRefDeg = current;
                stallTimer.reset();
            } else if (stallTimer.seconds() > TurretOrientationConfig.STALL_SECONDS) {
                turret.stop();
                state = State.STALLED;
                stallTimer.reset();
                return;
            }
        } else {
            stallRefDeg = current;
            stallTimer.reset();
        }

        // 6. starea
        double err = Math.abs(targetDeg - current);
        State next;
        if (err > TurretOrientationConfig.UNWIND_THRESHOLD_DEG) next = State.UNWINDING;
        else if (err <= TurretOrientationConfig.TOLERANCE_DEG)   next = State.READY;
        else                                                      next = State.ADJUSTING;
        if (next == State.READY && state != State.READY) readyTimer.reset();
        state = next;
    }

    /**
     * Unghiurile echivalente (a, a+-360) care incap in range. De obicei cel mai apropiat de pozitia curenta.
     * Aproape de capat si fara tragere => cel de pe partea cealalta (unwind acum, nu cand trebuie sa traga).
     * In timpul tragerii => niciodata unwind.
     */
    private double chooseTarget(double desired, double current) {
        double lim = turret.softLimit();
        double a = MathUtil.wrapDeg(desired);   // mereu in range (|a| <= 180 < lim)
        double b = Double.NaN;
        if (Math.abs(a - 360.0) <= lim)      b = a - 360.0;
        else if (Math.abs(a + 360.0) <= lim) b = a + 360.0;

        if (Double.isNaN(b)) {
            if (holdForShot && Math.abs(a - current) > TurretOrientationConfig.UNWIND_THRESHOLD_DEG) {
                // ar trebui unwind, dar se trage: ramane cat mai aproape, in range
                return MathUtil.clamp(current + MathUtil.wrapDeg(a - current), -lim, lim);
            }
            return a;
        }

        double near = Math.abs(a - current) <= Math.abs(b - current) ? a : b;
        double far  = (near == a) ? b : a;

        if (holdForShot) return near;
        if (TurretOrientationConfig.ENABLE_PREUNWIND
                && Math.abs(near) > TurretOrientationConfig.PREUNWIND_START_DEG) {
            return far;
        }
        return near;
    }

    // ---------------- stare
    public State state()          { return state; }
    public boolean tracking()     { return tracking; }
    public double angle()         { return turret.angle(); }
    public int ticks()            { return turret.ticks(); }
    public double targetAngle()   { return targetDeg; }
    public double desiredAngle()  { return desiredDeg; }
    public double error()         { return targetDeg - turret.angle(); }
    public Vector2D targetPos()   { return targetPos; }
    public boolean facingZero()   { return turret.facingZero(); }

    /** Tinteste cosul, stabil de AIM_STABLE_SECONDS. Asta se verifica inainte de tragere. */
    public boolean isAimed() {
        return tracking && havePose && state == State.READY
                && readyTimer.seconds() >= TurretOrientationConfig.AIM_STABLE_SECONDS;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Tureta", "%s  %s", state,
                tracking ? (havePose ? "TRACK" : "TRACK (fara pozitie!)") : "MANUAL");
        t.addData("Tureta unghi", "%.1f°  tinta %.1f°  dorit %.1f°  (ticks %d)",
                turret.angle(), targetDeg, desiredDeg, turret.ticks());
        t.addData("Tureta putere", "%.2f   P %.3f  D %.3f  S %.3f",
                turret.appliedPower(), pidfs.getP(), pidfs.getD(), pidfs.getS());
        t.addData("Tureta tinta", "X %.1f  Y %.1f   tintit: %s",
                targetPos.x(), targetPos.y(), isAimed() ? "DA" : "nu");
    }
}