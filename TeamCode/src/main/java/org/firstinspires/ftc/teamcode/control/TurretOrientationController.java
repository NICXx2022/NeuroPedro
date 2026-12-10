package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig.TURRET_ORIENTATION_STATE;
import org.firstinspires.ftc.teamcode.subsystems.TurretOrientation;
import org.firstinspires.ftc.teamcode.utility.MathUtil;
import org.firstinspires.ftc.teamcode.utility.PIDFController;

/**
 * Calibrare + urmarirea unei directii fata de robot, in range-ul de +-RANGE/2.
 * Cand directia iese din range, face unwind (~360) si NU e READY pana termina.
 */
public class TurretOrientationController {
    private final TurretOrientation turret;
    private final PIDFController pd;

    private TURRET_ORIENTATION_STATE state = TURRET_ORIENTATION_STATE.INITIALIZING;
    private boolean searchLeft = true;
    private boolean switchedDirection = false;

    private double desiredDeg = 0.0;   // directia ceruta (orice valoare)
    private double targetDeg = 0.0;    // tinta efectiva, in range
    private boolean holdForShot = false;

    public TurretOrientationController(HardwareMap hw) {
        turret = new TurretOrientation(hw);
        pd = new PIDFController(TurretOrientationConfig.PD_COEFFICIENTS)
                .setOutputLimits(-TurretOrientationConfig.MAX_POWER, TurretOrientationConfig.MAX_POWER)
                .setTolerance(TurretOrientationConfig.TURRET_ORIENTATION_TOLERANCE);
    }

    /** Directia dorita fata de fata robotului (grade, + = trigonometric). */
    public void setDesiredAngle(double deg) { desiredDeg = deg; }

    /** true in timpul aruncarii: nu incepe un unwind, ramane cat mai aproape in range. */
    public void setHoldForShot(boolean on) { holdForShot = on; }

    /** In +-halfRange, cel mai aproape de pozitia curenta. */
    static double pickTurretAngle(double desiredDeg, double currentDeg, double halfRange) {
        double base = MathUtil.wrapDeg(desiredDeg);   // (-180, 180], mereu in range
        double best = base;
        for (double c : new double[]{ base - 360.0, base + 360.0 }) {
            if (Math.abs(c) <= halfRange && Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) best = c;
        }
        return best;
    }

    public void update() {
        switch (state) {
            case INITIALIZING: {
                TurretOrientation.CALIBRATION_RESULT r = turret.calibrationLoop(searchLeft);
                if (r == TurretOrientation.CALIBRATION_RESULT.OK) {
                    pd.reset();
                    state = TURRET_ORIENTATION_STATE.ADJUSTING;
                } else if (r == TurretOrientation.CALIBRATION_RESULT.WRONG_DIR) {
                    if (switchedDirection) {          // a cautat in ambele parti, nimic
                        turret.fail();
                        state = TURRET_ORIENTATION_STATE.FAILED;
                    } else {
                        searchLeft = !searchLeft;
                        switchedDirection = true;
                    }
                } else if (r == TurretOrientation.CALIBRATION_RESULT.FAILED) {
                    state = TURRET_ORIENTATION_STATE.FAILED;
                }
                break;
            }
            case FAILED: {
                turret.stop();
                break;
            }
            default: {   // ADJUSTING / UNWINDING / READY
                double current = turret.currentAngle();
                double half = turret.halfRange();
                double candidate = pickTurretAngle(desiredDeg, current, half);

                if (holdForShot && Math.abs(candidate - current) > TurretOrientationConfig.UNWIND_THRESHOLD_DEG) {
                    candidate = MathUtil.clamp(current + MathUtil.wrapDeg(desiredDeg - current), -half, half);
                }
                targetDeg = candidate;

                turret.setPower(pd.calculate(targetDeg, current));

                double err = Math.abs(targetDeg - current);
                if (err > TurretOrientationConfig.UNWIND_THRESHOLD_DEG) state = TURRET_ORIENTATION_STATE.UNWINDING;
                else if (pd.atTarget())                                 state = TURRET_ORIENTATION_STATE.READY;
                else                                                     state = TURRET_ORIENTATION_STATE.ADJUSTING;
                break;
            }
        }
    }

    public TURRET_ORIENTATION_STATE state() { return state; }
    public boolean isReady()       { return state == TURRET_ORIENTATION_STATE.READY; }
    public boolean isUnwinding()   { return state == TURRET_ORIENTATION_STATE.UNWINDING; }
    public boolean isCalibrated()  { return turret.isCalibrated(); }
    public double currentAngle()   { return turret.currentAngle(); }
    public int ticks() { return turret.ticks(); }
    public double targetAngle()    { return targetDeg; }
    public double error()          { return targetDeg - turret.currentAngle(); }
    public boolean leftSensorSet() { return turret.leftSensorSet(); }
    public boolean rightSensorSet(){ return turret.rightSensorSet(); }
}