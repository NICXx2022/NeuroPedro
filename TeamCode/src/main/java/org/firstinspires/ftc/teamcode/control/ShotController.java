package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Secventa de tragere, state machine:
 *   IDLE -> PREPARING (aim + flywheel la viteza) -> FEEDING (transfer) -> RECOVERING -> IDLE
 *
 * Orientarea e in AimController, viteza in FlywheelController; aici doar se coordoneaza.
 */
public class ShotController {
    public enum State { IDLE, PREPARING, FEEDING, RECOVERING }

    public final AimController aim;
    public final FlywheelController flywheel;
    private final Transfer transfer;
    private final FlowerRamp ramp;

    private State state = State.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime aimStableTimer = new ElapsedTime();

    private boolean tracking = false;     // tinta blocata: rotatie continua spre stup
    private boolean turnControl = false;  // aim-ul controleaza rotatia in bucla asta
    private String lastResult = "-";

    public ShotController(PinpointLocalizerEx localizer, Flywheel flywheelMotor, Transfer transfer, FlowerRamp ramp) {
        this.aim = new AimController(localizer);
        this.flywheel = new FlywheelController(flywheelMotor);
        this.transfer = transfer;
        this.ramp = ramp;
    }

    // ---------- delegari (TeleOp / Auto raman neschimbate) ----------
    public void setTarget(double x, double y)        { aim.setTarget(x, y); }
    public boolean targetConfigured()                { return aim.targetConfigured(); }
    public double aimHeadingFrom(double x, double y) { return aim.aimHeadingFrom(x, y); }
    public double aimError()                         { return aim.aimError(); }
    public double distance()                         { return aim.distance(); }
    public boolean isAimed()                         { return aim.isAimed(); }

    public void setPreSpin(boolean on)               { flywheel.setPreSpin(on); }
    public boolean preSpin()                         { return flywheel.preSpin(); }
    public void adjustVelocityOffset(double delta)   { flywheel.adjustVelocityOffset(delta); }
    public void resetVelocityOffset()                { flywheel.resetVelocityOffset(); }
    public double velocityOffset()                   { return flywheel.velocityOffset(); }
    public double targetVelocity()                   { return flywheel.targetVelocity(); }
    public boolean flywheelReady()                   { return flywheel.isReady(); }

    // ---------- secventa ----------
    public void setTracking(boolean on) { tracking = on; }

    public void request() {
        if (state != State.IDLE) return;
        if (RobotConfig.RAMP_STOW_ON_SHOT) ramp.stow();
        state = State.PREPARING;
        stateTimer.reset();
        aimStableTimer.reset();
        lastResult = "in curs";
    }

    public void cancel() {
        if (state != State.IDLE) lastResult = "anulat";
        enterIdle();
    }

    private void enterIdle() {
        state = State.IDLE;
        turnControl = false;
    }

    public State state()             { return state; }
    public boolean isActive()        { return state != State.IDLE; }
    public boolean controllingTurn() { return turnControl; }
    public String lastResult()       { return lastResult; }

    /** Puterea de rotire ceruta de auto-aim (+ = sens orar). 0 daca aim-ul nu controleaza rotatia. */
    public double turnPower() {
        if (!turnControl) {
            aim.resetTurn();
            return 0.0;
        }
        return aim.turnPower();
    }

    public void update() {
        aim.update();
        flywheel.update(aim.distance());

        switch (state) {
            case IDLE: {
                turnControl = tracking && aim.canAim();
                flywheel.spinIdle();
                break;
            }
            case PREPARING: {
                turnControl = aim.canAim();
                flywheel.spinForShot();

                if (!aim.isAimed()) aimStableTimer.reset();
                boolean aimOk = aim.isAimed() && aimStableTimer.seconds() >= RobotConfig.AIM_STABLE_SECONDS;
                if (aimOk && flywheel.isReady()) {
                    flywheel.lock();
                    state = State.FEEDING;
                    stateTimer.reset();
                } else if (stateTimer.seconds() > RobotConfig.PREPARE_TIMEOUT_SECONDS) {
                    lastResult = "timeout (aim / flywheel)";
                    enterIdle();
                }
                break;
            }
            case FEEDING: {
                turnControl = aim.canAim();
                flywheel.spinLocked();
                if (stateTimer.seconds() >= RobotConfig.FEED_SECONDS) {
                    state = State.RECOVERING;
                    stateTimer.reset();
                }
                break;
            }
            case RECOVERING: {
                turnControl = false;
                flywheel.spinLocked();
                if (stateTimer.seconds() >= RobotConfig.RECOVER_SECONDS) {
                    lastResult = "tras";
                    enterIdle();
                }
                break;
            }
        }

        transfer.setFeeding(state == State.FEEDING);
    }
}