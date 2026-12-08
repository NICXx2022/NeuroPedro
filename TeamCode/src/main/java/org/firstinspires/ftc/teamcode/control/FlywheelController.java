package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.FlywheelConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

/**
 * Ce viteza cere flywheelul: ShotTable(distanta) + offset manual (D-pad), repaus, pre-spin
 * si viteza "inghetata" pe durata unei aruncari. Nu stie nimic de aim.
 */
public class FlywheelController {
    private final Flywheel flywheel;

    private boolean preSpin = false;      // la viteza tabelului cat tinta e blocata
    private double velocityOffset = 0.0;  // calibrare ShotTable din D-pad
    private double shotVelocity = ShotTable.lookup(RobotConfig.DEFAULT_SHOT_DISTANCE_IN).velocity;
    private double lockedVelocity = shotVelocity;

    public FlywheelController(Flywheel flywheel) {
        this.flywheel = flywheel;
    }

    /** O data pe bucla: recalculeaza viteza pt distanta curenta. */
    public void update(double distanceIn) {
        shotVelocity = Math.max(0.0, ShotTable.lookup(distanceIn).velocity + velocityOffset);
    }

    /** Repaus: viteza de idle, sau viteza tabelului daca pre-spin e activ. */
    public void spinIdle() {
        flywheel.spinUp(preSpin ? shotVelocity : FlywheelConfig.FLYWHEEL_IDLE_VELOCITY);
    }

    /** Pregatire: urmareste viteza tabelului pt distanta curenta. */
    public void spinForShot() { flywheel.spinUp(shotVelocity); }

    /** Ingheata viteza curenta, ca sa nu se schimbe in timpul aruncarii. */
    public void lock() { lockedVelocity = shotVelocity; }

    public void spinLocked() { flywheel.spinUp(lockedVelocity); }

    public boolean isReady() { return flywheel.isReady(); }

    public void setPreSpin(boolean on) { preSpin = on; }
    public boolean preSpin() { return preSpin; }

    public void adjustVelocityOffset(double delta) { velocityOffset += delta; }
    public void resetVelocityOffset() { velocityOffset = 0.0; }
    public double velocityOffset() { return velocityOffset; }

    /** Viteza ceruta de tabel + offset (inainte de limita din Flywheel). */
    public double targetVelocity() { return shotVelocity; }
}