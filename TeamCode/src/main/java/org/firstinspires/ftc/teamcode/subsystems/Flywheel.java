package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utility.PIDFSController;

/** Flywheel pe viteza reala: feedforward + PID. Nu se opreste niciodata, merge la viteza de repaus. */
public class Flywheel {
    public enum FlywheelState { SPINNING_UP, READY }

    private final DcMotorEx motor;
    private FlywheelConfig.FlywheelState state;
    private double targetVelocity;
    private double tolerance;
    private PIDFSController pidfController;

    public Flywheel(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, FlywheelConfig.FLYWHEEL_NAME);
        motor.setDirection(FlywheelConfig.FLYWHEEL_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        tolerance = FlywheelConfig.FLYWHEEL_VELOCITY_TOLERANCE;
        pidfController = new PIDFSController(FlywheelConfig.FLYWHEEL_PIDF_COEFFS)
                .setTolerance(FlywheelConfig.FLYWHEEL_VELOCITY_TOLERANCE)
                .setMaxIntegral(FlywheelConfig.FLYWHEEL_I_MAX);
    }

    /** Cere o viteza (ticks/s). Daca se schimba mult, restabilizeaza. */
    public void spinUp(double velocity) {
        boolean changed = Math.abs(velocity - targetVelocity) > tolerance;
        targetVelocity = velocity;
        if (changed) {
            state = FlywheelConfig.FlywheelState.SPINNING_UP;
        }
    }

    public FlywheelConfig.FlywheelState state() {
        if (pidfController.atTarget())
            return FlywheelConfig.FlywheelState.READY;
        else
            return FlywheelConfig.FlywheelState.SPINNING_UP;
    }
    public boolean isReady() { return state == FlywheelConfig.FlywheelState.READY; }
    public double velocity() { return motor.getVelocity(); }

    public void update() {
        motor.setPower(pidfController.calculate(targetVelocity, this.velocity()));
        if (pidfController.atTarget())
            state = FlywheelConfig.FlywheelState.READY;
        else
            state = FlywheelConfig.FlywheelState.SPINNING_UP;
    }
}