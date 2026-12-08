package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utility.MathUtil;
import org.firstinspires.ftc.teamcode.utility.PIDFController;

/** Flywheel pe viteza reala: feedforward + PID, compensat la tensiunea bateriei. */
public class Flywheel {
    private final DcMotorEx motor;
    private final VoltageSensor battery;
    private final PIDFController pidf;

    private FlywheelConfig.FlywheelState state = FlywheelConfig.FlywheelState.SPINNING_UP;
    private double targetVelocity = 0.0;
    private double velocity = 0.0;
    private double voltage = FlywheelConfig.NOMINAL_VOLTAGE;

    public Flywheel(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, FlywheelConfig.FLYWHEEL_NAME);
        motor.setDirection(FlywheelConfig.FLYWHEEL_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = hw.voltageSensor.iterator().next();

        pidf = new PIDFController(FlywheelConfig.FLYWHEEL_PIDF_COEFFS)
                .setTolerance(FlywheelConfig.FLYWHEEL_VELOCITY_TOLERANCE)
                .setMaxIntegral(FlywheelConfig.FLYWHEEL_I_MAX)
                .setOutputLimits(0.0, 1.0);
    }

    /** Cere o viteza (ticks/s), limitata la FLYWHEEL_MAX_VELOCITY. */
    public void spinUp(double requested) {
        double v = MathUtil.clamp(requested, 0.0, FlywheelConfig.FLYWHEEL_MAX_VELOCITY);
        if (Math.abs(v - targetVelocity) > FlywheelConfig.FLYWHEEL_RETARGET_TOLERANCE) {
            state = FlywheelConfig.FlywheelState.SPINNING_UP;
        }
        targetVelocity = v;
    }

    public FlywheelConfig.FlywheelState state() { return state; }
    public boolean isReady() { return state == FlywheelConfig.FlywheelState.READY; }
    public double velocity() { return velocity; }
    public double targetVelocity() { return targetVelocity; }

    public void update() {
        velocity = motor.getVelocity();
        double v = battery.getVoltage();
        if (v > 6.0) voltage = v;

        double out = pidf.calculate(targetVelocity, velocity);
        motor.setPower(MathUtil.clamp(out * FlywheelConfig.NOMINAL_VOLTAGE / voltage, 0.0, 1.0));

        state = pidf.atTarget() ? FlywheelConfig.FlywheelState.READY
                : FlywheelConfig.FlywheelState.SPINNING_UP;
    }
}