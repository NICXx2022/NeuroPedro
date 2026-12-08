package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

public class FlywheelConfig {
    public static final String FLYWHEEL_NAME = "flywheel";
    public enum FlywheelState { SPINNING_UP, READY }
    public static final DcMotorEx.Direction FLYWHEEL_DIR = DcMotorEx.Direction.FORWARD;

    // TODO: MASOARA - motorul la putere 1.0, baterie plina, citeste viteza reala (ticks/s).
    public static final double FLYWHEEL_MAX_VELOCITY  = 2800.0;
    public static final double FLYWHEEL_IDLE_VELOCITY = 1200.0;
    public static final double NOMINAL_VOLTAGE        = 12.5;

    // kF = 1 / viteza maxima; kP doar corecteaza
    public static final PIDFCoefficients FLYWHEEL_PIDF_COEFFS =
            new PIDFCoefficients(5e-4, 0.0, 0.0, 1.0 / FLYWHEEL_MAX_VELOCITY);
    public static final double FLYWHEEL_I_MAX = 0.3;
    public static final double FLYWHEEL_VELOCITY_TOLERANCE = 50.0;
    public static final double FLYWHEEL_RETARGET_TOLERANCE = 50.0;
}