package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

public class FlywheelConfig {
    // =====================================================================
    // FLYWHEEL (control pe viteza, PID + feedforward)
    // =====================================================================
    public static final String FLYWHEEL_NAME = "flywheel";
    public enum FlywheelState { SPINNING_UP, READY }
    public static final DcMotorEx.Direction FLYWHEEL_DIR = DcMotorEx.Direction.FORWARD;
    public static final PIDFCoefficients FLYWHEEL_PIDF_COEFFS = new PIDFCoefficients(8e-4, 0.0, 0.0, 0.0);
    public static final double  FLYWHEEL_I_MAX = 0.3;
    public static final double  FLYWHEEL_VELOCITY_TOLERANCE = 50.0;
    public static final double  FLYWHEEL_RETARGET_TOLERANCE = 50.0;
}
