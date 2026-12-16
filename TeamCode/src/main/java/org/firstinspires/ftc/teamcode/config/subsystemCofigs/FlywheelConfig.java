package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.utility.PIDFSCoefficients;

@Config
public class FlywheelConfig {

    public static final String FLYWHEEL_NAME = "flywheel";
    public enum FlywheelState { SPINNING_UP, READY }
    public static final DcMotorEx.Direction FLYWHEEL_DIR = DcMotorEx.Direction.FORWARD;
    public static final PIDFSCoefficients FLYWHEEL_PIDF_COEFFS = new PIDFSCoefficients(8e-4, 0.0, 0.0, 0.0, 0.0);
    public static final double  FLYWHEEL_I_MAX = 0.3;
    public static final double  FLYWHEEL_VELOCITY_TOLERANCE = 50.0;
}
