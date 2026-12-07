package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

public class TurretOrientationConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    // TODO: TEST DIRECTION
    // positive = clockwise(spre dreapta)
    public static final DcMotor.Direction TURRET_DIR = DcMotor.Direction.FORWARD;
    public enum TURRET_ORIENTATION_STATE {
        IDLE,
        TURNING,
        READY
    }
    // TODO: TUNE PD COEFFICIENTS
    public PIDFCoefficients pdCoefficients = new PIDFCoefficients(0.0, 0.0, 0.0, 0.0);
    public static double TURRET_ORIENTATION_TOLERANCE = 5.0; // EXAMPLE VALUE
    public static double RANGE_OF_MOTION = 420.0; // DEG TODO: ADJUST
    // TOTAL RANGE(half in each direction)


}
