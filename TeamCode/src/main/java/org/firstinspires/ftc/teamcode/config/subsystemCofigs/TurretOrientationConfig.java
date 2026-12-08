package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFCoefficients;

public class TurretOrientationConfig {
    public static final String TURRET_ORIENTATION_NAME = "turretOrientation";
    public static final String LEFT_SENSOR_NAME = "leftMagneticSensor";
    public static final String RIGHT_SENSOR_NAME = "rightMagneticSensor";
    // TODO: TEST DIRECTION
    // positive = clockwise(spre dreapta)
    public static final DcMotor.Direction TURRET_ORIENTATION_DIR = DcMotor.Direction.FORWARD;
    public enum CALIBRATION_STATE {
        CALIBRATING,
        CALIBRATED
    }
    public static CALIBRATION_STATE DEFAULT_CALIBRATION_STATE = CALIBRATION_STATE.CALIBRATING;
    public enum TURRET_ORIENTATION_STATE {
        INITIALIZING,
        ADJUSTING,
        READY
    }
    public static TURRET_ORIENTATION_STATE DEFAULT_TURRET_ORIENTATION_STATE = TURRET_ORIENTATION_STATE.INITIALIZING;
    // TODO: TUNE PD COEFFICIENTS
    public static PIDFCoefficients PD_COEFFICIENTS = new PIDFCoefficients(0.001, 0.0, 0.0001, 0.0); // TODO:TUNE
    public static double MAX_CALIBRATION_POWER = 0.1;
    // small enough to not cause damage if calibration goes wrong
    public static double TURRET_ORIENTATION_TOLERANCE = 5.0; // EXAMPLE VALUE
    public static double RANGE_OF_MOTION = 420.0; // DEG TODO: ADJUST
    // TOTAL RANGE(half in each direction)
    public static double LEFT_SENSOR_OFFSET = 30.0; // DEG TODO: ADJUST
    // senzor magnetic
    public static double RIGHT_SENSOR_OFFSET = 30.0; // DEG TODO: ADJUST
}
