package org.firstinspires.ftc.teamcode.subsystems;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig.CALIBRATION_STATE;
import org.firstinspires.ftc.teamcode.utility.MagneticDigitalSensor;
import org.firstinspires.ftc.teamcode.utility.PIDFController;

public class TurretOrientation {
    private DcMotor motor;
    private double rangeOfMotion;
    private MagneticDigitalSensor leftSensor, rightSensor;
    private CALIBRATION_STATE state;
    public enum CALIBRATION_RESULT {
        OK,
        IN_PROGRESS,
        WRONG_DIR
    }
    public TurretOrientation(HardwareMap hw) {
        this.motor = hw.get(DcMotor.class, TurretOrientationConfig.TURRET_ORIENTATION_NAME);
        this.motor.setDirection(TurretOrientationConfig.TURRET_ORIENTATION_DIR);

        this.leftSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.LEFT_SENSOR_NAME);
        this.rightSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.RIGHT_SENSOR_NAME);

        this.state = TurretOrientationConfig.DEFAULT_CALIBRATION_STATE;
        this.rangeOfMotion = TurretOrientationConfig.RANGE_OF_MOTION;
    }
    private double motorTPR() { return this.motor.getMotorType().getTicksPerRev(); }
    // ticks per rev
    private void setState(CALIBRATION_STATE state) {
        this.state = state;
    }
    public double currentAngle() {
        return AngleUnit.normalizeDegrees(motor.getCurrentPosition() / motorTPR() * 360.0);
    }
    public void startCalibration() { setState(CALIBRATION_STATE.CALIBRATING); }
    public boolean facingZero() { return leftSensor.isSet() && rightSensor.isSet(); }
    private void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    public void updateMotorPow(double pow) {
        if (state == CALIBRATION_STATE.CALIBRATED)
            motor.setPower(pow);
    }
    public CALIBRATION_RESULT calibrationLoop(boolean turnRight) {
        if (state == CALIBRATION_STATE.CALIBRATING) {
            if (facingZero()) {
                setState(CALIBRATION_STATE.CALIBRATED);
                resetEncoder();
                return CALIBRATION_RESULT.OK;
            } else {
                motor.setPower((turnRight ? 1.0 : -1.0) * TurretOrientationConfig.MAX_CALIBRATION_POWER);
                return CALIBRATION_RESULT.IN_PROGRESS;
            }
            if (Math.abs(currentAngle()) >= rangeOfMotion / 2) {
                resetEncoder();
                return CALIBRATION_RESULT.WRONG_DIR;
            }
        }
    }
}
