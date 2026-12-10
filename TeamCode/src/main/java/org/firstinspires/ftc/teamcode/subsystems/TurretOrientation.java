package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig.CALIBRATION_STATE;
import org.firstinspires.ftc.teamcode.utility.MagneticDigitalSensor;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

/** Hardware-ul turetei: motor + 2 senzori magnetici. Unghi in grade, + = trigonometric. */
public class TurretOrientation {
    public enum CALIBRATION_RESULT { OK, IN_PROGRESS, WRONG_DIR, FAILED }

    private final DcMotorEx motor;
    private final MagneticDigitalSensor leftSensor, rightSensor;
    private final double ticksPerDeg;
    private CALIBRATION_STATE state = CALIBRATION_STATE.CALIBRATING;

    public TurretOrientation(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, TurretOrientationConfig.TURRET_ORIENTATION_NAME);
        motor.setDirection(TurretOrientationConfig.TURRET_ORIENTATION_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        ticksPerDeg = TurretOrientationConfig.TURRET_TICKS_PER_REV / 360.0;

        if (TurretOrientationConfig.USE_MAGNETIC_SENSORS) {
            leftSensor  = new MagneticDigitalSensor(hw, TurretOrientationConfig.LEFT_SENSOR_NAME);
            rightSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.RIGHT_SENSOR_NAME);
            resetEncoder();   // cautarea porneste de la pozitia curenta
        } else {
            leftSensor = null;
            rightSensor = null;
            // NU resetam encoderul: zero = pozitia de cand s-a alimentat hub-ul
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            state = CALIBRATION_STATE.CALIBRATED;
        }
    }

    /** NEnormalizat: poate fi intre -RANGE/2 si +RANGE/2. Corect fata de robot doar dupa calibrare. */
    public double currentAngle() { return motor.getCurrentPosition() / ticksPerDeg; }
    public int ticks() { return motor.getCurrentPosition(); }
    public double halfRange()    { return TurretOrientationConfig.RANGE_OF_MOTION / 2.0; }

    public boolean isCalibrated() { return state == CALIBRATION_STATE.CALIBRATED; }
    public CALIBRATION_STATE calibrationState() { return state; }

    /** 0 grade = ambii senzori vad magnetul. */
    public boolean facingZero()     { return leftSensor != null && leftSensor.isSet() && rightSensor.isSet(); }
    public boolean leftSensorSet()  { return leftSensor != null && leftSensor.isSet(); }
    public boolean rightSensorSet() { return rightSensor != null && rightSensor.isSet(); }

    private void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void stop() { motor.setPower(0.0); }

    /** Putere de la controller. Zero daca nu e calibrata; taiata daca ar impinge peste capete. */
    public void setPower(double pow) {
        if (state != CALIBRATION_STATE.CALIBRATED) { stop(); return; }
        double a = currentAngle(), lim = halfRange();
        if ((a >= lim && pow > 0) || (a <= -lim && pow < 0)) pow = 0.0;
        motor.setPower(MathUtil.clamp(pow, -TurretOrientationConfig.MAX_POWER, TurretOrientationConfig.MAX_POWER));
    }

    /**
     * Un pas din cautarea lui 0. Se misca in directia ceruta pana la CALIBRATION_SEARCH_DEG
     * fata de pozitia de PORNIRE (encoderul NU se reseteaza la schimbarea directiei).
     */
    public CALIBRATION_RESULT calibrationLoop(boolean turnLeft) {
        if (state == CALIBRATION_STATE.CALIBRATED) return CALIBRATION_RESULT.OK;
        if (state == CALIBRATION_STATE.FAILED) { stop(); return CALIBRATION_RESULT.FAILED; }

        if (facingZero()) {
            stop();
            resetEncoder();
            state = CALIBRATION_STATE.CALIBRATED;
            return CALIBRATION_RESULT.OK;
        }

        double travelled = currentAngle();
        double limit = TurretOrientationConfig.CALIBRATION_SEARCH_DEG;
        if (turnLeft ? travelled >= limit : travelled <= -limit) {
            stop();
            return CALIBRATION_RESULT.WRONG_DIR;
        }

        motor.setPower((turnLeft ? 1.0 : -1.0) * TurretOrientationConfig.MAX_CALIBRATION_POWER);
        return CALIBRATION_RESULT.IN_PROGRESS;
    }

    public void fail() {
        state = CALIBRATION_STATE.FAILED;
        stop();
    }
}