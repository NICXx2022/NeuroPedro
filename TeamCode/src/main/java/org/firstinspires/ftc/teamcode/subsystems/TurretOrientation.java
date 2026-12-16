package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.utility.MagneticDigitalSensor;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

/** Hardware-ul turetei. Unghi in grade, + = spre stanga. Puterea e limitata spre capete. */
public class TurretOrientation {
    private final DcMotorEx motor;
    private final MagneticDigitalSensor leftSensor, rightSensor;   // null daca nu se folosesc
    private final double ticksPerDeg = TurretOrientationConfig.TURRET_TICKS_PER_REV / 360.0;

    private int ticks = 0;
    private double appliedPower = 0.0;

    public TurretOrientation(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, TurretOrientationConfig.TURRET_ORIENTATION_NAME);
        motor.setDirection(TurretOrientationConfig.TURRET_ORIENTATION_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // NU reseteaza encoderul: zero = de la alimentare

        if (TurretOrientationConfig.USE_MAGNETIC_SENSORS) {
            leftSensor  = new MagneticDigitalSensor(hw, TurretOrientationConfig.LEFT_SENSOR_NAME);
            rightSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.RIGHT_SENSOR_NAME);
        } else {
            leftSensor = null;
            rightSensor = null;
        }
    }

    /** Citeste encoderul. O data pe bucla, inainte de orice calcul. */
    public void read() { ticks = motor.getCurrentPosition(); }

    public int ticks()          { return ticks; }
    public double angle()       { return ticks / ticksPerDeg; }
    public double softLimit()   { return TurretOrientationConfig.RANGE_OF_MOTION / 2.0 - TurretOrientationConfig.SOFT_LIMIT_MARGIN_DEG; }
    public double appliedPower(){ return appliedPower; }

    /** Spre un capat, puterea maxima permisa scade liniar la 0 pe ultimele LIMIT_SLOWDOWN_DEG. Spre centru e libera. */
    public void setPower(double pow) {
        double a = angle(), lim = softLimit();
        double slow = TurretOrientationConfig.LIMIT_SLOWDOWN_DEG;
        double max = TurretOrientationConfig.MAX_POWER;

        double towardLeft  = MathUtil.clamp((lim - a) / slow, 0.0, 1.0);
        double towardRight = MathUtil.clamp((a + lim) / slow, 0.0, 1.0);

        if (pow > 0) pow = Math.min(pow, max * towardLeft);
        else         pow = Math.max(pow, -max * towardRight);

        appliedPower = pow;
        motor.setPower(pow);
    }

    public void stop() {
        appliedPower = 0.0;
        motor.setPower(0.0);
    }

    /** DOAR cu tureta fizic la 0. */
    public void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ticks = 0;
    }

    public boolean facingZero()     { return leftSensor != null && leftSensor.isSet() && rightSensor.isSet(); }
    public boolean leftSensorSet()  { return leftSensor != null && leftSensor.isSet(); }
    public boolean rightSensorSet() { return rightSensor != null && rightSensor.isSet(); }
}