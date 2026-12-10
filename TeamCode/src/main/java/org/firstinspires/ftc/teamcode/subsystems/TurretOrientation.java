package org.firstinspires.ftc.teamcode.subsystems;


import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig.GEAR_RATIO;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.utility.MagneticDigitalSensor;

public class TurretOrientation {
    private final DcMotor motor;
    private final double rangeOfMotion;
    private final MagneticDigitalSensor leftSensor, rightSensor;
    public TurretOrientation(HardwareMap hw) {
        this.motor = hw.get(DcMotor.class, TurretOrientationConfig.TURRET_ORIENTATION_NAME);
        this.motor.setDirection(TurretOrientationConfig.TURRET_ORIENTATION_DIR);

        this.leftSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.LEFT_SENSOR_NAME);
        this.rightSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.RIGHT_SENSOR_NAME);

        this.rangeOfMotion = TurretOrientationConfig.RANGE_OF_MOTION;
    }
    public double currentAngle(Telemetry telemetry) {
        telemetry.addData("raw turret orientation ticks", motor.getCurrentPosition());
        return motor.getCurrentPosition() / (GEAR_RATIO * TurretOrientationConfig.MOTOR_TPR) * 360.0;
    }
    public void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    public boolean facingZero() { return leftSensor.isSet() && rightSensor.isSet(); }
    public void updateMotorPow(double pow) {
        motor.setPower(pow);
    }
}
