package org.firstinspires.ftc.teamcode.subsystems;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig.TURRET_ORIENTATION_STATE;
import org.firstinspires.ftc.teamcode.utility.MagneticDigitalSensor;
import org.firstinspires.ftc.teamcode.utility.PIDFController;

public class TurretOrientation {
    private DcMotor motor;
    private MagneticDigitalSensor leftSensor, rightSensor;

    private double targetAngle; // DEG
    private double currentAngle;
    private double calibrationPower;
    private TURRET_ORIENTATION_STATE state;
    private final PIDFController pidfController;
    public TurretOrientation(HardwareMap hw) {
        this.motor = hw.get(DcMotor.class, TurretOrientationConfig.TURRET_ORIENTATION_NAME);
        this.motor.setDirection(TurretOrientationConfig.TURRET_ORIENTATION_DIR);

        this.leftSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.LEFT_SENSOR_NAME);
        this.rightSensor = new MagneticDigitalSensor(hw, TurretOrientationConfig.RIGHT_SENSOR_NAME);

        this.state = TurretOrientationConfig.DEFALT_TURRET_ORIENTATION_STATE;
        this.pidfController = new PIDFController(TurretOrientationConfig.PD_COEFFICIENTS)
                .setTolerance(TurretOrientationConfig.TURRET_ORIENTATION_TOLERANCE);
        this.calibrationPower = TurretOrientationConfig.MAX_CALIBRATION_POWER;
    }
    private void setState(TURRET_ORIENTATION_STATE state) {
        this.state = state;
    }
    private boolean calibrateLoop()
    {
        if (leftSensor.isSet() && rightSensor.isSet())
            return true;
        if (leftSensor.isSet())
            motor.setPower(-TurretOrientationConfig.MAX_CALIBRATION_POWER);
        else if (rightSensor.isSet())
            motor.setPower(TurretOrientationConfig.MAX_CALIBRATION_POWER);

        return false;
    }
    public void update() {
        switch (state)
        {
            case CALIBRATING:
                if (calibrateLoop())
                    setState(TURRET_ORIENTATION_STATE.ADJUSTING);
        }
    }
}
